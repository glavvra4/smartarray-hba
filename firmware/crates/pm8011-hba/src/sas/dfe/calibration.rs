//! The calibrations before a link: the offsets of the slicers without a signal, and the phase of the receiver over the
//! own transmitter.

use pm8011_pac::sas::{
    DFE_CAL_DONE, DFE_CAL_GO, EVENT_EYE_ERR, LINK_READY, LinkRate, PHY_HOLD, PHY_RATES_SHIFT, PHY_RESET_POLARITY_INV,
    PhyId, RX_CTRL_CAL_ISOLATE, SERDES_908_LOOPBACK_BIT, SLICER_SAMPLE_GO, SLICER_SAMPLE_MASK, SSPL_CFG_EYE_ERR_EN,
};

use super::taps::{Tap, write_tap};
use super::{DfeError, DfeHw, Register, Status, modify, poll};

/// The offset of the phase in `A+0x40`: a sign in bit 8 and three bits above it.
pub(super) const PHASE_OFFSET: u32 = 0x0f00;
/// The sign of the offset of the phase.
const PHASE_SIGN: u32 = 1 << 8;
/// The lowest bit of the magnitude of the offset of the phase.
const PHASE_MAGNITUDE_SHIFT: u32 = 9;

/// The limit for the start of the calibration and for the samples, in polls 1 µs apart.
const CALIBRATION_POLLS: u32 = 1000;
/// The bit of `A+0x30` that is set during the calibration of the slicers.
const SERDES30_CALIBRATION: u32 = 1 << 24;
/// The multiplexer of the slicers in `A+0x30`.
const SERDES30_MUX: u32 = 0x1_8000;
/// The lowest bit of [`SERDES30_MUX`].
const SERDES30_MUX_SHIFT: u32 = 15;
/// The pairs of slicers in the order of their calibration, with the value of the multiplexer for each (`aap2.mem`
/// `0x9c85e0f8..0x9c85e2b4`).
const SLICER_PAIRS: [([Slicer; 2], u32); 3] = [
    (
        [
            Slicer { tap: Tap::Offset6, limit: 15, metrics: [Metric::First, Metric::First] },
            Slicer { tap: Tap::Offset4, limit: 7, metrics: [Metric::FirstEven, Metric::FirstOdd] },
        ],
        1,
    ),
    (
        [
            Slicer { tap: Tap::Offset3, limit: 7, metrics: [Metric::Second, Metric::Second] },
            Slicer { tap: Tap::Offset2, limit: 7, metrics: [Metric::SecondEven, Metric::SecondOdd] },
        ],
        3,
    ),
    (
        [
            Slicer { tap: Tap::Offset1, limit: 7, metrics: [Metric::Second, Metric::Second] },
            Slicer { tap: Tap::Offset0, limit: 7, metrics: [Metric::SecondEven, Metric::SecondOdd] },
        ],
        2,
    ),
];
/// The samples of the even and of the odd bits.
const EVEN_SAMPLES: u32 = 0x5_5555;
const ODD_SAMPLES: u32 = 0xa_aaaa;

/// The bit of `A+0x40` that holds the phase for a reading.
const EYE_CAPTURE: u32 = 1 << 16;
/// The bit of `A+0x40` with the direction of a step of the phase.
const EYE_DIRECTION: u32 = 1 << 15;
/// The bit of `A+0x40` whose pulse is a step of the phase.
const EYE_STEP: u32 = 1 << 14;
/// The number of readings that the centre of the phase is the mean of.
const CENTER_READINGS: i32 = 250;
/// The number of positions of the phase.
const PHASE_POSITIONS: i32 = 32;
/// The most steps on the way to both edges of the eye.
const EDGE_STEPS: u32 = 64;
/// How long the errors of the eye are watched at each step.
const EDGE_WATCH_US: u32 = 100;
/// The limit for the error of the eye to clear, in polls 1 µs apart.
const EYE_ERROR_POLLS: u32 = 10;
/// How often the link with the own transmitter is tried.
const LOOPBACK_TRIES: u32 = 3;
/// The limit for each try, in polls 1 µs apart.
const LOOPBACK_POLLS: u32 = 30_000;

/// Returns the field of `A+0x40` for an offset of the phase. Only three bits of the magnitude have a place.
pub(super) const fn encode_phase(offset: i32) -> u32 {
    let sign = if offset < 0 { PHASE_SIGN } else { 0 };
    ((offset.unsigned_abs() & 7) << PHASE_MAGNITUDE_SHIFT) | sign
}

/// Returns the offset of the phase in `A+0x40`.
pub(super) const fn decode_phase(eye_capture: u32) -> i32 {
    let magnitude = ((eye_capture >> PHASE_MAGNITUDE_SHIFT) & 7) as i32;
    if eye_capture & PHASE_SIGN != 0 { -magnitude } else { magnitude }
}

/// Calibrates the offsets of the six slicers while the receiver is off the line (`aap2.mem`
/// `0x9c85db34..0x9c85e9f4`). The receiver comes back to the line after an error as well.
pub(super) fn calibrate_offsets(hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
    let has_started = enter_offset_calibration(hw, phy);
    let thresholds = [Register::Config18, Register::Config1c].map(|register| (register, hw.read(phy, register)));
    let result = if has_started { calibrate_slicers(hw, phy) } else { Err(DfeError::CalibrationStart) };
    leave_offset_calibration(hw, phy, thresholds);
    result
}

/// Takes the receiver off the line and starts the calibration; returns whether the hardware is ready for it.
fn enter_offset_calibration(hw: &mut impl DfeHw, phy: PhyId) -> bool {
    modify(hw, phy, Register::ReceiverControl, 0, RX_CTRL_CAL_ISOLATE);
    modify(hw, phy, Register::ReceiverControl, 0x000f_0000, 0);
    modify(hw, phy, Register::Serdes10, 0x1800_1800, 0);
    modify(hw, phy, Register::Serdes14, 0x0800_1800, 0);
    modify(hw, phy, Register::EyeCapture, 0, EYE_CAPTURE);
    modify(hw, phy, Register::Serdes14, 0xe000_0000, 0xa000_0000);
    modify(hw, phy, Register::Serdes10, 0xe000_0000, 0xa000_0000);
    modify(hw, phy, Register::Serdes10, 0x0000_e000, 0x0000_a000);
    modify(hw, phy, Register::Mode, 0x0000_ffff, 0x0040);
    modify(hw, phy, Register::CalibrationTrigger, 0x0f00_0000, 0x0300_0000);
    modify(hw, phy, Register::CalibrationTrigger, 0, DFE_CAL_GO);
    poll(hw, CALIBRATION_POLLS, |hw| hw.read(phy, Register::CalibrationTrigger) & DFE_CAL_DONE != 0)
}

/// Finds the offsets of all slicers. Each pair is done twice: its slicers disturb each other.
fn calibrate_slicers(hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
    modify(hw, phy, Register::Config18, !0x8080_8080, 0);
    modify(hw, phy, Register::Config1c, !0xffff_8080, 0);
    modify(hw, phy, Register::Serdes30, 0, SERDES30_CALIBRATION);
    for tap in Tap::ALL {
        write_tap(hw, phy, tap, 0)?;
    }
    for ([first, second], mux) in SLICER_PAIRS {
        modify(hw, phy, Register::Serdes30, SERDES30_MUX, mux << SERDES30_MUX_SHIFT);
        for slicer in [first, second, first, second] {
            calibrate_slicer(hw, phy, slicer)?;
        }
    }
    Ok(())
}

/// Puts the receiver back on the line (`aap2.mem` `0x9c85e8e8..0x9c85e9f4`).
fn leave_offset_calibration(hw: &mut impl DfeHw, phy: PhyId, thresholds: [(Register, u32); 2]) {
    modify(hw, phy, Register::Mode, 0x0007_0000, 0);
    modify(hw, phy, Register::Serdes30, SERDES30_CALIBRATION, 0);
    modify(hw, phy, Register::Serdes30, SERDES30_MUX, 0);
    modify(hw, phy, Register::ReceiverControl, RX_CTRL_CAL_ISOLATE, 0);
    modify(hw, phy, Register::Serdes10, 0, 0x1800_1800);
    modify(hw, phy, Register::Serdes14, 0, 0x0800_0800);
    modify(hw, phy, Register::EyeCapture, EYE_CAPTURE, 0);
    modify(hw, phy, Register::Serdes14, 0xe000_0000, 0x2000_0000);
    modify(hw, phy, Register::Serdes10, 0xe000_0000, 0x2000_0000);
    modify(hw, phy, Register::Serdes10, 0x0000_e000, 0x0000_2000);
    for (register, value) in thresholds {
        hw.write(phy, register, value);
    }
}

/// A slicer: the tap with its offset, the greatest value of it and what the samples say about it.
#[derive(Debug, Clone, Copy)]
struct Slicer {
    tap: Tap,
    limit: i32,
    metrics: [Metric; 2],
}

/// How the samples of a slicer tell its offset: how many of some bits are set, less a half of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Metric {
    /// All bits of the first slicer of the pair.
    First,
    FirstEven,
    FirstOdd,
    /// All bits of the second one.
    Second,
    SecondEven,
    SecondOdd,
}

impl Metric {
    const fn value(self, [first, second]: [u32; 2]) -> i32 {
        let (bits, half) = match self {
            Self::First => (first, 10),
            Self::FirstEven => (first & EVEN_SAMPLES, 5),
            Self::FirstOdd => (first & ODD_SAMPLES, 5),
            Self::Second => (second, 10),
            Self::SecondEven => (second & EVEN_SAMPLES, 5),
            Self::SecondOdd => (second & ODD_SAMPLES, 5),
        };
        bits.count_ones() as i32 - half
    }

    /// Returns the offset for a metric that has not crossed zero, by its last value.
    const fn limit(self, last: i32, limit: i32) -> i32 {
        let is_low_positive = match self {
            Self::First | Self::FirstOdd | Self::Second => true,
            Self::FirstEven | Self::SecondEven | Self::SecondOdd => false,
        };
        if (last < 0) == is_low_positive { limit } else { -limit }
    }
}

/// Finds the offset of a slicer: the mean of the values where its metrics cross zero for the last time (`aap2.mem`
/// `0x9c85dde0..0x9c85e7ac`). The stock firmware overwrites a crossing with each later one.
fn calibrate_slicer(hw: &mut impl DfeHw, phy: PhyId, slicer: Slicer) -> Result<(), DfeError> {
    let Slicer { tap, limit, metrics: [a, b] } = slicer;
    let mut crossings = [None; 4];
    let mut last = [0; 2];
    for value in -limit..=limit {
        write_tap(hw, phy, tap, value)?;
        let samples = take_samples(hw, phy)?;
        let current = [a.value(samples), b.value(samples)];
        if value != -limit {
            let from_zero = |metric: i32| metric >= 0;
            let above_zero = |metric: i32| metric > 0;
            let found = [
                crossing(last[0], current[0], value, from_zero),
                crossing(last[1], current[1], value, above_zero),
                crossing(last[0], current[0], value, above_zero),
                crossing(last[1], current[1], value, from_zero),
            ];
            for (place, found) in crossings.iter_mut().zip(found) {
                *place = found.or(*place);
            }
        }
        last = current;
    }
    let (end_a, end_b) = (a.limit(last[0], limit), b.limit(last[1], limit));
    let ends = [end_a, end_b, end_a, end_b];
    let sum: i32 = crossings.into_iter().zip(ends).map(|(crossing, end)| crossing.unwrap_or(end)).sum();
    write_tap(hw, phy, tap, sum / 4)
}

/// Returns the value nearer to zero when the metric has changed its side between `value - 1` and `value`.
fn crossing(last: i32, current: i32, value: i32, side: impl Fn(i32) -> bool) -> Option<i32> {
    let nearer = if last.abs() < current.abs() { value - 1 } else { value };
    (side(last) != side(current)).then_some(nearer)
}

/// Takes 20 samples of both slicers of the pair (`aap2.mem` `0x9c85dd50..0x9c85dddc`).
fn take_samples(hw: &mut impl DfeHw, phy: PhyId) -> Result<[u32; 2], DfeError> {
    modify(hw, phy, Register::Samples0, 0, SLICER_SAMPLE_GO);
    if !poll(hw, CALIBRATION_POLLS, |hw| hw.read(phy, Register::Samples0) & SLICER_SAMPLE_GO == 0) {
        return Err(DfeError::Samples);
    }
    Ok([Register::Samples0, Register::Samples1].map(|register| hw.read(phy, register) & SLICER_SAMPLE_MASK))
}

/// Measures the phase of the receiver over the own transmitter at 6 Gbit/s and returns its correction (`aap2.mem`
/// `0x9c85ee10..0x9c85f1b0`).
///
/// It changes a register that is common for all PHYs, so all of them must be held in reset. All registers have their
/// values again at the end, after an error as well.
pub(super) fn calibrate_loopback_phase(hw: &mut impl DfeHw, phy: PhyId) -> Result<i8, DfeError> {
    let transmitter = hw.read(phy, Register::Transmitter6g) & 0xf0;
    let serdes14 = hw.read(phy, Register::Serdes14) & 0x801;
    let setup_1070 = hw.read(phy, Register::Setup1070) & 1;
    let control = hw.read(phy, Register::Control);

    modify(hw, phy, Register::Common908, SERDES_908_LOOPBACK_BIT, 0);
    modify(hw, phy, Register::Setup1070, 1, 0);
    // 6 Gbit/s alone.
    hw.write(phy, Register::Control, (control & !(7 << PHY_RATES_SHIFT)) | (4 << PHY_RATES_SHIFT));
    modify(hw, phy, Register::Serdes14, 0, 0x801);
    modify(hw, phy, Register::Serdes20, 7, 4);
    modify(hw, phy, Register::Serdes28, 0, 1 << 28);
    modify(hw, phy, Register::Transmitter6g, 0xf0, 0);

    let result = measure_phase(hw, phy);

    pulse_hold(hw, phy, control);
    modify(hw, phy, Register::Control, PHY_HOLD, control & PHY_HOLD);
    modify(hw, phy, Register::Common908, 0, SERDES_908_LOOPBACK_BIT);
    modify(hw, phy, Register::Serdes28, 1 << 28, 0);
    modify(hw, phy, Register::Setup1070, 1, setup_1070);
    modify(hw, phy, Register::Transmitter6g, 0xf0, transmitter);
    modify(hw, phy, Register::Serdes14, 0x801, serdes14);
    modify(hw, phy, Register::LinkSetup, SSPL_CFG_EYE_ERR_EN, 0);
    modify(hw, phy, Register::Serdes20, 7, 0);
    result
}

/// Brings the PHY up with itself and returns by how much the centre of the eye is off the phase of the receiver.
fn measure_phase(hw: &mut impl DfeHw, phy: PhyId) -> Result<i8, DfeError> {
    let has_link = (0..LOOPBACK_TRIES).any(|_| {
        let control = hw.read(phy, Register::Control);
        pulse_hold(hw, phy, control);
        poll(hw, LOOPBACK_POLLS, |hw| hw.read_status(phy, Status::Link) & LINK_READY != 0)
            && LinkRate::from_register(hw.read_status(phy, Status::LinkRate)) == Some(LinkRate::Gen3)
    });
    if !has_link {
        return Err(DfeError::NoLoopback);
    }
    modify(hw, phy, Register::LinkSetup, 0, SSPL_CFG_EYE_ERR_EN);
    let sum = measure_center(hw, phy)?;
    let edges = measure_edges(hw, phy)?;
    // `edges` is twice the centre of the eye, `sum` the phase times the number of readings.
    let half = CENTER_READINGS / 2;
    Ok(((half * edges - sum + half) / CENTER_READINGS) as i8)
}

/// Writes `control` with a pulse of the reset; one of its bits turns the polarity of the pulse around.
fn pulse_hold(hw: &mut impl DfeHw, phy: PhyId, control: u32) {
    let pulse = [control | PHY_HOLD, control & !PHY_HOLD];
    let [first, second] = if control & PHY_RESET_POLARITY_INV != 0 { [pulse[1], pulse[0]] } else { pulse };
    hw.write(phy, Register::Control, first);
    hw.write(phy, Register::Control, second);
}

/// Returns the sum of [`CENTER_READINGS`] readings of the phase (`aap2.mem` `0x9c85ead0..0x9c85ec20`).
fn measure_center(hw: &mut impl DfeHw, phy: PhyId) -> Result<i32, DfeError> {
    clear_eye_error(hw, phy)?;
    let mut sum = 0;
    for _ in 0..CENTER_READINGS {
        modify(hw, phy, Register::EyeCapture, 0, EYE_CAPTURE);
        sum += read_position(hw, phy);
        modify(hw, phy, Register::EyeCapture, EYE_CAPTURE, 0);
    }
    Ok(sum)
}

/// Returns the sum of the positions of both edges of the eye (`aap2.mem` `0x9c85ec24..0x9c85ee0c`).
fn measure_edges(hw: &mut impl DfeHw, phy: PhyId) -> Result<i32, DfeError> {
    clear_eye_error(hw, phy)?;
    modify(hw, phy, Register::EyeCapture, EYE_DIRECTION, EYE_CAPTURE);
    let edges = find_edges(hw, phy);
    modify(hw, phy, Register::EyeCapture, EYE_CAPTURE | EYE_DIRECTION | EYE_STEP, 0);
    let [first, mut second] = edges.ok_or(DfeError::NoEyeEdge)?;
    // The positions go round. The comparison is the unsigned one of the stock firmware: -1 is the greatest.
    if (first as u32) < second as u32 {
        second -= PHASE_POSITIONS;
    }
    let sum = first + second;
    Ok(if sum < 0 { sum + PHASE_POSITIONS } else { sum })
}

/// Moves the phase step by step until errors appear, first one way and then, from the centre again, the other. Returns
/// the last position without errors on each side.
fn find_edges(hw: &mut impl DfeHw, phy: PhyId) -> Option<[i32; 2]> {
    let mut first = None;
    for steps in 1..=EDGE_STEPS {
        step_phase(hw, phy);
        hw.write(phy, Register::EventStatus, EVENT_EYE_ERR);
        hw.udelay(EDGE_WATCH_US);
        if hw.read(phy, Register::EventStatus) & EVENT_EYE_ERR == 0 {
            continue;
        }
        let position = read_position(hw, phy);
        if let Some(first) = first {
            return Some([first, position + 1]);
        }
        first = Some(position - 1);
        modify(hw, phy, Register::EyeCapture, 0, EYE_DIRECTION);
        for _ in 0..steps {
            step_phase(hw, phy);
        }
    }
    None
}

fn step_phase(hw: &mut impl DfeHw, phy: PhyId) {
    modify(hw, phy, Register::EyeCapture, 0, EYE_STEP);
    modify(hw, phy, Register::EyeCapture, EYE_STEP, 0);
}

fn clear_eye_error(hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
    hw.write(phy, Register::EventStatus, EVENT_EYE_ERR);
    let is_clear = poll(hw, EYE_ERROR_POLLS, |hw| hw.read(phy, Register::EventStatus) & EVENT_EYE_ERR == 0);
    if is_clear { Ok(()) } else { Err(DfeError::EyeError) }
}

/// Returns the position of the phase, 0 to 31: a code inside a quadrant, which runs backwards in two of them.
fn read_position(hw: &mut impl DfeHw, phy: PhyId) -> i32 {
    let raw = hw.read_status(phy, Status::Phase);
    let code = ((raw >> 3) & 0xf) as i32;
    match raw & 7 {
        0 | 3 => 15 - code,
        1 | 2 => 16 + code,
        _ => 0,
    }
}
