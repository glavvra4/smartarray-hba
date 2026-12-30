//! The adaptation over a model of the receiver of one PHY: its registers, slicers, eye and link with itself.

extern crate std;

use std::collections::BTreeMap;
use std::vec::Vec;

use pm8011_pac::sas::PhyId;
use pm8011_proto::sas::DfeState;

use super::{DfeController, DfeError, DfeHw, DfeStatus, Register, Status};

const PHY: PhyId = PhyId::ALL[2];
const EVENT_EYE: u32 = 1 << 1;
const EVENT_OOB: u32 = 1 << 9;
const EVENT_SIGNAL: u32 = 1 << 10;
const EVENT_STEP: u32 = 1 << 30;
/// The addresses of the taps in the hardware.
const H1: usize = 6;
const H2: usize = 7;
const H3: usize = 8;
const H4: usize = 9;
const H5: usize = 10;
const DLEV: usize = 12;

/// What does not work.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Fault {
    None,
    Calibration,
    Taps,
    Samples,
    Loopback,
    EyeErrorStays,
    EyeWithoutEdges,
}

struct MockDfeHw {
    registers: BTreeMap<Register, u32>,
    writes: Vec<(Register, u32)>,
    fault: Fault,
    /// The values of the taps by their addresses, six bits each.
    taps: [u32; 13],
    /// The address of the tap that was written last.
    last_tap: usize,
    /// The offsets of the slicers by the addresses of their taps.
    slicer_offsets: [i32; 6],
    /// The address of a tap and a value of it at which the samples have no ones.
    dropout: Option<(usize, i32)>,
    local_rates: u32,
    remote_rates: u32,
    /// The phase of the receiver, how far it was moved and how far it may be moved to each side.
    phase: i32,
    moved: i32,
    eye: [i32; 2],
    timer_starts: usize,
    has_tick: bool,
}

impl MockDfeHw {
    fn new() -> Self {
        Self {
            registers: BTreeMap::from([(Register::SnwWindow, 0x00c0_2933)]),
            writes: Vec::new(),
            fault: Fault::None,
            taps: [0; 13],
            last_tap: 0,
            slicer_offsets: [0; 6],
            dropout: None,
            local_rates: 0x3f00,
            remote_rates: 0x3f00,
            phase: 16,
            moved: 0,
            eye: [4, 4],
            timer_starts: 0,
            has_tick: false,
        }
    }

    fn get(&self, register: Register) -> u32 {
        self.registers.get(&register).copied().unwrap_or(0)
    }

    /// Returns ten bits of each half of a sample word, more of them the further the last tap is above its offset.
    fn samples(&self) -> u32 {
        let value = ((self.taps[self.last_tap] << 26) as i32) >> 26;
        if self.dropout == Some((self.last_tap, value)) {
            return 0;
        }
        let ones = (5 + value - self.slicer_offsets[self.last_tap]).clamp(0, 10);
        (0..ones).fold(0, |bits, place| bits | (0b11 << (2 * place)))
    }

    fn position(&self) -> i32 {
        (self.phase + self.moved).rem_euclid(32)
    }

    fn tick(&mut self, dfe: &mut DfeController) {
        self.has_tick = true;
        dfe.poll_timer(self);
    }

    /// Reports events as the hardware does and lets the controller handle them.
    fn event(&mut self, dfe: &mut DfeController, events: u32) {
        *self.registers.entry(Register::EventStatus).or_default() |= events;
        let events = self.get(Register::EventStatus);
        dfe.handle_phy_events(self, PHY, events);
    }
}

impl DfeHw for MockDfeHw {
    fn read(&mut self, phy: PhyId, register: Register) -> u32 {
        assert_eq!(phy, PHY);
        self.get(register)
    }

    fn write(&mut self, phy: PhyId, register: Register, value: u32) {
        assert_eq!(phy, PHY);
        self.writes.push((register, value));
        let mut stored = value;
        match register {
            Register::TapControl if value & 0x4000 != 0 && self.fault != Fault::Taps => {
                let address = ((value >> 8) & 0x1f) as usize;
                stored &= !0x4000;
                if value & 0x2000 == 0 {
                    (self.taps[address], self.last_tap) = (value & 0x3f, address);
                } else {
                    stored = (stored & !0x3f) | self.taps[address];
                }
            }
            Register::CalibrationTrigger if value & (1 << 31) != 0 && self.fault != Fault::Calibration => {
                stored |= 1 << 30;
            }
            Register::Samples0 if value & (1 << 31) != 0 && self.fault != Fault::Samples => {
                let samples = self.samples();
                self.registers.insert(Register::Samples1, 0xfff0_0000 | samples);
                stored = samples;
            }
            Register::EventStatus => {
                stored = self.get(register) & !value;
                if self.fault == Fault::EyeErrorStays {
                    stored |= EVENT_EYE;
                }
            }
            Register::EyeCapture if value & !self.get(register) & (1 << 14) != 0 => {
                assert_ne!(value & (1 << 16), 0, "a step without the capture");
                self.moved += if value & (1 << 15) == 0 { 1 } else { -1 };
            }
            _ => {}
        }
        self.registers.insert(register, stored);
    }

    fn read_status(&mut self, _phy: PhyId, status: Status) -> u32 {
        let has_loop = self.fault != Fault::Loopback
            && self.get(Register::Serdes20) & 7 == 4
            && self.get(Register::Common908) & 0x400 == 0
            && self.get(Register::Control) & 0x7200 == 0x4000;
        match status {
            Status::LinkRate => 4,
            Status::Link => u32::from(has_loop) << 3,
            Status::LocalRates => self.local_rates,
            Status::RemoteRates => self.remote_rates,
            Status::Phase => match self.position() {
                position @ 0..=15 => ((15 - position) as u32) << 3,
                position => (((position - 16) as u32) << 3) | 1,
            },
        }
    }

    fn udelay(&mut self, us: u32) {
        let [ahead, back] = self.eye;
        let is_off = self.moved > ahead || self.moved < -back;
        if us == 100 && is_off && self.fault != Fault::EyeWithoutEdges {
            *self.registers.entry(Register::EventStatus).or_default() |= EVENT_EYE;
        }
    }

    fn take_timer_tick(&mut self) -> bool {
        std::mem::take(&mut self.has_tick)
    }

    fn start_timer(&mut self) {
        self.timer_starts += 1;
    }
}

/// Returns a receiver whose events are enabled and which has come to the first window at 6 Gbit/s.
fn armed() -> (MockDfeHw, DfeController) {
    let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
    dfe.enable_events(&mut hw, PHY);
    hw.event(&mut dfe, EVENT_STEP);
    (hw, dfe)
}

#[test]
fn each_slicer_gets_the_offset_where_its_samples_are_even() {
    let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
    // By the addresses: the offsets 6, 4, 1, 0, 3 and 2.
    hw.slicer_offsets = [-11, 3, 6, -2, 0, -6];
    assert_eq!(dfe.wake_phy(&mut hw, PHY), Ok(()));
    assert_eq!(hw.taps[..6], [-11_i32, 3, 6, -2, 0, -6].map(|offset| offset as u32 & 0x3f));
    // Offsets that the taps cannot reach: a limit, or nothing when both metrics of the slicer disagree about it.
    hw.slicer_offsets = [20, 9, -9, 9, 9, -14];
    assert_eq!(dfe.wake_phy(&mut hw, PHY), Ok(()));
    assert_eq!(hw.taps[..6], [15_i32, 0, -7, -7, 7, 7].map(|offset| offset as u32 & 0x3f));
}

#[test]
fn the_last_crossing_of_a_slicer_decides() {
    let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
    // The samples are even at -5, fall to zeros at 3 and come back at 4.
    hw.slicer_offsets[0] = -5;
    hw.dropout = Some((0, 3));
    assert_eq!(dfe.wake_phy(&mut hw, PHY), Ok(()));
    assert_eq!(hw.taps[0], 4);
}

#[test]
fn the_receiver_is_back_on_the_line_after_any_end_of_the_calibration() {
    for (fault, expected) in [
        (Fault::None, Ok(())),
        (Fault::Calibration, Err(DfeError::CalibrationStart)),
        (Fault::Taps, Err(DfeError::TapAccess)),
        (Fault::Samples, Err(DfeError::Samples)),
    ] {
        let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
        hw.fault = fault;
        hw.registers.insert(Register::Config18, 0x1234_5678);
        hw.registers.insert(Register::Config1c, 0x9abc_def0);
        hw.registers.insert(Register::Mode, 0x7f_1111);
        assert_eq!(dfe.wake_phy(&mut hw, PHY), expected, "{fault:?}");
        let isolated = hw.writes.contains(&(Register::ReceiverControl, 1 << 20));
        assert!(isolated, "{fault:?}");
        let after = [
            Register::ReceiverControl,
            Register::Config18,
            Register::Config1c,
            Register::Mode,
            Register::Serdes10,
            Register::Serdes14,
            Register::Serdes30,
            Register::EyeCapture,
        ]
        .map(|register| hw.get(register));
        let expected = [0, 0x1234_5678, 0x9abc_def0, 0x78_0040, 0x3800_3800, 0x2800_0800, 0, 0];
        assert_eq!(after, expected, "{fault:?}");
    }
}

#[test]
fn the_phase_correction_is_the_way_from_the_phase_to_the_centre_of_the_eye() {
    // The fields have a sign and three bits.
    for (phase, eye, field) in [
        (16, [4, 4], 0x000),
        (16, [8, 2], 0x600),
        (16, [2, 8], 0x500),
        // The edges are on both sides of the position 0.
        (2, [6, 4], 0x200),
        // The stock firmware adds 32, not 64, to a negative sum of the edges, so the correction is -15; the field
        // takes three bits of it.
        (30, [4, 4], 0xf00),
    ] {
        let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
        (hw.phase, hw.eye) = (phase, eye);
        assert_eq!(dfe.init_phy(&mut hw, PHY), Ok(()));
        // The register has the correction, but the receiver is not adapted, neither now nor after an OOB.
        assert_eq!((hw.get(Register::EyeCapture), dfe.status(PHY)), (field, DfeStatus::IDLE), "{phase} {eye:?}");
        dfe.enable_events(&mut hw, PHY);
        hw.event(&mut dfe, EVENT_OOB);
        assert_eq!((hw.get(Register::EyeCapture), dfe.status(PHY)), (field, DfeStatus::IDLE), "{phase} {eye:?}");
    }
}

#[test]
fn the_measurement_of_the_phase_leaves_the_registers_as_they_were() {
    let before = [
        (Register::Control, 0x0100_7280),
        (Register::LinkSetup, 0x0100_0008),
        (Register::Setup1070, 0x11),
        (Register::Transmitter6g, 0x5a5a),
        (Register::Serdes14, 0x2800_0801),
        (Register::Serdes20, 0x70),
        (Register::Serdes28, 0x3),
        (Register::Common908, 0xc00),
        (Register::LinkDfe, 0x100),
    ];
    for (fault, polarity, expected) in [
        (Fault::None, 0, Ok(())),
        (Fault::Loopback, 0, Err(DfeError::NoLoopback)),
        (Fault::EyeErrorStays, 0, Err(DfeError::EyeError)),
        (Fault::EyeWithoutEdges, 0, Err(DfeError::NoEyeEdge)),
        (Fault::Loopback, 1 << 25, Err(DfeError::NoLoopback)),
    ] {
        let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
        hw.fault = fault;
        let before = before.map(|(register, value)| match register {
            Register::Control => (register, value | polarity),
            _ => (register, value),
        });
        hw.registers.extend(before);
        assert_eq!(dfe.init_phy(&mut hw, PHY), expected, "{fault:?}");
        assert_eq!(before.map(|(register, _)| (register, hw.get(register))), before, "{fault:?}");
        assert_eq!(dfe.status(PHY), DfeStatus::IDLE, "{fault:?}");
        // The pulse ends as the polarity says: held at first, or free at first.
        let pulse = hw.writes.iter().filter(|(register, _)| *register == Register::Control).nth(1).unwrap().1;
        assert_eq!(pulse & 0x7200, if polarity == 0 { 0x4200 } else { 0x4000 }, "{fault:?}");
    }
}

#[test]
fn a_receiver_that_wakes_up_later_keeps_its_correction_and_does_not_touch_the_others() {
    let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
    hw.eye = [8, 2];
    assert_eq!(dfe.init_phy(&mut hw, PHY), Ok(()));
    hw.writes.clear();
    assert_eq!(dfe.wake_phy(&mut hw, PHY), Ok(()));
    assert_eq!((hw.get(Register::EyeCapture), dfe.status(PHY)), (0x600, DfeStatus::IDLE));
    assert!(hw.writes.iter().all(|(register, _)| *register != Register::Common908));
}

#[test]
fn an_oob_is_handled_once_and_its_event_is_masked() {
    for event in [EVENT_OOB, EVENT_SIGNAL] {
        let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
        dfe.enable_events(&mut hw, PHY);
        hw.registers.insert(Register::LoopControl, 0x13);
        hw.event(&mut dfe, event);
        let registers = [Register::LoopControl, Register::Common908, Register::EventMask].map(|at| hw.get(at));
        assert_eq!(registers, [0x10, 0xc00, 0x4000_0400], "{event:#x}");
        // The signal is left to the caller.
        assert_eq!(hw.get(Register::EventStatus), event & EVENT_SIGNAL, "{event:#x}");
        hw.registers.insert(Register::LoopControl, 0x13);
        hw.event(&mut dfe, event);
        assert_eq!(hw.get(Register::LoopControl), 0x13, "{event:#x}");
        // The next link starts with its own OOB.
        dfe.reset_link(&mut hw, PHY);
        dfe.enable_events(&mut hw, PHY);
        hw.event(&mut dfe, event);
        assert_eq!(hw.get(Register::LoopControl), 0x10, "{event:#x}");
    }
}

#[test]
fn an_event_that_is_masked_does_nothing() {
    let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
    hw.event(&mut dfe, EVENT_OOB | EVENT_SIGNAL | EVENT_STEP);
    assert_eq!((hw.writes.len(), dfe.status(PHY)), (0, DfeStatus::IDLE));
}

#[test]
fn the_windows_go_through_the_common_rates_from_the_fastest() {
    const WATCHED: [Register; 4] = [Register::SnwWindow, Register::Serdes10, Register::Serdes14, Register::Serdes38];
    // The fields of the watched registers after a window.
    const START: [u32; 4] = [0x00c0_2933, 0x0011, 0x0000, 0x1000];
    const AT_6G: [u32; 4] = [0x00c0_a4cc, 0x0011, 0x0020, 0xc080];
    const AT_1_5G: [u32; 4] = [0x00c0_2933, 0x0241, 0x1000_1000, 0x1000];
    for (local, remote, expected) in [
        (0x3f00, 0x3f00, [AT_6G, AT_6G, START, START, AT_1_5G, AT_1_5G, START, START]),
        (0x3f00, 0x2a00, [AT_6G, START, AT_1_5G, START, START, START, START, START]),
        (0x0f00, 0x3f00, [START, START, AT_1_5G, AT_1_5G, START, START, START, START]),
        (0x3000, 0x0300, [START; 8]),
    ] {
        let (mut hw, mut dfe) = (MockDfeHw::new(), DfeController::new());
        (hw.local_rates, hw.remote_rates, hw.fault) = (local, remote, Fault::Loopback);
        dfe.enable_events(&mut hw, PHY);
        // The preparation saves these, and every window starts with them again.
        hw.registers.extend([(Register::Serdes10, 0x0011), (Register::Serdes38, 0x1000)]);
        assert_eq!(dfe.init_phy(&mut hw, PHY), Err(DfeError::NoLoopback));
        let seen = [(); 8].map(|()| {
            hw.event(&mut dfe, EVENT_STEP);
            let [window, serdes10, serdes14, serdes38] = WATCHED.map(|at| hw.get(at));
            let state = if window == AT_6G[0] { DfeState::Armed6g } else { DfeState::Idle };
            assert_eq!(dfe.status(PHY).state, state);
            assert_eq!(hw.get(Register::EventStatus), 0);
            [window, serdes10 & 0x07ff, serdes14 & 0x1000_17e0, serdes38]
        });
        assert_eq!(seen, expected, "{local:#x} {remote:#x}");
    }
}

#[test]
fn an_armed_receiver_has_the_first_gain_and_its_phase() {
    let (hw, dfe) = armed();
    let expected = DfeStatus { state: DfeState::Armed6g, ctle_gain: 0x1d, pi_offset: -1, ..DfeStatus::IDLE };
    assert_eq!(dfe.status(PHY), expected);
    assert_eq!(hw.get(Register::EyeCapture), 0x300);
}

/// Runs an armed receiver up to the end; returns the state, the gain of the loops and the window after each tick.
fn run(hw: &mut MockDfeHw, dfe: &mut DfeController) -> Vec<(DfeState, u32, u32)> {
    let mut steps = Vec::new();
    while dfe.status(PHY).is_adapting() {
        assert!(steps.len() < 20, "{steps:?}");
        hw.tick(dfe);
        let window = hw.get(Register::SnwWindow) & 0x3_ffff;
        steps.push((dfe.status(PHY).state, hw.get(Register::LoopGain), window));
    }
    steps
}

#[test]
fn a_receiver_with_good_taps_settles_in_six_ticks_after_the_first_one() {
    let (mut hw, mut dfe) = armed();
    // The gain goes up at each step: 0x1d, 0x26, 0x25.
    (hw.taps[H1], hw.taps[H2], hw.taps[DLEV]) = (30, 0x3e, 16);
    let expected = [
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::NormalSettle, 5, 0xa4cc),
        (DfeState::NormalSettle, 4, 0xa4cc),
        (DfeState::NormalSettle, 3, 0xa4cc),
        (DfeState::Done, 3, 0x2933),
    ];
    assert_eq!(run(&mut hw, &mut dfe), expected);
    // The last step has gone back from 0x25: `h1` is below its upper limit.
    let status = DfeStatus { state: DfeState::Done, ctle_gain: 0x26, pi_offset: -1, dlev: 16, h1: 30, h2: -2 };
    assert_eq!(dfe.status(PHY), status);
    assert_eq!((hw.get(Register::Serdes14), hw.get(Register::Serdes38)), (0, 0xc080));
    assert_eq!((hw.get(Register::LoopControl), hw.timer_starts), (0, 7));
    // Nothing more happens, but the timer goes on.
    hw.writes.clear();
    hw.tick(&mut dfe);
    assert_eq!((hw.writes.len(), hw.timer_starts), (0, 8));
}

#[test]
fn a_tap_at_its_limit_or_no_amplitude_starts_the_loops_again() {
    let recovery = [
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::CtlePhase, 0, 0xa4cc),
        (DfeState::SatRecovery, 0, 0xa4cc),
        (DfeState::SatRecovery, 0, 0xa4cc),
        (DfeState::SatRecovery, 5, 0xa4cc),
        (DfeState::SatRecovery, 4, 0xa4cc),
        (DfeState::SatRecovery, 3, 0xa4cc),
        (DfeState::Done, 3, 0x2933),
    ];
    for (tap, value, loop_control) in [
        (DLEV, 31, Some(3)),
        (DLEV, 30, None),
        (DLEV, 1, None),
        (DLEV, 0, Some(1)),
        (H1, 31, Some(3)),
        (H1, 30, None),
        (H1, -31, Some(3)),
        (H1, -30, None),
        (H2, 15, Some(3)),
        (H2, 14, None),
        (H2, -15, Some(3)),
        (H3, 7, Some(3)),
        (H3, 6, None),
        (H4, -7, Some(3)),
        (H4, -6, None),
        (H5, -8, Some(3)),
        (H5, 6, None),
    ] {
        let (mut hw, mut dfe) = armed();
        hw.taps[DLEV] = 16;
        hw.taps[tap] = value as u32 & 0x3f;
        let steps = run(&mut hw, &mut dfe);
        assert_eq!(steps == recovery, loop_control.is_some(), "{tap} {value} {steps:?}");
        assert_eq!(hw.get(Register::LoopControl), loop_control.unwrap_or(0), "{tap} {value}");
    }
}

#[test]
fn taps_that_cannot_be_read_do_not_hold_the_link_up() {
    let (mut hw, mut dfe) = armed();
    hw.fault = Fault::Taps;
    assert_eq!(run(&mut hw, &mut dfe).last(), Some(&(DfeState::Done, 3, 0x2933)));
    let status = DfeStatus { state: DfeState::Done, ctle_gain: 0x1d, pi_offset: -1, ..DfeStatus::IDLE };
    assert_eq!(dfe.status(PHY), status);
}

#[test]
fn a_link_that_goes_ends_the_adaptation_and_its_window() {
    let (mut hw, mut dfe) = armed();
    hw.tick(&mut dfe);
    hw.registers.insert(Register::LoopControl, 3);
    assert_eq!(dfe.recalibrate(&mut hw, PHY), Ok(()));
    assert_eq!(dfe.status(PHY), DfeStatus::IDLE);
    assert_eq!((hw.get(Register::SnwWindow), hw.get(Register::LoopControl)), (0x00c0_2933, 0));
    // The count of the windows starts again, so the first one is at 6 Gbit/s.
    hw.event(&mut dfe, EVENT_STEP);
    assert_eq!(dfe.status(PHY).state, DfeState::Armed6g);
}
