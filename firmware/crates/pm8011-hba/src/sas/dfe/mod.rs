//! The adaptation of the receivers for links of 6 Gbit/s, as `dfe_fw_assist.c` of the stock firmware does it.
//!
//! [`DfeController`] keeps the state of every PHY and is driven from three sides: the start and the stop of a PHY, the
//! events of its link and the ticks of a timer. The hardware moves the taps by itself; the firmware calibrates the
//! slicers and the phase before a link, and chooses the gain of the CTLE ([`ctle`]) while the speed negotiation waits
//! in a longer window.
//!
//! The logic knows the chip only as [`DfeHw`]. Source: `re/registers/pm8011-sas-phy.md`, 5.13, whose names `P` and `A`
//! for the registers of the PHY and of its SERDES are used here. Every wait has a limit.

mod calibration;
mod ctle;
mod taps;
#[cfg(test)]
mod tests;

use core::fmt;

use pm8011_pac::sas::{
    EVENT_DFE_IRQ_MASK, EVENT_DFE_OOB_RESET, EVENT_DFE_SNW_STEP, EVENT_SIGNAL, PhyId, SERDES_908_DFE_ENABLE,
    SNW_WINDOW_6G_DFE, SNW_WINDOW_MASK, SNW_WINDOW_NORMAL, SSPL_DFE_ENABLE,
};
use pm8011_proto::sas::{DfeState, MAX_PHYS, NO_DLEV};

use self::calibration::{PHASE_OFFSET, calibrate_loopback_phase, calibrate_offsets, decode_phase, encode_phase};
pub use self::ctle::CtleGain;
use self::ctle::GainFields;
use self::taps::{Tap, read_tap};

/// A register that the adaptation reads and writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Register {
    /// `P+0x14`: the access to a tap.
    TapControl,
    /// `P+0x18`: a part of it is cleared during the calibration of the slicers.
    Config18,
    /// `P+0x1c`: a part of it is cleared during the calibration of the slicers.
    Config1c,
    /// `P+0x34`: the gain of the loops.
    LoopGain,
    /// `P+0x4c`: the start and the end of the calibration.
    CalibrationTrigger,
    /// `P+0x50`: the mode.
    Mode,
    /// `P+0x64`: the samples of the first slicer of a pair and their start.
    Samples0,
    /// `P+0x68`: the samples of the second slicer of a pair.
    Samples1,
    /// `P+0x1000`: the control of the PHY.
    Control,
    /// `P+0x1004`: bit 27 lets the errors of the eye through.
    LinkSetup,
    /// `P+0x101c`: the use of the DFE by the link layer.
    LinkDfe,
    /// `P+0x1020`: the mask of the events.
    EventMask,
    /// `P+0x1024`: the events; writing ones clears them.
    EventStatus,
    /// `P+0x1050`: bit 20 takes the receiver off the line.
    ReceiverControl,
    /// `P+0x1070`: bit 0 is clear while the phase is measured over the own transmitter.
    Setup1070,
    /// `P+0x107c`: the length of the window of the speed negotiation.
    SnwWindow,
    /// `A+0x08`: the transmitter at 6 Gbit/s.
    Transmitter6g,
    /// `A+0x10`.
    Serdes10,
    /// `A+0x14`: a part of the gain of the CTLE among others.
    Serdes14,
    /// `A+0x20`: bits 2:0 lead the transmitter to the receiver.
    Serdes20,
    /// `A+0x28`.
    Serdes28,
    /// `A+0x30`: the multiplexer of the slicers.
    Serdes30,
    /// `A+0x38`: a part of the gain of the CTLE among others.
    Serdes38,
    /// `A+0x40`: the capture of the phase and its offset.
    EyeCapture,
    /// `A+0x50`: bits 1:0 stop and start the loops.
    LoopControl,
    /// `0xbf820908`, common for all PHYs.
    Common908,
}

/// A register that the adaptation only reads.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Status {
    /// `P+0x1010`: the negotiated rate.
    LinkRate,
    /// `P+0x1028`: bit 3 is set when the link is ready.
    Link,
    /// `P+0x1074`: the rates of this side.
    LocalRates,
    /// `P+0x1078`: the rates of the other side.
    RemoteRates,
    /// `A+0x44`: the phase of the receiver.
    Phase,
}

/// The chip as the adaptation sees it.
pub trait DfeHw {
    /// Returns the value of a register.
    fn read(&mut self, phy: PhyId, register: Register) -> u32;

    /// Writes a register.
    fn write(&mut self, phy: PhyId, register: Register, value: u32);

    /// Returns the value of a register that is only read.
    fn read_status(&mut self, phy: PhyId, status: Status) -> u32;

    /// Waits for at least the given time.
    fn udelay(&mut self, us: u32);

    /// Returns whether the timer of the adaptation has expired since [`DfeHw::start_timer`], and stops it if so.
    fn take_timer_tick(&mut self) -> bool;

    /// Starts the timer for one more tick.
    fn start_timer(&mut self);
}

/// Why a calibration of a receiver has failed. The PHY works on without it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfeError {
    /// The calibration of the slicers has not started: `P+0x4c` bit 30.
    CalibrationStart,
    /// An access to a tap has not ended: `P+0x14` bit 14.
    TapAccess,
    /// The slicers have not given their samples: `P+0x64` bit 31.
    Samples,
    /// The PHY has got no link at 6 Gbit/s with itself.
    NoLoopback,
    /// The error of the eye could not be cleared: `P+0x1024` bit 1.
    EyeError,
    /// An edge of the eye was not found.
    NoEyeEdge,
}

impl DfeError {
    /// Returns the text of the error.
    pub const fn text(self) -> &'static str {
        match self {
            Self::CalibrationStart => "no cal start",
            Self::TapAccess => "tap busy",
            Self::Samples => "no samples",
            Self::NoLoopback => "no loopback link",
            Self::EyeError => "eye error stays",
            Self::NoEyeEdge => "no eye edge",
        }
    }
}

impl fmt::Display for DfeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.text())
    }
}

impl core::error::Error for DfeError {}

/// What `PHY_INFO` tells about the receiver of a PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DfeStatus {
    /// How far the adaptation is.
    pub state: DfeState,
    /// The code of the gain of the CTLE, 0 when the link is not at 6 Gbit/s.
    pub ctle_gain: u8,
    /// The offset of the phase interpolator.
    pub pi_offset: i8,
    /// The amplitude at the last look, [`NO_DLEV`] before it.
    pub dlev: u8,
    /// The first tap at the last look.
    pub h1: i8,
    /// The second tap at the last look.
    pub h2: i8,
}

impl DfeStatus {
    /// The status of a receiver that is not adapted.
    pub const IDLE: Self = Self { state: DfeState::Idle, ctle_gain: 0, pi_offset: 0, dlev: NO_DLEV, h1: 0, h2: 0 };

    /// Returns whether the adaptation runs now.
    pub const fn is_adapting(&self) -> bool {
        match self.state {
            DfeState::Armed6g | DfeState::CtlePhase | DfeState::SatRecovery | DfeState::NormalSettle => true,
            DfeState::Idle | DfeState::Done => false,
        }
    }
}

/// The rates at 6 Gbit/s among those that both sides offer, bits 13:12 of `P+0x1074` and `P+0x1078` moved to 5:4.
const COMMON_6G: u32 = 0x30;
/// The rates at 3 Gbit/s.
const COMMON_3G: u32 = 0x0c;
/// The most steps of a speed negotiation: one for each rate.
const MAX_SNW_STEPS: u8 = 6;
/// The bit of `A+0x38` that is set at 6 Gbit/s.
const SERDES38_6G: u32 = 0x80;
/// The bits of `A+0x50`: 3 stops the loops of a receiver whose taps are at their limits, 1 is for one without an
/// amplitude.
const LOOP_CONTROL: u32 = 3;
/// The gain of the loops in `P+0x34`.
const LOOP_GAIN: u32 = 0xf;

/// The fields that a link changes and the next one needs as they were (`aap2.mem` `0x9c85cc58..0x9c85cd88`).
const SAVED_FIELDS: [(Register, u32); 5] = [
    (Register::Serdes10, 0x0000_07ff),
    (Register::Serdes14, 0x1000_17e0),
    (Register::Serdes38, 0x0000_f080),
    (Register::EyeCapture, PHASE_OFFSET),
    (Register::LoopGain, LOOP_GAIN),
];

/// The receiver of one PHY.
#[derive(Debug, Clone, Copy)]
struct Receiver {
    /// It is [`DfeStatus::IDLE`] as a whole while the state is [`DfeState::Idle`].
    status: DfeStatus,
    gain: CtleGain,
    /// The number of the tick since the first step of the CTLE.
    tick: u8,
    /// The steps of the speed negotiation since the last OOB.
    snw_steps: u8,
    /// The OOB of this link was handled, and its event is masked.
    is_oob_handled: bool,
    /// The values of [`SAVED_FIELDS`].
    saved: [u32; SAVED_FIELDS.len()],
    /// The correction of the phase from the measurement over the own transmitter.
    phase_correction: i8,
}

/// The receivers of all PHYs.
#[derive(Debug)]
pub struct DfeController {
    receivers: [Receiver; MAX_PHYS],
}

impl DfeController {
    /// Returns the controller before the first [`DfeController::init_phy`].
    pub const fn new() -> Self {
        let receiver = Receiver {
            status: DfeStatus::IDLE,
            gain: CtleGain::START_6G,
            tick: 0,
            snw_steps: 0,
            is_oob_handled: false,
            saved: [0; SAVED_FIELDS.len()],
            phase_correction: 0,
        };
        Self { receivers: [receiver; MAX_PHYS] }
    }

    /// Prepares a receiver once after the setup of the block (`aap2.mem` `0x9c85f828`).
    ///
    /// All eight PHYs must be held in reset: the measurement of the phase changes a register that is common for them.
    ///
    /// # Errors
    ///
    /// The first [`DfeError`]. The preparation has gone through all the same, without the calibration that has failed.
    #[inline(never)]
    pub fn init_phy(&mut self, hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
        modify(hw, phy, Register::LinkDfe, 0, SSPL_DFE_ENABLE);
        modify(hw, phy, Register::EyeCapture, PHASE_OFFSET, 0);
        let receiver = self.receiver(phy);
        for (value, (register, mask)) in receiver.saved.iter_mut().zip(SAVED_FIELDS) {
            *value = hw.read(phy, register) & mask;
        }
        let offsets = calibrate_offsets(hw, phy);
        let phase = calibrate_loopback_phase(hw, phy);
        receiver.phase_correction = phase.unwrap_or(0);
        receiver.apply_phase(hw, phy, 0);
        modify(hw, phy, Register::Common908, 0, SERDES_908_DFE_ENABLE);
        offsets.and(phase.map(|_| ()))
    }

    /// Prepares a receiver whose power was off while other PHYs work. The correction of the phase stays: it cannot be
    /// measured then.
    ///
    /// # Errors
    ///
    /// [`DfeError`] when the slicers were not calibrated.
    pub fn wake_phy(&mut self, hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
        let result = calibrate_offsets(hw, phy);
        self.receiver(phy).apply_phase(hw, phy, 0);
        result
    }

    /// Calibrates the slicers again after the loss or a reset of the link. The PHY is held in reset.
    ///
    /// # Errors
    ///
    /// [`DfeError`] when the slicers were not calibrated.
    pub fn recalibrate(&mut self, hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
        modify(hw, phy, Register::LoopControl, LOOP_CONTROL, 0);
        self.reset_link(hw, phy);
        calibrate_offsets(hw, phy)
    }

    /// Forgets the link of a PHY, which goes down or starts its OOB again.
    pub fn reset_link(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        let receiver = self.receiver(phy);
        receiver.abort(hw, phy);
        receiver.snw_steps = 0;
        receiver.is_oob_handled = false;
    }

    /// Clears the events of the adaptation and lets them through, before the PHY leaves its reset.
    pub fn enable_events(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        hw.write(phy, Register::EventStatus, EVENT_DFE_IRQ_MASK);
        self.receiver(phy).is_oob_handled = false;
        modify(hw, phy, Register::EventMask, 0, EVENT_DFE_IRQ_MASK);
    }

    /// Handles the events of a link from a reading of `P+0x1024` (`aap2.mem` `0x9c85f700`).
    ///
    /// It clears those of the OOB and of the speed negotiation. The signal belongs to the caller, who clears it.
    pub fn handle_phy_events(&mut self, hw: &mut impl DfeHw, phy: PhyId, events: u32) {
        let active = hw.read(phy, Register::EventMask) & events;
        let receiver = self.receiver(phy);
        if active & (EVENT_DFE_OOB_RESET | EVENT_SIGNAL) != 0 {
            receiver.on_oob(hw, phy);
        }
        if active & EVENT_DFE_OOB_RESET != 0 {
            hw.write(phy, Register::EventStatus, EVENT_DFE_OOB_RESET);
        }
        if active & EVENT_DFE_SNW_STEP != 0 {
            receiver.on_snw_step(hw, phy);
            hw.write(phy, Register::EventStatus, EVENT_DFE_SNW_STEP);
        }
    }

    /// Does the next step of every receiver when the timer has expired (`aap2.mem` `0x9c85f218`).
    pub fn poll_timer(&mut self, hw: &mut impl DfeHw) {
        if !hw.take_timer_tick() {
            return;
        }
        for (phy, receiver) in PhyId::ALL.into_iter().zip(&mut self.receivers) {
            receiver.step(hw, phy);
        }
        hw.start_timer();
    }

    /// Returns what is known of the receiver of a PHY.
    pub fn status(&self, phy: PhyId) -> DfeStatus {
        self.receivers[usize::from(phy.number())].status
    }

    fn receiver(&mut self, phy: PhyId) -> &mut Receiver {
        &mut self.receivers[usize::from(phy.number())]
    }
}

impl Default for DfeController {
    fn default() -> Self {
        Self::new()
    }
}

impl Receiver {
    /// Ends the adaptation, and the longer window of the speed negotiation with it.
    fn abort(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        if self.status.is_adapting() {
            modify(hw, phy, Register::SnwWindow, SNW_WINDOW_MASK, SNW_WINDOW_NORMAL);
        }
        self.status = DfeStatus::IDLE;
        self.tick = 0;
    }

    fn restore_fields(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        for (value, (register, mask)) in self.saved.into_iter().zip(SAVED_FIELDS) {
            modify(hw, phy, register, mask, value);
        }
        self.note_phase(self.saved_phase());
    }

    /// Records the offset of the phase for the host. That of a receiver which is not adapted is no news: the register
    /// has it all the same.
    fn note_phase(&mut self, offset: i32) {
        if self.status.state != DfeState::Idle {
            self.status.pi_offset = offset as i8;
        }
    }

    /// Returns the offset of the phase in [`Receiver::saved`]: a sign and three bits.
    fn saved_phase(&self) -> i32 {
        let [_, _, _, eye_capture, _] = self.saved;
        decode_phase(eye_capture)
    }

    /// Writes the offset of the phase: the saved one, the measured correction and `delta` of the gain (`aap2.mem`
    /// `0x9c85cdf4..0x9c85ce78`).
    fn apply_phase(&mut self, hw: &mut impl DfeHw, phy: PhyId, delta: i32) {
        let field = encode_phase(delta + i32::from(self.phase_correction) + self.saved_phase());
        modify(hw, phy, Register::EyeCapture, PHASE_OFFSET, field);
        self.note_phase(decode_phase(field));
    }

    fn apply_gain(&mut self, hw: &mut impl DfeHw, phy: PhyId, gain: CtleGain) {
        let GainFields { bits_014, bits_038, phase_delta } = gain.fields();
        modify(hw, phy, Register::Serdes14, GainFields::MASK_014, bits_014);
        modify(hw, phy, Register::Serdes38, GainFields::MASK_038, bits_038);
        self.apply_phase(hw, phy, phase_delta);
        self.gain = gain;
        self.status.ctle_gain = gain.code();
    }

    /// Prepares the receiver for a new link, once for each (`aap2.mem` `0x9c85f42c`).
    fn on_oob(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        if self.is_oob_handled {
            return;
        }
        self.is_oob_handled = true;
        self.abort(hw, phy);
        self.snw_steps = 0;
        self.restore_fields(hw, phy);
        self.apply_phase(hw, phy, 0);
        modify(hw, phy, Register::LoopControl, LOOP_CONTROL, 0);
        modify(hw, phy, Register::Common908, 0, SERDES_908_DFE_ENABLE);
        hw.write(phy, Register::EventStatus, EVENT_DFE_OOB_RESET);
        modify(hw, phy, Register::EventMask, EVENT_DFE_OOB_RESET, 0);
    }

    /// Sets the receiver to the rate of the next window of the speed negotiation (`aap2.mem` `0x9c85f4ec`): the
    /// windows go through the common rates from the fastest one.
    fn on_snw_step(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        self.restore_fields(hw, phy);
        self.is_oob_handled = false;
        hw.write(phy, Register::EventStatus, EVENT_DFE_OOB_RESET);
        modify(hw, phy, Register::EventMask, 0, EVENT_DFE_OOB_RESET);
        modify(hw, phy, Register::LoopControl, LOOP_CONTROL, 0);
        if self.snw_steps >= MAX_SNW_STEPS {
            // More windows than there are rates: the next OOB starts the count again.
            return self.abort(hw, phy);
        }
        self.snw_steps += 1;
        let rates = hw.read_status(phy, Status::LocalRates) & hw.read_status(phy, Status::RemoteRates);
        let common = (rates >> 8) & 0xff;
        let mut offered = (0..6).map(|place| 0x20_u32 >> place).filter(|rate| common & rate != 0);
        let Some(rate) = offered.nth(usize::from(self.snw_steps) - 1) else { return };
        if rate & COMMON_6G != 0 {
            modify(hw, phy, Register::SnwWindow, SNW_WINDOW_MASK, SNW_WINDOW_6G_DFE);
            // The state goes first: the gain records its phase only for a receiver that is not idle.
            self.status.state = DfeState::Armed6g;
            self.tick = 0;
            self.apply_gain(hw, phy, CtleGain::START_6G);
            modify(hw, phy, Register::Serdes38, 0, SERDES38_6G);
        } else if rate & COMMON_3G != 0 {
            self.abort(hw, phy);
            modify(hw, phy, Register::Serdes38, SERDES38_6G, 0);
        } else {
            self.abort(hw, phy);
            modify(hw, phy, Register::Serdes14, 0, 0x1000_1000);
            modify(hw, phy, Register::Serdes10, 0x07fe, 0x0240);
        }
    }

    /// Does what the state and the number of the tick ask for.
    fn step(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        self.tick = self.tick.saturating_add(1);
        match (self.status.state, self.tick) {
            (DfeState::Idle | DfeState::Done, _) => {}
            (DfeState::Armed6g, _) => {
                self.status.state = DfeState::CtlePhase;
                self.tick = 0;
            }
            (DfeState::CtlePhase, 0..=2) => self.adapt_gain(hw, phy),
            (DfeState::CtlePhase, _) => self.check_taps(hw, phy),
            (DfeState::SatRecovery, 0..=4) => {}
            (DfeState::SatRecovery, tick @ 5..=7) => set_loop_gain(hw, phy, 10 - u32::from(tick)),
            (DfeState::SatRecovery, _) => self.finish(hw, phy),
            (DfeState::NormalSettle, tick @ 0..=5) => set_loop_gain(hw, phy, 8 - u32::from(tick)),
            (DfeState::NormalSettle, _) => {
                self.adapt_gain(hw, phy);
                self.finish(hw, phy);
            }
        }
    }

    /// Moves the gain by one step. Without a reading of the taps it stays.
    fn adapt_gain(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        if self.read_levels(hw, phy).is_err() {
            return;
        }
        let gain = self.gain.next(self.status.h1, self.status.h2, self.status.dlev);
        if gain != self.gain {
            self.apply_gain(hw, phy, gain);
        }
    }

    /// Reads the first two taps and the amplitude.
    fn read_levels(&mut self, hw: &mut impl DfeHw, phy: PhyId) -> Result<(), DfeError> {
        let h1 = read_tap(hw, phy, Tap::H1)?;
        let h2 = read_tap(hw, phy, Tap::H2)?;
        let dlev = read_tap(hw, phy, Tap::Dlev)?;
        // The register has six bits for a value.
        (self.status.h1, self.status.h2, self.status.dlev) = (h1 as i8, h2 as i8, dlev as u8);
        Ok(())
    }

    /// Looks whether the hardware can go on from its taps (`aap2.mem` `0x9c85d8d8`). Taps that cannot be read say
    /// nothing against it.
    fn check_taps(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        let is_at_limit = self.read_levels(hw, phy).and_then(|()| {
            let mut is_at_limit =
                self.status.dlev == 31 || self.status.h1.unsigned_abs() >= 31 || self.status.h2.unsigned_abs() >= 15;
            for tap in [Tap::H3, Tap::H4, Tap::H5] {
                is_at_limit |= read_tap(hw, phy, tap)?.abs() >= 7;
            }
            Ok(is_at_limit)
        });
        self.status.state = match is_at_limit {
            Ok(true) => {
                modify(hw, phy, Register::LoopControl, 0, LOOP_CONTROL);
                DfeState::SatRecovery
            }
            Ok(false) if self.status.dlev == 0 => {
                modify(hw, phy, Register::LoopControl, LOOP_CONTROL, 1);
                DfeState::SatRecovery
            }
            Ok(false) | Err(_) => {
                set_loop_gain(hw, phy, 5);
                DfeState::NormalSettle
            }
        };
    }

    fn finish(&mut self, hw: &mut impl DfeHw, phy: PhyId) {
        modify(hw, phy, Register::SnwWindow, SNW_WINDOW_MASK, SNW_WINDOW_NORMAL);
        self.status.state = DfeState::Done;
    }
}

fn set_loop_gain(hw: &mut impl DfeHw, phy: PhyId, gain: u32) {
    modify(hw, phy, Register::LoopGain, LOOP_GAIN, gain);
}

/// Clears the bits of `clear` in a register and sets those of `set`.
fn modify(hw: &mut impl DfeHw, phy: PhyId, register: Register, clear: u32, set: u32) {
    let value = hw.read(phy, register);
    hw.write(phy, register, (value & !clear) | set);
}

/// Asks `is_done` up to `polls` times, 1 µs apart, and returns whether it was.
fn poll<H: DfeHw>(hw: &mut H, polls: u32, mut is_done: impl FnMut(&mut H) -> bool) -> bool {
    for _ in 0..polls {
        if is_done(hw) {
            return true;
        }
        hw.udelay(1);
    }
    false
}
