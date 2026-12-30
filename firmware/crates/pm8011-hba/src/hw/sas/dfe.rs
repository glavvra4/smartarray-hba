//! The registers and the timer behind [`DfeHw`].

use pm8011_boot::arch::mips;
use pm8011_boot::line::LineBuf;
use pm8011_boot::time;
use pm8011_pac::mbic::{
    TIMER_DIVIDER_1MHZ, TIMER_RELOAD_START, TIMER2_BIT, TIMER2_MODE_DFE, TIMER2_MODE_MASK, TIMER2_MODE_SHIFT,
};
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::periph;
use pm8011_pac::sas::PhyId;

use super::log;
use crate::sas::dfe::{DfeError, DfeHw, Register, Status};

/// The limit for the first tick of the timer. Its period is not known from the stock firmware.
const FIRST_TICK_TIMEOUT_US: u32 = 100_000;
/// The period of the ticks without the timer in clocks of `CP0 Count` at 250 MHz: 200 us, as the timer has it.
const FALLBACK_TICK_CLKS: u32 = 50_000;

/// The receivers of the PHYs and the timer 2 of the MBIC, which paces their adaptation.
pub(super) struct DfeRegisters {
    /// Whether the timer has ticked at the start. Without it `CP0 Count` gives a tick each ~200 us.
    has_timer: bool,
    /// `CP0 Count` at the last tick without the timer.
    last_fallback_count: u32,
}

impl DfeRegisters {
    /// Returns the registers before [`DfeRegisters::set_up_timer`].
    pub(super) const fn new() -> Self {
        Self { has_timer: false, last_fallback_count: 0 }
    }

    /// Sets the timer up, logs how long its first tick takes and leaves it running.
    pub(super) fn set_up_timer(&mut self) {
        let mbic = periph::mbic();
        mbic.timer_divider.write(TIMER_DIVIDER_1MHZ);
        mbic.timer_mode.modify(|mode| (mode & !TIMER2_MODE_MASK) | (TIMER2_MODE_DFE << TIMER2_MODE_SHIFT));
        mbic.timer_irq_mask.modify(|mask| mask & !TIMER2_BIT);
        stop_timer();
        mbic.timer_status.write(TIMER2_BIT);
        self.has_timer = true;
        let start = mips::read_count();
        self.start_timer();
        self.has_timer = time::wait_until(FIRST_TICK_TIMEOUT_US, || mbic.timer_status.read() & TIMER2_BIT != 0);
        let period = mips::read_count().wrapping_sub(start);
        let mut line = LineBuf::with("DFE: timer 2 ");
        if self.has_timer {
            // `CP0 Count` runs at 250 MHz.
            line.put_dec_field("tick in ", period).put_str(" clk");
        } else {
            stop_timer();
            self.last_fallback_count = mips::read_count();
            line.put_str("is silent, 200 us ticks");
        }
        log::event(&mut line);
    }
}

impl DfeHw for DfeRegisters {
    fn read(&mut self, phy: PhyId, register: Register) -> u32 {
        cell(phy, register).read()
    }

    fn write(&mut self, phy: PhyId, register: Register, value: u32) {
        cell(phy, register).write(value);
    }

    fn read_status(&mut self, phy: PhyId, status: Status) -> u32 {
        let registers = periph::sas_phy(phy);
        match status {
            Status::LinkRate => registers.link_rate.read(),
            Status::Link => registers.link_status.read(),
            Status::LocalRates => registers.snw_local_cap.read(),
            Status::RemoteRates => registers.snw_remote_cap.read(),
            Status::Phase => periph::serdes(phy).pi_status.read(),
        }
    }

    fn udelay(&mut self, us: u32) {
        time::udelay(us);
    }

    fn take_timer_tick(&mut self) -> bool {
        if !self.has_timer {
            let count = mips::read_count();
            let is_due = count.wrapping_sub(self.last_fallback_count) >= FALLBACK_TICK_CLKS;
            if is_due {
                self.last_fallback_count = count;
            }
            return is_due;
        }
        let status = &periph::mbic().timer_status;
        if status.read() & TIMER2_BIT == 0 {
            return false;
        }
        stop_timer();
        status.write(TIMER2_BIT);
        true
    }

    fn start_timer(&mut self) {
        if self.has_timer {
            let [timer2, _, _] = &periph::mbic().timer_reload;
            timer2.write(TIMER_RELOAD_START | 1);
        }
    }
}

/// Logs a calibration that has failed.
pub(super) fn log_failure(phy: PhyId, result: Result<(), DfeError>) {
    if let Err(error) = result {
        let mut line = LineBuf::new();
        line.put_dec_field("PHY ", u32::from(phy.number())).put_str(": DFE: ").put_str(error.text());
        log::event(&mut line);
    }
}

fn stop_timer() {
    let [timer2, _, _] = &periph::mbic().timer_reload;
    timer2.write(0);
    timer2.write(TIMER_RELOAD_START);
}

fn cell(phy: PhyId, register: Register) -> &'static ReadWrite<u32> {
    let (registers, serdes) = (periph::sas_phy(phy), periph::serdes(phy));
    match register {
        Register::TapControl => &registers.dfe_tap_ctrl,
        Register::Config18 => &registers.dfe_cfg_018,
        Register::Config1c => &registers.dfe_cfg_01c,
        Register::LoopGain => &registers.dfe_loop_gain,
        Register::CalibrationTrigger => &registers.dfe_cal_trigger,
        Register::Mode => &registers.dfe_mode,
        Register::Samples0 => &registers.slicer_sample[0],
        Register::Samples1 => &registers.slicer_sample[1],
        Register::Control => &registers.control,
        Register::LinkSetup => &registers.setup_1004,
        Register::LinkDfe => &registers.sspl_dfe_ctrl,
        Register::EventMask => &registers.event_mask,
        Register::EventStatus => &registers.event_status,
        Register::ReceiverControl => &registers.pattern_control,
        Register::Setup1070 => &registers.setup_1070,
        Register::SnwWindow => &registers.snw_window,
        Register::Transmitter6g => &serdes.transmitter[2],
        Register::Serdes10 => &serdes.dfe_010,
        Register::Serdes14 => &serdes.dfe_014,
        Register::Serdes20 => &serdes.transmitter_020,
        Register::Serdes28 => &serdes.transmitter_028,
        Register::Serdes30 => &serdes.dfe_030,
        Register::Serdes38 => &serdes.dfe_038,
        Register::EyeCapture => &serdes.eye_capture,
        Register::LoopControl => &serdes.dfe_control,
        Register::Common908 => &periph::sas().setup_908,
    }
}
