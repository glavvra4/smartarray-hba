//! The hardware queues of the GSM: the setup that the ILA and AAP1 do on a stock board.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 4.3. The numbers in the code are the steps there.

use pm8011_boot::arch::mips;
use pm8011_boot::time;
use pm8011_pac::gsm::ConfigRegisters;
use pm8011_pac::pcie::{INBOUND_ENABLE, QueueId, QueueOp};
use pm8011_pac::periph;
use pm8011_pac::spc::RESET_GSM;

use super::log;
use crate::gsm_queues::{QueuePlan, sas_pools};

/// The pause between two steps of the reset.
const SETTLE_US: u32 = 10;
/// The events of the wrapper that restart the link; they are masked during the reset of the GSM.
const LINK_EVENTS: u32 = 0x3;
/// The operations of a ring that are used: free, post and complete.
const USED_OPS: usize = 3;

/// How the queues were found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Start {
    /// The ILA had set up the queue of the host, and it stays as it is.
    Warm,
    /// Nothing was set up; the GSM was reset.
    Cold,
    /// The queue of the host was not the one of the ILA, but its port is open, so the GSM was not reset.
    Open,
}

impl Start {
    /// Returns the name for the console.
    pub(super) const fn name(self) -> &'static str {
        match self {
            Self::Warm => "Warm",
            Self::Cold => "Cold",
            Self::Open => "Open",
        }
    }
}

/// Sets up all queues by a plan and fills the SAS ones with free elements.
///
/// Nothing may use the queues. This comes after everything that reads what the ILA has left in the GSM, the start of
/// the PCIe core and the handoff with the SAS address of the board, because the reset loses it. It comes before
/// the setup of the BDMA engine and of the SAS block (the steps 10 and 11).
pub(super) fn init_queues(plan: &QueuePlan) -> Start {
    let (config, rings) = (periph::gsm_config(), periph::gsm_rings());
    let host = usize::from(QueueId::HOST.number());
    let is_warm = rings.descriptors[host].word.read() == plan.descriptor(QueueId::HOST).raw();
    let is_open = periph::pcie_wrapper().inbound_control.read() & INBOUND_ENABLE != 0;
    let start = match (is_warm, is_open) {
        (true, _) => Start::Warm,
        (false, false) => Start::Cold,
        (false, true) => Start::Open,
    };
    if start == Start::Cold {
        // 1.
        log::keep_across(reset_gsm);
    }
    if start == Start::Open {
        // Close the host inbound port while rewriting descriptors and clearing stale ring pointers.
        periph::pcie_wrapper().inbound_control.modify(|control| control & !INBOUND_ENABLE);
        mips::sync();
    }
    // 2 to 4. The host may have written to its queue already, so the one of the ILA is not touched.
    for (number, descriptor) in plan.descriptors().iter().enumerate() {
        if start == Start::Warm && number == host {
            continue;
        }
        rings.descriptors[number].word.write(descriptor.raw());
        for state in &rings.state[number][..USED_OPS] {
            state.word.write(0);
        }
        if start == Start::Open {
            for pointer in &rings.pointers[number][..USED_OPS] {
                pointer.word.write(0);
            }
        }
    }
    // 5.
    for cell in periph::gsm_sink() {
        cell.write(0);
    }
    // 6.
    clear_errors(config);
    // 7.
    let mode = periph::spc().setup_028.read() & 1;
    config.setup_000.modify(|setup| (setup & !1) | (mode ^ 1));
    // 8. The queues are polled: no interrupt vector has a source.
    config.vector_limit.write(0);
    for vector in &config.vectors {
        vector.word.write(0);
    }
    mips::sync();
    // 9.
    for pool in sas_pools(plan) {
        let port = periph::gsm_queue(pool.queue, QueueOp::Free);
        for slot in 0..pool.depth {
            port.write(pool.element(slot));
        }
    }
    mips::sync();
    start
}

/// Resets the memory and the controller of the queues; the contents are lost.
fn reset_gsm() {
    let (spc, wrapper) = (periph::spc(), periph::pcie_wrapper());
    wrapper.event_mask.modify(|mask| mask & !LINK_EVENTS);
    spc.reset.modify(|reset| reset & !RESET_GSM);
    time::udelay(SETTLE_US);
    spc.reset.modify(|reset| reset | RESET_GSM);
    time::udelay(SETTLE_US);
    wrapper.event_mask.modify(|mask| mask | LINK_EVENTS);
}

/// Clears the errors from before the setup and leaves their interrupts off.
fn clear_errors(config: &ConfigRegisters) {
    for (errors, enable) in config.memory_errors.iter().zip(&config.memory_error_enable) {
        enable.word.write(0);
        errors.word.write(0x1f);
    }
    for (errors, enable) in config.access_errors.iter().zip(&config.access_error_enable) {
        enable.word.write(0);
        errors.word.write(0x00ff_ffff);
    }
    config.error_enable_098.word.write(0);
    config.errors_090.word.write(0x001f_0000);
    config.error_enable_0a8.word.write(0);
    config.errors_0a0.word.write(0x00ff_ffff);
    for (errors, enable) in config.ring_errors.iter().zip(&config.ring_error_enable) {
        enable.word.write(0);
        errors.word.write(0x0001_0101);
    }
}
