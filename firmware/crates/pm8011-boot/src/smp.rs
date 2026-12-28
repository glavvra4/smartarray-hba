//! The release of cores 0 and 4 from the boot core.
//!
//! The protocol is in `re/registers/pm8011-memory-uart-boot.md`, 2.5. The released core starts at the reset vector and
//! answers in `_secondary_park` of `src/firmware/start.rs`.

use core::fmt;

use pm8011_pac::mailbox::{ANSWER_RUNNING, ANSWER_STARTED, COMMAND_CONTINUE, COMMAND_START};
use pm8011_pac::mbic::{CORE_START, CoreId};
use pm8011_pac::periph;

use crate::arch::mips;
use crate::time;

/// The longest wait for an answer.
const ANSWER_TIMEOUT_US: u32 = 100_000;

/// A core that another one starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SecondaryCore {
    /// Core 0.
    Iop,
    /// Core 4.
    Aap2,
}

/// The core did not answer in time; the value is the answer it did not give.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NoAnswer(pub u32);

impl fmt::Display for NoAnswer {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "the core did not answer {:#04x}", self.0)
    }
}

impl core::error::Error for NoAnswer {}

/// Starts a core and brings it through the handshake; it sleeps afterwards.
///
/// # Errors
///
/// [`NoAnswer`] when the core is silent, before or in the middle of the handshake.
pub fn start(core: SecondaryCore) -> Result<(), NoAnswer> {
    let mailbox = periph::boot_mailbox();
    let (id, command, answer) = match core {
        SecondaryCore::Iop => (CoreId::Iop, &mailbox.iop_command, &mailbox.iop_answer),
        SecondaryCore::Aap2 => (CoreId::Aap2, &mailbox.aap2_command, &mailbox.aap2_answer),
    };
    let wait_for = |expected: u32| {
        let answered = time::wait_until(ANSWER_TIMEOUT_US, || answer.read() == expected);
        if answered { Ok(()) } else { Err(NoAnswer(expected)) }
    };

    // The SRAM keeps its content over a warm reset.
    answer.write(0);
    command.write(COMMAND_START);
    mips::sync();
    let mbic = periph::mbic_of(id);
    mbic.ipi_request.write(0);
    mbic.core_control.modify(|control| control | CORE_START);
    wait_for(ANSWER_STARTED)?;
    command.write(COMMAND_CONTINUE);
    mips::sync();
    wait_for(ANSWER_RUNNING)
}
