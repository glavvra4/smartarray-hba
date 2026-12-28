//! The start-up mailbox in the shared SRAM through which core 2 releases the other two.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 2.5. It is memory, not a device, but the cores share it, so every
//! access is volatile and uncached.

use crate::mmio::ReadWrite;

/// The words at [`crate::addr::BOOT_MAILBOX`].
#[repr(C)]
pub struct Mailbox {
    /// The mode: 2 is ZMR (no DDR2), 0 is FFR.
    pub mode: ReadWrite<u32>,
    /// The number of the flash image.
    pub image: ReadWrite<u32>,
    /// The address of the initstring.
    pub initstring: ReadWrite<u32>,
    /// The answer of core 4.
    pub aap2_answer: ReadWrite<u32>,
    /// The command to core 4.
    pub aap2_command: ReadWrite<u32>,
    /// The answer of core 0.
    pub iop_answer: ReadWrite<u32>,
    /// The command to core 0.
    pub iop_command: ReadWrite<u32>,
}

/// The first command: the core may answer.
pub const COMMAND_START: u32 = 1;
/// The second command: the core may go on.
pub const COMMAND_CONTINUE: u32 = 2;
/// The answer to [`COMMAND_START`].
pub const ANSWER_STARTED: u32 = 0x11;
/// The answer to [`COMMAND_CONTINUE`].
pub const ANSWER_RUNNING: u32 = 0x12;

#[cfg(test)]
mod tests {
    use super::Mailbox;

    // The specification gives the offsets of the pairs as `0x14 - 2 * cpu` and `0x18 - 2 * cpu`.
    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            Mailbox, size 0x1c,
            mode: 0x00, image: 0x04, initstring: 0x08, aap2_answer: 0x0c, aap2_command: 0x10, iop_answer: 0x14,
            iop_command: 0x18,
        }
    }
}
