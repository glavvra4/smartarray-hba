//! SPC, the top-level control: block resets, straps, the revision, the DDR2 clock.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 4.2; the chip reset is from `pm8011-pcie-dma.md`, 1.3.

use crate::mmio::{ReadOnly, ReadWrite, gap};

/// The registers at [`crate::addr::SPC`].
#[repr(C)]
pub struct RegisterBlock {
    /// The resets of the blocks: a set bit lets the block run.
    pub reset: ReadWrite<u32>,
    _gap004: [u32; gap(0x04, 0x08)],
    /// The configuration straps.
    pub straps: ReadOnly<u32>,
    _gap00c: [u32; gap(0x0c, 0x24)],
    /// The revision of the chip, see [`AsicRevision`].
    pub asic_revision: ReadOnly<u32>,
    /// Bit 0 decides bit 0 of [`crate::gsm::ConfigRegisters::setup_000`]; the meaning is not established.
    pub setup_028: ReadOnly<u32>,
    _gap02c: [u32; gap(0x2c, 0xb8)],
    /// The DDR2 clock in bits 1:0, see [`DdrClock`].
    pub ddr_clock: ReadWrite<u32>,
}

/// The value the ILA writes to `reset` before it initializes the DDR2.
pub const RESET_BEFORE_DDR: u32 = 0x87ff_01ff;
/// The bits of `reset` that belong to the GSM.
pub const RESET_GSM: u32 = 0x28;
/// The bits of `reset` that belong to the PCIe core and its SERDES.
pub const RESET_PCIE: u32 = 0x3 << 20;
/// The one of [`RESET_PCIE`] that the ILA sets first after it has set the SERDES up.
pub const RESET_PCIE_FIRST: u32 = 1 << 20;
/// The bit of `reset` that restarts the whole chip when it is cleared and set.
pub const RESET_CHIP: u32 = 1 << 31;

/// The strap that enables the UART console when there is no SEEPROM.
pub const STRAP_UART_CONSOLE: u32 = 1 << 25;

/// The mask of the clock field of `ddr_clock`.
pub const DDR_CLOCK_MASK: u32 = 0x3;

/// The revision of the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AsicRevision {
    /// Revision A.
    RevA,
    /// Revision B.
    RevB,
    /// Revision C, the only one the ILA accepts.
    RevC,
}

impl AsicRevision {
    /// Returns the revision a value of `asic_revision` names, or `None` for an unknown one.
    pub const fn from_register(value: u32) -> Option<Self> {
        match value & 0xff {
            0 => Some(Self::RevA),
            1 => Some(Self::RevB),
            2 => Some(Self::RevC),
            _ => None,
        }
    }
}

/// The clock of the DDR2, the values of `ddr_clock`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum DdrClock {
    /// DDR2-400: tCK 5000 ps.
    Ddr2At400 = 0,
    /// DDR2-533: tCK up to 4000 ps.
    Ddr2At533 = 1,
    /// DDR2-667: tCK up to 3000 ps.
    Ddr2At667 = 2,
    /// DDR2-800: tCK up to 2500 ps.
    Ddr2At800 = 3,
}

#[cfg(test)]
mod tests {
    use super::{AsicRevision, RegisterBlock};

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            RegisterBlock, size 0xbc,
            reset: 0x00, straps: 0x08, asic_revision: 0x24, setup_028: 0x28, ddr_clock: 0xb8,
        }
    }

    #[test]
    fn the_revision_is_the_low_byte() {
        assert_eq!(AsicRevision::from_register(0xffff_ff00), Some(AsicRevision::RevA));
        assert_eq!(AsicRevision::from_register(1), Some(AsicRevision::RevB));
        assert_eq!(AsicRevision::from_register(2), Some(AsicRevision::RevC));
        assert_eq!(AsicRevision::from_register(3), None);
    }
}
