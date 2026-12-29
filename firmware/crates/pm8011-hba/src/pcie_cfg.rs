//! The PCIe part of the `boot_cfg` in the flash: the IDs, the BARs and the address windows of the board.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 3.4. The numbers in the flash are big-endian.

use pm8011_boot::overrides::INITSTRING_MAGIC;

/// How much of the `boot_cfg` [`PcieConfig::parse`] needs.
pub const PCIE_CONFIG_SIZE: usize = 0x113c;

/// The device ID and the vendor ID, as in the register.
const ID: usize = 0x1060;
/// The subsystem device ID and the subsystem vendor ID, as in the register.
const SUBSYSTEM: usize = 0x1064;
/// The AXI addresses of the four outbound windows, 8 bytes each; the PCI addresses and the masks follow.
const OUTBOUND_AXI: usize = 0x1068;
const OUTBOUND_PCI: usize = 0x1088;
const OUTBOUND_MASK: usize = 0x10a8;
/// The attributes of the outbound windows, 4 bytes each.
const OUTBOUND_ATTRIBUTES: usize = 0x10c8;
const CLASS_REVISION: usize = 0x10da;
/// The windows with an address of 5 bytes and a mask of 4: the expansion ROM and the four inbound ones.
const EXPANSION_ROM: usize = 0x10e3;
const INBOUND: usize = 0x10ef;
const INBOUND_STRIDE: usize = 0xc;
/// The size masks of BAR0 to BAR5 and of the expansion ROM.
const BAR_MASKS: usize = 0x1120;
const EXPANSION_ROM_MASK: usize = 0x1138;

/// A window from the chip to the memory of the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutboundWindow {
    /// The address on the AXI bus.
    pub axi: u64,
    /// The address on the PCI bus.
    pub pci: u64,
    /// The mask of the size; bit 0 enables the window.
    pub mask: u64,
    /// The attributes.
    pub attributes: u32,
}

/// A window from the host to the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InboundWindow {
    /// The address on the AXI bus.
    pub axi: u64,
    /// The mask of the size with the flags.
    pub mask: u32,
}

/// The values for the registers of the PCIe core and its wrapper.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PcieConfig {
    /// The device ID above the vendor ID.
    pub id: u32,
    /// The subsystem device ID above the subsystem vendor ID.
    pub subsystem: u32,
    /// The class above the revision.
    pub class_revision: u32,
    /// The outbound windows.
    pub outbound: [OutboundWindow; 4],
    /// The inbound windows.
    pub inbound: [InboundWindow; 4],
    /// The window of the expansion ROM.
    pub expansion_rom: InboundWindow,
    /// The masks that size BAR0 to BAR5.
    pub bar_masks: [u32; 6],
    /// The mask that sizes the expansion ROM.
    pub expansion_rom_mask: u32,
}

impl PcieConfig {
    /// Decodes the first bytes of a `boot_cfg`, `None` without its signature.
    pub fn parse(boot_cfg: &[u8; PCIE_CONFIG_SIZE]) -> Option<Self> {
        if !boot_cfg.starts_with(&INITSTRING_MAGIC) {
            return None;
        }
        let word = |offset| number(boot_cfg, offset, 4) as u32;
        let long = |offset| number(boot_cfg, offset, 8);
        let window = |offset| InboundWindow { axi: number(boot_cfg, offset, 5), mask: word(offset + 5) };
        Some(Self {
            id: word(ID),
            subsystem: word(SUBSYSTEM),
            class_revision: word(CLASS_REVISION),
            outbound: [0, 1, 2, 3].map(|index| OutboundWindow {
                axi: long(OUTBOUND_AXI + 8 * index),
                pci: long(OUTBOUND_PCI + 8 * index),
                mask: long(OUTBOUND_MASK + 8 * index),
                attributes: word(OUTBOUND_ATTRIBUTES + 4 * index),
            }),
            inbound: [0, 1, 2, 3].map(|index| window(INBOUND + INBOUND_STRIDE * index)),
            expansion_rom: window(EXPANSION_ROM),
            bar_masks: [0, 1, 2, 3, 4, 5].map(|index| word(BAR_MASKS + 4 * index)),
            expansion_rom_mask: word(EXPANSION_ROM_MASK),
        })
    }
}

/// Reads a big-endian number of up to 8 bytes.
fn number(bytes: &[u8], offset: usize, size: usize) -> u64 {
    bytes[offset..][..size].iter().fold(0, |number, byte| (number << 8) | u64::from(*byte))
}

/// Returns the Expansion ROM AXI window address shifted for `bank` (Bank 1 → `+0`, Bank 2 → `+BANK_SIZE`).
///
/// Matches stock `aap1.mem` (`0x9c618d38`), which shifts the Expansion ROM window by `0x400000` when booting from the
/// second flash bank so the host BIOS/UEFI always sees the Option ROM belonging to the running bank.
pub const fn expansion_rom_axi_for_bank(current_axi: u64, bank_base: u32) -> u64 {
    let bank_bit = pm8011_proto::flash::BANK_SIZE as u64;
    (current_axi & !bank_bit) | (bank_base as u64 & bank_bit)
}

#[cfg(test)]
mod tests {
    use super::{InboundWindow, OutboundWindow, PCIE_CONFIG_SIZE, PcieConfig, expansion_rom_axi_for_bank};
    use pm8011_proto::flash::FlashBank;

    /// Returns a `boot_cfg` of zeros with the signature and some bytes at their offsets.
    fn boot_cfg(parts: &[(usize, &[u8])]) -> [u8; PCIE_CONFIG_SIZE] {
        let mut bytes = [0; PCIE_CONFIG_SIZE];
        bytes[..5].copy_from_slice(&[0x00, 0xa5, 0x5a, 0x96, 0x69]);
        for (offset, part) in parts {
            bytes[*offset..][..part.len()].copy_from_slice(part);
        }
        bytes
    }

    // The IDs, BAR0, BAR2 and the expansion ROM are those of the P212; the rest only has to differ.
    #[test]
    fn the_configuration_is_decoded_from_its_offsets() {
        let bytes = boot_cfg(&[
            (0x1060, &[0x32, 0x3a, 0x10, 0x3c, 0x32, 0x41, 0x10, 0x3c]),
            (0x1068, &[0, 0, 1, 0, 0, 0, 0, 0]),
            (0x1080, &[0, 0, 1, 0, 0x30, 0, 0, 0]),
            (0x10a0, &[0, 0, 0, 0, 0x30, 0, 0, 0]),
            (0x10c0, &[0, 0, 0, 7, 0x0f, 0xff, 0xf0, 0x01]),
            (0x10d4, &[0, 0, 0, 2]),
            (0x10da, &[0x01, 0x04, 0x00, 0x01]),
            (0x10e3, &[0x18, 0x40, 0x34, 0x00, 0x00, 0x00, 0x07, 0xff, 0xfd]),
            (0x10ef, &[0x10, 0x00, 0x40, 0x00, 0x00, 0x00, 0x1f, 0xff, 0x03]),
            (0x1113, &[0x00, 0x0a, 0x60, 0x40, 0x00, 0x00, 0x00, 0x0f, 0x01]),
            (0x1120, &[0x00, 0x1f, 0xff, 0xff]),
            (0x1134, &[0x00, 0x00, 0x0f, 0xff]),
            (0x1138, &[0x00, 0x07, 0xff, 0xff]),
        ]);
        let unused = OutboundWindow { axi: 0, pci: 0, mask: 0, attributes: 0 };
        let closed = InboundWindow { axi: 0, mask: 0 };
        let expected = PcieConfig {
            id: 0x323a_103c,
            subsystem: 0x3241_103c,
            class_revision: 0x0104_0001,
            outbound: [
                OutboundWindow { axi: 0x100_0000_0000, ..unused },
                unused,
                unused,
                OutboundWindow { axi: 0x100_3000_0000, pci: 0x3000_0000, mask: 0x7_0fff_f001, attributes: 2 },
            ],
            inbound: [
                InboundWindow { axi: 0x10_0040_0000, mask: 0x001f_ff03 },
                closed,
                closed,
                InboundWindow { axi: 0x0a60_4000, mask: 0x0000_0f01 },
            ],
            expansion_rom: InboundWindow { axi: 0x18_4034_0000, mask: 0x0007_fffd },
            bar_masks: [0x001f_ffff, 0, 0, 0, 0, 0x0fff],
            expansion_rom_mask: 0x0007_ffff,
        };
        assert_eq!(PcieConfig::parse(&bytes), Some(expected));
    }

    #[test]
    fn a_boot_cfg_without_the_signature_has_no_configuration() {
        let mut bytes = boot_cfg(&[]);
        bytes[1] = 0;
        assert_eq!(PcieConfig::parse(&bytes), None);
    }

    #[test]
    fn expansion_rom_axi_shifts_between_flash_banks() {
        let bank1_axi = 0x18_4034_0000;
        let bank2_axi = 0x18_4074_0000;
        assert_eq!(expansion_rom_axi_for_bank(bank1_axi, FlashBank::First.base()), bank1_axi);
        assert_eq!(expansion_rom_axi_for_bank(bank1_axi, FlashBank::Second.base()), bank2_axi);
        assert_eq!(expansion_rom_axi_for_bank(bank2_axi, FlashBank::First.base()), bank1_axi);
        assert_eq!(expansion_rom_axi_for_bank(bank2_axi, FlashBank::Second.base()), bank2_axi);
    }
}
