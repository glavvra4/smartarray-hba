//! What the ILA, the stock boot block, leaves in the shared SRAM for the firmware it starts.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 3.3; the halves of the ID words are from the ILA,
//! `0xbfc020f4..0xbfc02124`. It is memory, not a device, but another core may read it, so every access is volatile.

use crate::mmio::{ReadOnly, gap};

/// The words at [`crate::addr::ILA_HANDOFF`] whose meaning is established.
#[repr(C)]
pub struct HandoffBlock {
    /// [`ILA_MAGIC`] when the ILA has filled the block.
    pub magic: ReadOnly<u32>,
    _gap04: [u32; gap(0x04, 0x08)],
    /// The subsystem device ID above the subsystem vendor ID, after the ILA has replaced those of the flash.
    pub subsystem: ReadOnly<u32>,
    /// The device ID above the vendor ID.
    pub id: ReadOnly<u32>,
    _gap10: [u32; gap(0x10, 0x14)],
    /// The address of the `initstring`.
    pub initstring: ReadOnly<u32>,
    _gap18: [u32; gap(0x18, 0x1c)],
    /// The number of the flash image, 1 or 2.
    pub image: ReadOnly<u32>,
    _gap20: [u32; gap(0x20, 0x2c)],
    /// The result of the read of the SEEPROM (ILA, `0xbfc0c6c4`), see [`SEEPROM_ERRORS`].
    pub seeprom_status: ReadOnly<u32>,
}

/// The value of `magic` in a filled block.
pub const ILA_MAGIC: u32 = 0x5a01_00ab;
/// The bits of `seeprom_status` that are 0 when the copy of the SEEPROM is usable (`aap2.mem` `0x803425dc`).
pub const SEEPROM_ERRORS: u32 = 0x3;

#[cfg(test)]
mod tests {
    use super::HandoffBlock;

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            HandoffBlock, size 0x30,
            magic: 0x00, subsystem: 0x08, id: 0x0c, initstring: 0x14, image: 0x1c, seeprom_status: 0x2c,
        }
    }
}
