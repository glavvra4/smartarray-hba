//! What the ILA tells the firmware it starts; the block itself is [`pm8011_pac::handoff`].
//!
//! All of it lies in the shared SRAM, whose contents a reset of the GSM loses: it is read before.

use core::fmt;

use pm8011_pac::addr;
use pm8011_pac::handoff::{ILA_MAGIC, SEEPROM_ERRORS};

/// The offsets of the `boot_cfg`, which the ILA calls `initstring`, in the flash: of the first and the second image.
pub const BOOT_CFG_OFFSETS: [u32; 2] = [0x28_0000, 0x68_0000];

/// The offset in the shared SRAM of the copy of the SEEPROM that the ILA makes (`0xbc4ff800` for core 2); the SAS
/// address of the board comes first (`aap2.mem` 6.64, `0x803213d0`).
#[cfg(target_arch = "mips")]
const SEEPROM_COPY: u32 = 0xf_f800;
/// The offset of the `initstring` register table inside the 0x300-byte SEEPROM copy: bytes `0..8` hold the SAS WWN,
/// and `aap2.mem` 6.64 (`0x8032114c`, `ori $5, $zero, 0x8`) starts the walker at `+8` where byte `+3` (`0xbc4ff80b`)
/// holds the `0xa5` mark checked by the ILA (`0xbfc0c7a4`).
pub const SEEPROM_TABLE_OFFSET: usize = 8;
/// The size of the `initstring` register table in the 0x300-byte SEEPROM copy (`0x300 - 8`).
pub const SEEPROM_INITSTRING_SIZE: usize = 0x300 - SEEPROM_TABLE_OFFSET;

/// Decodes the SAS address of a board, which has its high byte first, `None` when it is no address of the type 5, IEEE
/// Registered. The stock firmware has the same rule (`aap2.mem` 6.64, `0x8032101c`).
pub const fn parse_sas_wwn(raw: [u8; 8]) -> Option<u64> {
    if raw[0] & 0xf0 == 0x50 { Some(u64::from_be_bytes(raw)) } else { None }
}

/// Returns whether the status that the ILA leaves says that it has read the SEEPROM. The other bits say nothing of it.
pub const fn seeprom_status_valid(status: u32) -> bool {
    status & SEEPROM_ERRORS == 0
}

/// The block has another magic, the value: the ILA did not run, or not to the end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BadMagic(pub u32);

impl fmt::Display for BadMagic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "no handoff, magic {:#010x} instead of {ILA_MAGIC:#010x}", self.0)
    }
}

impl core::error::Error for BadMagic {}

/// The contents of a filled block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Handoff {
    /// The subsystem vendor ID the host sees.
    pub subsys_vendor: u16,
    /// The subsystem device ID the host sees.
    pub subsys_device: u16,
    /// The address of the `initstring`.
    pub initstring: u32,
    /// The bank of the flash the firmware comes from, 1 or 2.
    pub bank: u32,
}

impl Handoff {
    /// Decodes the words of the block.
    ///
    /// # Errors
    ///
    /// [`BadMagic`] when the ILA has not filled the block.
    pub const fn parse(magic: u32, subsystem: u32, initstring: u32, bank: u32) -> Result<Self, BadMagic> {
        if magic != ILA_MAGIC {
            return Err(BadMagic(magic));
        }
        let (subsys_device, subsys_vendor) = ((subsystem >> 16) as u16, subsystem as u16);
        Ok(Self { subsys_vendor, subsys_device, initstring, bank })
    }

    /// Reads the block in the shared SRAM.
    ///
    /// # Errors
    ///
    /// Those of [`Handoff::parse`].
    #[cfg(target_arch = "mips")]
    pub fn read() -> Result<Self, BadMagic> {
        let block = pm8011_pac::periph::ila_handoff();
        Self::parse(block.magic.read(), block.subsystem.read(), block.initstring.read(), block.image.read())
    }

    /// Returns the offset in the flash of the `boot_cfg` that the ILA has used, `None` for any other place than the two
    /// of [`BOOT_CFG_OFFSETS`].
    pub fn boot_cfg_offset(&self) -> Option<u32> {
        let offset = addr::phys(self.initstring)?.checked_sub(addr::phys(addr::FLASH)?)?;
        BOOT_CFG_OFFSETS.contains(&offset).then_some(offset)
    }

    /// Reads the SAS address of the board, `None` when there is no valid one.
    ///
    /// It needs a handoff: without the ILA nothing has filled this part of the shared SRAM.
    #[cfg(target_arch = "mips")]
    pub fn read_sas_wwn(&self) -> Option<u64> {
        let [low, high] = pm8011_pac::periph::gsm_words::<SEEPROM_COPY, 2>().each_ref().map(|word| word.read());
        let ([a, b, c, d], [e, f, g, h]) = (low.to_le_bytes(), high.to_le_bytes());
        parse_sas_wwn([a, b, c, d, e, f, g, h])
    }

    /// Copies the `initstring` register table from what the ILA has read from the SEEPROM (starting at `+8`, past the
    /// 8-byte SAS WWN, matching `aap2.mem` 6.64 `0x8032114c`); `false` leaves `dst` alone when there is no valid copy.
    ///
    /// It needs a handoff, as [`Handoff::read_sas_wwn`] does.
    #[cfg(target_arch = "mips")]
    pub fn read_seeprom_initstring(&self, dst: &mut [u8; SEEPROM_INITSTRING_SIZE]) -> bool {
        if !seeprom_status_valid(pm8011_pac::periph::ila_handoff().seeprom_status.read()) {
            return false;
        }
        let words = pm8011_pac::periph::gsm_words::<
            { SEEPROM_COPY + SEEPROM_TABLE_OFFSET as u32 },
            { SEEPROM_INITSTRING_SIZE / 4 },
        >();
        for (place, word) in dst.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *place = word.read().to_le_bytes();
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::{BadMagic, Handoff, parse_sas_wwn, seeprom_status_valid};

    #[test]
    fn only_the_two_low_bits_of_the_status_make_the_seeprom_invalid() {
        for (status, expected) in [(0, true), (1, false), (2, false), (3, false), (4, true), (0xffff_fffc, true)] {
            assert_eq!(seeprom_status_valid(status), expected, "{status:#x}");
        }
    }

    #[test]
    fn only_a_registered_ieee_address_is_a_sas_address() {
        // The first one is that of a P212.
        for (raw, expected) in [
            ([0x50, 0x01, 0x43, 0x80, 0x20, 0xad, 0x1c, 0xa0], Some(0x5001_4380_20ad_1ca0)),
            ([0x5f, 0, 0, 0, 0, 0, 0, 1], Some(0x5f00_0000_0000_0001)),
            ([0x80, 0x43, 0x01, 0x50, 0xa0, 0x1c, 0xad, 0x20], None),
            ([0x60, 0x01, 0x43, 0x80, 0x20, 0xad, 0x1c, 0xa0], None),
            ([0; 8], None),
            ([0xff; 8], None),
        ] {
            assert_eq!(parse_sas_wwn(raw), expected, "{raw:x?}");
        }
    }

    #[test]
    fn the_boot_cfg_is_in_one_of_the_two_images() {
        for (initstring, expected) in [
            (0x9828_0000, Some(0x28_0000)),
            (0xb828_0000, Some(0x28_0000)),
            (0x9868_0000, Some(0x68_0000)),
            (0xb868_0000, Some(0x68_0000)),
            // Another place of the flash, the SRAM, the DDR2 and an address that the TLB translates.
            (0x9828_0004, None),
            (0xbc4f_f800, None),
            (0x8028_0000, None),
            (0x1828_0000, None),
            (0xe028_0000, None),
        ] {
            let handoff = Handoff { subsys_vendor: 0x103c, subsys_device: 0x3241, initstring, bank: 1 };
            assert_eq!(handoff.boot_cfg_offset(), expected, "{initstring:#x}");
        }
    }

    #[test]
    fn the_subsystem_word_has_the_device_above_the_vendor() {
        let expected = Handoff { subsys_vendor: 0x103c, subsys_device: 0x3245, initstring: 0x9828_0000, bank: 1 };
        assert_eq!(Handoff::parse(0x5a01_00ab, 0x3245_103c, 0x9828_0000, 1), Ok(expected));
    }

    #[test]
    fn a_block_without_the_magic_is_refused() {
        assert_eq!(Handoff::parse(0, 0x3245_103c, 0x9828_0000, 1), Err(BadMagic(0)));
    }
}
