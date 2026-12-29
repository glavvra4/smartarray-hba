//! Flash-resident WCS sequencer microcode package for autonomous pre-OS PHY bring-up.
//!
//! When a user builds a 4 MiB HBA image locally from their own card's stock dump with `--with-wcs`, the builder copies
//! the card's two 2048-byte WCS tables (`rev1` for ASIC Rev B, `rev2` for ASIC Rev C) into the unused flash region
//! [`FLASH_WCS_OFFSET`] inside the bank (`0x300000..0x33ffff`, strictly within [`crate::flash::BANK_DATA`] and outside
//! all stock ILA CRC-32 slots and the Option ROM window).
//!
//! On power-on, `pm8011-hba` validates the header and IEEE CRC-32 of the table matching the running ASIC revision and
//! starts all SAS/SATA PHYs immediately — before BIOS/UEFI Option ROM execution or OS boot.

use crate::crc32::crc32;
use crate::sas::WCS_SIZE;
use crate::wire::wire_struct;

/// Bank-relative offset of the WCS package inside a 4 MiB flash bank.
pub const FLASH_WCS_OFFSET: u32 = 0x30_0000;
/// ASCII magic identifying a PM8011 flash WCS package (`"PM8011WC"`).
pub const FLASH_WCS_MAGIC: [u8; 8] = *b"PM8011WC";
/// Current package format version.
pub const FLASH_WCS_VERSION: u16 = 1;
/// Size of [`FlashWcsHeader`] in bytes.
pub const FLASH_WCS_HEADER_SIZE: usize = 32;
/// Total size of the fixed-layout flash WCS package (`header + rev1 + rev2`).
pub const FLASH_WCS_PACKAGE_SIZE: usize = FLASH_WCS_HEADER_SIZE + 2 * WCS_SIZE;

/// Flag indicating that the `rev1` (ASIC Rev B) table is populated and has a valid CRC-32.
pub const FLASH_WCS_FLAG_REV1: u16 = 1 << 0;
/// Flag indicating that the `rev2` (ASIC Rev C) table is populated and has a valid CRC-32.
pub const FLASH_WCS_FLAG_REV2: u16 = 1 << 1;
/// Mask of all defined [`FlashWcsHeader::flags`] bits.
pub const FLASH_WCS_KNOWN_FLAGS: u16 = FLASH_WCS_FLAG_REV1 | FLASH_WCS_FLAG_REV2;

/// Offset of the `rev1` (ASIC Rev B) WCS table within the package.
pub const FLASH_WCS_REV1_OFFSET: usize = FLASH_WCS_HEADER_SIZE;
/// Offset of the `rev2` (ASIC Rev C) WCS table within the package.
pub const FLASH_WCS_REV2_OFFSET: usize = FLASH_WCS_HEADER_SIZE + WCS_SIZE;

wire_struct! {
    /// Header of the flash-resident WCS microcode package at `bank_base + FLASH_WCS_OFFSET`.
    #[repr(C)]
    pub struct FlashWcsHeader [32] {
        /// Must equal [`FLASH_WCS_MAGIC`].
        0x00 => magic: [u8; 8],
        /// Format version, must equal [`FLASH_WCS_VERSION`].
        0x08 => version: u16,
        /// Bitmask of present tables ([`FLASH_WCS_FLAG_REV1`], [`FLASH_WCS_FLAG_REV2`]).
        0x0a => flags: u16,
        /// Header length in bytes, must equal [`FLASH_WCS_HEADER_SIZE`].
        0x0c => header_len: u32,
        /// IEEE CRC-32 of the 2048-byte `rev1` table (0 when absent).
        0x10 => rev1_crc32: u32,
        /// IEEE CRC-32 of the 2048-byte `rev2` table (0 when absent).
        0x14 => rev2_crc32: u32,
        /// Reserved for future use; must be 0.
        0x18 => reserved: [u8; 8],
    }
}

/// Why a flash WCS package cannot supply a microcode table for the requested ASIC revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashWcsError {
    /// No valid `PM8011WC` header is present at [`FLASH_WCS_OFFSET`] (e.g. erased `0xFF`).
    NotPresent,
    /// Header version, length, flags, or reserved words are invalid.
    BadHeader,
    /// The package does not contain a table for the requested revision (only `1` and `2` exist).
    MissingRevision,
    /// The stored IEEE CRC-32 does not match the table bytes.
    BadChecksum,
}

impl FlashWcsHeader {
    /// Validates static header fields (magic, version, header length, flags, reserved words).
    pub const fn validate(&self) -> Result<(), FlashWcsError> {
        // Explicit byte loop keeps this const-evaluable on every Rust version.
        let mut i = 0;
        while i < 8 {
            if self.magic[i] != FLASH_WCS_MAGIC[i] {
                return Err(FlashWcsError::NotPresent);
            }
            i += 1;
        }
        if self.version != FLASH_WCS_VERSION
            || self.header_len != FLASH_WCS_HEADER_SIZE as u32
            || (self.flags & !FLASH_WCS_KNOWN_FLAGS) != 0
        {
            return Err(FlashWcsError::BadHeader);
        }
        let mut r = 0;
        while r < 8 {
            if self.reserved[r] != 0 {
                return Err(FlashWcsError::BadHeader);
            }
            r += 1;
        }
        Ok(())
    }
}

/// Validates a flash WCS package and returns the 2048-byte table for `asic_rev` (`1` = Rev B, `2` = Rev C).
///
/// # Errors
///
/// Returns the first validation failure encountered.
pub fn extract_flash_wcs(pkg: &[u8; FLASH_WCS_PACKAGE_SIZE], asic_rev: u8) -> Result<&[u8; WCS_SIZE], FlashWcsError> {
    let header_bytes: &[u8; FLASH_WCS_HEADER_SIZE] = pkg[..FLASH_WCS_HEADER_SIZE].try_into().unwrap_or(&[0; 32]);
    let header = FlashWcsHeader::from_bytes(header_bytes);
    header.validate()?;

    let (flag, offset, expected_crc) = match asic_rev {
        1 => (FLASH_WCS_FLAG_REV1, FLASH_WCS_REV1_OFFSET, header.rev1_crc32),
        2 => (FLASH_WCS_FLAG_REV2, FLASH_WCS_REV2_OFFSET, header.rev2_crc32),
        _ => return Err(FlashWcsError::MissingRevision),
    };
    if header.flags & flag == 0 {
        return Err(FlashWcsError::MissingRevision);
    }
    let table: &[u8; WCS_SIZE] = pkg[offset..offset + WCS_SIZE].try_into().map_err(|_| FlashWcsError::BadHeader)?;
    if crc32(table) != expected_crc {
        return Err(FlashWcsError::BadChecksum);
    }
    Ok(table)
}

/// Encodes a flash WCS package containing optional `rev1` and `rev2` tables into `out`.
pub fn encode_flash_wcs(
    rev1: Option<&[u8; WCS_SIZE]>,
    rev2: Option<&[u8; WCS_SIZE]>,
    out: &mut [u8; FLASH_WCS_PACKAGE_SIZE],
) -> FlashWcsHeader {
    out.fill(0xff);
    let mut flags = 0u16;
    let mut rev1_crc32 = 0u32;
    let mut rev2_crc32 = 0u32;
    if let Some(table) = rev1 {
        flags |= FLASH_WCS_FLAG_REV1;
        rev1_crc32 = crc32(table);
        out[FLASH_WCS_REV1_OFFSET..FLASH_WCS_REV1_OFFSET + WCS_SIZE].copy_from_slice(table);
    }
    if let Some(table) = rev2 {
        flags |= FLASH_WCS_FLAG_REV2;
        rev2_crc32 = crc32(table);
        out[FLASH_WCS_REV2_OFFSET..FLASH_WCS_REV2_OFFSET + WCS_SIZE].copy_from_slice(table);
    }
    let header = FlashWcsHeader {
        magic: FLASH_WCS_MAGIC,
        version: FLASH_WCS_VERSION,
        flags,
        header_len: FLASH_WCS_HEADER_SIZE as u32,
        rev1_crc32,
        rev2_crc32,
        reserved: [0; 8],
    };
    out[..FLASH_WCS_HEADER_SIZE].copy_from_slice(&header.to_bytes());
    header
}

#[cfg(test)]
mod tests {
    use super::{
        FLASH_WCS_FLAG_REV1, FLASH_WCS_FLAG_REV2, FLASH_WCS_HEADER_SIZE, FLASH_WCS_MAGIC, FLASH_WCS_PACKAGE_SIZE,
        FLASH_WCS_REV2_OFFSET, FLASH_WCS_VERSION, FlashWcsError, FlashWcsHeader, encode_flash_wcs, extract_flash_wcs,
    };
    use crate::crc32::crc32;
    use crate::sas::WCS_SIZE;

    fn sample_table(seed: u8) -> [u8; WCS_SIZE] {
        core::array::from_fn(|i| (i as u8).wrapping_add(seed))
    }

    #[test]
    fn encoded_package_round_trips_for_both_revisions() {
        let rev1 = sample_table(0x11);
        let rev2 = sample_table(0x73);
        let mut pkg = [0u8; FLASH_WCS_PACKAGE_SIZE];
        let hdr = encode_flash_wcs(Some(&rev1), Some(&rev2), &mut pkg);
        assert_eq!(hdr.magic, FLASH_WCS_MAGIC);
        assert_eq!(hdr.version, FLASH_WCS_VERSION);
        assert_eq!(hdr.flags, FLASH_WCS_FLAG_REV1 | FLASH_WCS_FLAG_REV2);
        assert_eq!(hdr.header_len, FLASH_WCS_HEADER_SIZE as u32);
        assert_eq!(hdr.rev1_crc32, crc32(&rev1));
        assert_eq!(hdr.rev2_crc32, crc32(&rev2));

        assert_eq!(extract_flash_wcs(&pkg, 1), Ok(&rev1));
        assert_eq!(extract_flash_wcs(&pkg, 2), Ok(&rev2));
        assert_eq!(extract_flash_wcs(&pkg, 0), Err(FlashWcsError::MissingRevision));
        assert_eq!(extract_flash_wcs(&pkg, 3), Err(FlashWcsError::MissingRevision));
    }

    #[test]
    fn erased_or_corrupted_packages_are_refused() {
        let erased = [0xffu8; FLASH_WCS_PACKAGE_SIZE];
        assert_eq!(extract_flash_wcs(&erased, 2), Err(FlashWcsError::NotPresent));

        let rev2 = sample_table(0x55);
        let mut pkg = [0u8; FLASH_WCS_PACKAGE_SIZE];
        encode_flash_wcs(None, Some(&rev2), &mut pkg);
        assert_eq!(extract_flash_wcs(&pkg, 1), Err(FlashWcsError::MissingRevision));
        assert_eq!(extract_flash_wcs(&pkg, 2), Ok(&rev2));

        // Corrupt one byte in rev2 payload.
        let mut bad_crc = pkg;
        bad_crc[FLASH_WCS_REV2_OFFSET + 42] ^= 0x01;
        assert_eq!(extract_flash_wcs(&bad_crc, 2), Err(FlashWcsError::BadChecksum));

        // Corrupt header version.
        let mut bad_hdr = FlashWcsHeader::from_bytes(&pkg[..FLASH_WCS_HEADER_SIZE].try_into().unwrap());
        bad_hdr.version = 2;
        pkg[..FLASH_WCS_HEADER_SIZE].copy_from_slice(&bad_hdr.to_bytes());
        assert_eq!(extract_flash_wcs(&pkg, 2), Err(FlashWcsError::BadHeader));
    }
}
