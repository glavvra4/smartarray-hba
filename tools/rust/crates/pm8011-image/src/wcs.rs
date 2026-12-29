//! The WCS, the microcode of the SAS/SATA PHY sequencer (HSST), in the unpacked `aap2.mem` of the owner of the card.
//!
//! The words belong to the vendor: they are taken out of the owner's image, and none of them is in this repository
//! (`re/registers/pm8011-sas-phy.md`, 5.7 and 9).

use std::collections::BTreeSet;

use crate::checksum::crc32_ieee;
use crate::elf::check_ident;
use crate::error::{ElfDefect, WcsDefect};
use crate::{Error, read, sha256};

/// The number of words the microcode of a PHY has.
pub const WCS_WORDS: usize = 512;
/// The size of a table in bytes.
pub const WCS_BYTES: usize = WCS_WORDS * 4;
/// Bank-relative offset of the flash-resident WCS package inside a 4 MiB flash image (`0x300000`).
pub const FLASH_WCS_OFFSET: usize = 0x30_0000;
/// ASCII magic identifying a PM8011 flash WCS package (`"PM8011WC"`).
pub const FLASH_WCS_MAGIC: [u8; 8] = *b"PM8011WC";
/// Current flash WCS package format version.
pub const FLASH_WCS_VERSION: u16 = 1;
/// Size of the flash WCS package header in bytes.
pub const FLASH_WCS_HEADER_SIZE: usize = 32;
/// Total size of the fixed-layout flash WCS package (`header + rev1 + rev2`).
pub const FLASH_WCS_PACKAGE_SIZE: usize = FLASH_WCS_HEADER_SIZE + 2 * WCS_BYTES;
/// Flag indicating that the `rev1` (ASIC Rev B) table is present in the flash WCS package.
pub const FLASH_WCS_FLAG_REV1: u16 = 1 << 0;
/// Flag indicating that the `rev2` (ASIC Rev C) table is present in the flash WCS package.
pub const FLASH_WCS_FLAG_REV2: u16 = 1 << 1;
/// Mask of all defined header flags.
const FLASH_WCS_KNOWN_FLAGS: u16 = FLASH_WCS_FLAG_REV1 | FLASH_WCS_FLAG_REV2;
/// Offset of the `rev1` table inside the flash WCS package.
const FLASH_WCS_REV1_OFFSET: usize = FLASH_WCS_HEADER_SIZE;
/// Offset of the `rev2` table inside the flash WCS package.
const FLASH_WCS_REV2_OFFSET: usize = FLASH_WCS_HEADER_SIZE + WCS_BYTES;
/// A table with fewer different words is a pattern, not a program. The value is a cautious guess, far below what 512
/// instructions need.
const MIN_DISTINCT_WORDS: usize = 8;

/// SHA-256 digests of the known stock firmware 6.64 WCS tables (`re/registers/pm8011-sas-phy.md`, 5.7).
pub const KNOWN_WCS: [(&str, AsicRevision, [u8; 32]); 2] = [
    (
        "6.64 rev B",
        AsicRevision::RevB,
        [
            0x02, 0x59, 0xca, 0x0e, 0xfc, 0x87, 0xd7, 0x8e, 0x94, 0x6d, 0xe3, 0x01, 0xcc, 0xb4, 0x84, 0x2a, 0xcc, 0xef,
            0x9f, 0xcf, 0x81, 0xf4, 0x3a, 0xbf, 0x5f, 0x81, 0xc3, 0x62, 0x30, 0xca, 0x25, 0x34,
        ],
    ),
    (
        "6.64 rev C",
        AsicRevision::RevC,
        [
            0x0d, 0xd1, 0xba, 0x4a, 0x5a, 0x73, 0x28, 0x7d, 0x9a, 0x60, 0xfd, 0xa3, 0x11, 0x20, 0xd5, 0x9f, 0x5b, 0xf8,
            0x7b, 0x8d, 0xe1, 0xc1, 0x7f, 0xcc, 0x23, 0x48, 0x57, 0x93, 0x94, 0x2a, 0x9f, 0x4a,
        ],
    ),
];

/// Returns the version label when `digest` matches a known stock WCS table for `revision`.
pub fn known_wcs_name(revision: AsicRevision, digest: &[u8; 32]) -> Option<&'static str> {
    KNOWN_WCS.iter().find(|(_, rev, known)| *rev == revision && known == digest).map(|(name, _, _)| *name)
}

/// Checks that both extracted WCS tables match [`KNOWN_WCS`].
pub(crate) fn verify_known_wcs_set(wcs: &WcsSet) -> Result<(), Error> {
    for table in [&wcs.rev_b, &wcs.rev_c] {
        let digest = table.sha256();
        if known_wcs_name(table.revision, &digest).is_none() {
            return Err(Error::UnknownWcs { revision: table.revision, sha256: digest });
        }
    }
    Ok(())
}

/// Checks that every present table in a validated `PM8011WC` flash package matches [`KNOWN_WCS`].
pub(crate) fn verify_known_flash_wcs(pkg: &[u8; FLASH_WCS_PACKAGE_SIZE], info: FlashWcsInfo) -> Result<(), Error> {
    if !info.has_rev1 && !info.has_rev2 {
        return Err(Error::BadFlashWcs { reason: "PM8011WC package contains no WCS tables".to_owned() });
    }
    if info.has_rev1 {
        let digest = sha256(&pkg[FLASH_WCS_REV1_OFFSET..FLASH_WCS_REV1_OFFSET + WCS_BYTES]);
        if known_wcs_name(AsicRevision::RevB, &digest).is_none() {
            return Err(Error::UnknownWcs { revision: AsicRevision::RevB, sha256: digest });
        }
    }
    if info.has_rev2 {
        let digest = sha256(&pkg[FLASH_WCS_REV2_OFFSET..FLASH_WCS_REV2_OFFSET + WCS_BYTES]);
        if known_wcs_name(AsicRevision::RevC, &digest).is_none() {
            return Err(Error::UnknownWcs { revision: AsicRevision::RevC, sha256: digest });
        }
    }
    Ok(())
}

/// A revision of the PM8011 that has a table of its own; the firmware reads it from `0xbf800024`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AsicRevision {
    /// Revision B, 1 in the register.
    RevB = 1,
    /// Revision C, 2 in the register; the P212 has it.
    RevC = 2,
}

impl AsicRevision {
    /// Returns the address of the pointer to the table in the `aap2.mem` of the firmware 6.64.
    fn pointer(self) -> u32 {
        match self {
            Self::RevB => 0x9c87_0f64,
            Self::RevC => 0x9c87_0f68,
        }
    }
}

/// The microcode for one revision of the chip.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WcsTable {
    /// The revision the table is for.
    pub revision: AsicRevision,
    /// The address of the table in the memory of AAP2.
    pub vma: u32,
    /// The offset of the table in the ELF file.
    pub elf_offset: usize,
    /// The words in the order the firmware loads them.
    pub words: [u32; WCS_WORDS],
}

impl WcsTable {
    fn read(elf: &Elf32<'_>, revision: AsicRevision) -> Result<Self, Error> {
        let pointer = revision.pointer();
        let (_, pointer_bytes) = elf.read::<4>(pointer).ok_or(Error::BadWcsTable { revision, vma: pointer })?;
        let vma = u32::from_le_bytes(*pointer_bytes);
        // The firmware reads the table by words, so an unaligned address is not one of a table.
        let table = if vma.is_multiple_of(4) { elf.read::<WCS_BYTES>(vma) } else { None };
        let (elf_offset, bytes) = table.ok_or(Error::BadWcsTable { revision, vma })?;
        let mut words = [0; WCS_WORDS];
        for (word, bytes) in words.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*bytes);
        }
        check_words(&words).map_err(|defect| Error::BadWcsContents { revision, vma, defect })?;
        Ok(Self { revision, vma, elf_offset, words })
    }

    /// Returns the table as it is in the ELF file: little-endian words.
    pub fn to_le_bytes(&self) -> [u8; WCS_BYTES] {
        let mut bytes = [0; WCS_BYTES];
        for (out, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(self.words) {
            *out = word.to_le_bytes();
        }
        bytes
    }

    /// Returns the SHA-256 digest of [`WcsTable::to_le_bytes`].
    pub fn sha256(&self) -> [u8; 32] {
        sha256(&self.to_le_bytes())
    }
}

/// Checks that the words may be microcode.
///
/// The instructions of the sequencer are not known, so only what no program can be is refused.
fn check_words(words: &[u32; WCS_WORDS]) -> Result<(), WcsDefect> {
    let distinct = words.iter().collect::<BTreeSet<_>>().len();
    if distinct == 1 {
        return Err(WcsDefect::Filler { word: words[0] });
    }
    if distinct < MIN_DISTINCT_WORDS {
        return Err(WcsDefect::FewWords { distinct });
    }
    if words.iter().fold(0_u32, |sum, word| sum.wrapping_add(*word)) == 0 {
        return Err(WcsDefect::ZeroSum);
    }
    Ok(())
}

/// The microcode for both revisions of the chip.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WcsSet {
    /// The table for revision B.
    pub rev_b: WcsTable,
    /// The table for revision C.
    pub rev_c: WcsTable,
}

/// Summary of a validated flash-resident WCS microcode package at [`FLASH_WCS_OFFSET`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlashWcsInfo {
    /// Whether the `rev1` (ASIC Rev B) table is present and valid.
    pub has_rev1: bool,
    /// Whether the `rev2` (ASIC Rev C) table is present and valid.
    pub has_rev2: bool,
    /// IEEE CRC-32 of the 2048-byte `rev1` table (0 when absent).
    pub rev1_crc32: u32,
    /// IEEE CRC-32 of the 2048-byte `rev2` table (0 when absent).
    pub rev2_crc32: u32,
}

/// Encodes both WCS tables into the fixed-layout flash-resident WCS package (`driver/protocol/src/flash_wcs.rs`).
pub fn encode_flash_wcs(wcs: &WcsSet) -> [u8; FLASH_WCS_PACKAGE_SIZE] {
    let mut pkg = [0xff_u8; FLASH_WCS_PACKAGE_SIZE];
    let rev1 = wcs.rev_b.to_le_bytes();
    let rev2 = wcs.rev_c.to_le_bytes();
    let rev1_crc32 = crc32_ieee(&rev1);
    let rev2_crc32 = crc32_ieee(&rev2);
    let flags = FLASH_WCS_FLAG_REV1 | FLASH_WCS_FLAG_REV2;

    pkg[0x00..0x08].copy_from_slice(&FLASH_WCS_MAGIC);
    pkg[0x08..0x0a].copy_from_slice(&FLASH_WCS_VERSION.to_le_bytes());
    pkg[0x0a..0x0c].copy_from_slice(&flags.to_le_bytes());
    pkg[0x0c..0x10].copy_from_slice(&(FLASH_WCS_HEADER_SIZE as u32).to_le_bytes());
    pkg[0x10..0x14].copy_from_slice(&rev1_crc32.to_le_bytes());
    pkg[0x14..0x18].copy_from_slice(&rev2_crc32.to_le_bytes());
    pkg[0x18..0x20].fill(0);
    pkg[FLASH_WCS_REV1_OFFSET..FLASH_WCS_REV1_OFFSET + WCS_BYTES].copy_from_slice(&rev1);
    pkg[FLASH_WCS_REV2_OFFSET..FLASH_WCS_REV2_OFFSET + WCS_BYTES].copy_from_slice(&rev2);
    pkg
}

/// Parses and validates a flash-resident WCS package at [`FLASH_WCS_OFFSET`] inside a 4 MiB flash image.
///
/// Returns `Ok(None)` when [`FLASH_WCS_MAGIC`] is not present (e.g. a stock image with erased bytes at `0x300000`).
///
/// # Errors
///
/// - [`Error::ImageSize`] when `image` does not cover the package region;
/// - [`Error::BadFlashWcs`] when the magic is present, but the header, CRC-32 or microcode words are invalid.
pub fn parse_flash_wcs(image: &[u8]) -> Result<Option<FlashWcsInfo>, Error> {
    let Some(pkg) = image.get(FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE) else {
        return Err(Error::ImageSize { actual: image.len() });
    };
    if !pkg.starts_with(&FLASH_WCS_MAGIC) {
        return Ok(None);
    }
    let bad = |reason: String| Error::BadFlashWcs { reason };
    let version = read::u16_le(pkg, 0x08).ok_or_else(|| bad("truncated header".to_owned()))?;
    if version != FLASH_WCS_VERSION {
        return Err(bad(format!("version {version}, expected {FLASH_WCS_VERSION}")));
    }
    let flags = read::u16_le(pkg, 0x0a).ok_or_else(|| bad("truncated header".to_owned()))?;
    if flags & !FLASH_WCS_KNOWN_FLAGS != 0 {
        return Err(bad(format!("unknown flags {flags:#06x}")));
    }
    let header_len = read::u32_le(pkg, 0x0c).ok_or_else(|| bad("truncated header".to_owned()))?;
    if header_len != FLASH_WCS_HEADER_SIZE as u32 {
        return Err(bad(format!("header length {header_len}, expected {FLASH_WCS_HEADER_SIZE}")));
    }
    let rev1_crc32 = read::u32_le(pkg, 0x10).ok_or_else(|| bad("truncated header".to_owned()))?;
    let rev2_crc32 = read::u32_le(pkg, 0x14).ok_or_else(|| bad("truncated header".to_owned()))?;
    let reserved = read::array::<8>(pkg, 0x18).ok_or_else(|| bad("truncated header".to_owned()))?;
    if reserved != [0; 8] {
        return Err(bad("reserved header bytes are not zero".to_owned()));
    }

    let has_rev1 = flags & FLASH_WCS_FLAG_REV1 != 0;
    let has_rev2 = flags & FLASH_WCS_FLAG_REV2 != 0;
    if has_rev1 {
        verify_flash_wcs_table("rev1", &pkg[FLASH_WCS_REV1_OFFSET..FLASH_WCS_REV1_OFFSET + WCS_BYTES], rev1_crc32)?;
    }
    if has_rev2 {
        verify_flash_wcs_table("rev2", &pkg[FLASH_WCS_REV2_OFFSET..FLASH_WCS_REV2_OFFSET + WCS_BYTES], rev2_crc32)?;
    }
    Ok(Some(FlashWcsInfo { has_rev1, has_rev2, rev1_crc32, rev2_crc32 }))
}

fn verify_flash_wcs_table(label: &str, bytes: &[u8], expected_crc: u32) -> Result<(), Error> {
    let actual_crc = crc32_ieee(bytes);
    if actual_crc != expected_crc {
        return Err(Error::BadFlashWcs {
            reason: format!("{label}: CRC-32 {actual_crc:#010x}, header has {expected_crc:#010x}"),
        });
    }
    let mut words = [0_u32; WCS_WORDS];
    for (word, chunk) in words.iter_mut().zip(bytes.as_chunks::<4>().0) {
        *word = u32::from_le_bytes(*chunk);
    }
    check_words(&words).map_err(|defect| Error::BadFlashWcs { reason: format!("{label}: not microcode: {defect}") })
}

/// Returns the microcode tables of an unpacked `aap2.mem`.
///
/// The pointers to the tables are at the addresses of the firmware 6.64. Nothing marks a table as one, and the check of
/// the words only refuses what no program can be, so for another version compare [`WcsTable::sha256`] with a known
/// digest.
///
/// # Errors
///
/// - [`Error::BadElf`] when the input is not a little-endian ELF32 for MIPS with a whole section table;
/// - [`Error::BadWcsTable`] when a pointer or the table it points to is not in the data of one section;
/// - [`Error::BadWcsContents`] when the words of a table are no microcode.
pub fn extract_wcs_from_aap2_elf(elf: &[u8]) -> Result<WcsSet, Error> {
    let elf = Elf32::parse(elf).map_err(|defect| Error::BadElf { defect })?;
    Ok(WcsSet { rev_b: WcsTable::read(&elf, AsicRevision::RevB)?, rev_c: WcsTable::read(&elf, AsicRevision::RevC)? })
}

/// The size of an ELF32 section header.
const SECTION_HEADER: usize = 40;
/// The type of a section without data in the file.
const SHT_NOBITS: u32 = 8;
/// The flag of a section that is in the memory of the program.
const SHF_ALLOC: u32 = 2;

/// A little-endian ELF32 file for MIPS, read by the addresses of its sections.
struct Elf32<'a> {
    file: &'a [u8],
    sections: &'a [[u8; SECTION_HEADER]],
}

impl<'a> Elf32<'a> {
    fn parse(file: &'a [u8]) -> Result<Self, ElfDefect> {
        check_ident(file)?;
        let sections = Self::sections(file).ok_or(ElfDefect::SectionTable)?;
        Ok(Self { file, sections })
    }

    /// Returns the section headers; `None` when there are none, or they have another size or leave the file.
    fn sections(file: &'a [u8]) -> Option<&'a [[u8; SECTION_HEADER]]> {
        let offset = usize::try_from(read::u32_le(file, 0x20)?).ok()?;
        let entry_size = usize::from(read::u16_le(file, 0x2e)?);
        let count = usize::from(read::u16_le(file, 0x30)?);
        if entry_size != SECTION_HEADER || count == 0 {
            return None;
        }
        Some(file.get(offset..)?.get(..count * SECTION_HEADER)?.as_chunks().0)
    }

    /// Returns the `N` bytes at the address `vma` and their offset in the file, when one section holds them all.
    fn read<const N: usize>(&self, vma: u32) -> Option<(usize, &'a [u8; N])> {
        self.sections.iter().find_map(|header| {
            let field = |offset| read::u32_le(header, offset);
            if field(0x04)? == SHT_NOBITS || field(0x08)? & SHF_ALLOC == 0 {
                return None;
            }
            let start = usize::try_from(vma.checked_sub(field(0x0c)?)?).ok()?;
            let size = usize::try_from(field(0x14)?).ok()?;
            if size.checked_sub(start)? < N {
                return None;
            }
            let offset = usize::try_from(field(0x10)?).ok()?.checked_add(start)?;
            Some((offset, self.file.get(offset..)?.first_chunk()?))
        })
    }
}
