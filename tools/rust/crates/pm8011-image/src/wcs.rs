//! The WCS, the microcode of the SAS/SATA PHY sequencer (HSST), in the unpacked `aap2.mem` of the owner of the card.
//!
//! The words belong to the vendor: they are taken out of the owner's image, and none of them is in this repository
//! (`re/registers/pm8011-sas-phy.md`, 5.7 and 9).

use std::collections::BTreeSet;

use crate::elf::check_ident;
use crate::error::{ElfDefect, WcsDefect};
use crate::{Error, read, sha256};

/// The number of words the microcode of a PHY has.
pub const WCS_WORDS: usize = 512;
/// The size of a table in bytes.
pub const WCS_BYTES: usize = WCS_WORDS * 4;
/// A table with fewer different words is a pattern, not a program. The value is a cautious guess, far below what 512
/// instructions need.
const MIN_DISTINCT_WORDS: usize = 8;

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
