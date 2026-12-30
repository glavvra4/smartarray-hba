//! What can be wrong with an image, a container or a compressed stream.

use std::fmt;
use std::ops::Range;

use crate::{
    AsicRevision, BOOTBLOCK_SIZE, ContainerName, FLASH_DUMP_SIZE, FLASH_WCS_OFFSET, IMAGE_SIZE, MAX_UNPACKED_SIZE,
    UnpackBuffer,
};

/// What makes a file no little-endian ELF32 for MIPS.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElfDefect {
    /// The file does not start with `7f 45 4c 46`.
    Magic,
    /// The file is not of the 32-bit class.
    Class,
    /// The file is not little-endian.
    ByteOrder,
    /// The file is for another processor.
    Machine,
    /// The section table is absent, has entries of another size or leaves the file.
    SectionTable,
    /// The file is not an executable one.
    Type,
    /// The table of the program headers is absent, has too short entries or leaves the file.
    ProgramTable,
    /// No program header is of a segment to load.
    NoLoadSegment,
}

impl fmt::Display for ElfDefect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Magic => "missing 7f 45 4c 46 magic",
            Self::Class => "class is not ELF32",
            Self::ByteOrder => "byte order is not little-endian",
            Self::Machine => "machine is not MIPS",
            Self::SectionTable => "section header table is missing or corrupted",
            Self::Type => "file type is not ET_EXEC",
            Self::ProgramTable => "program header table is missing or corrupted",
            Self::NoLoadSegment => "no PT_LOAD segment found",
        })
    }
}

/// Why the ILA refuses a `PT_LOAD` segment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SegmentDefect {
    /// The segment has more bytes in the file than in the memory.
    MemorySize {
        /// The number of bytes in the file.
        filesz: u32,
        /// The number of bytes in the memory.
        memsz: u32,
    },
    /// The data of the segment leaves the file.
    FileRange,
    /// The alignment is not a power of two; the ILA stops with the code `0xaa000015`.
    AlignmentValue {
        /// The value of `p_align`.
        align: u32,
    },
    /// The address and the offset in the file have different remainders by the alignment; the ILA stops with the code
    /// `0xaa000016`.
    AddressAlignment {
        /// The address of the segment.
        vaddr: u32,
        /// The offset of the segment in the file.
        offset: u32,
        /// The value of `p_align`.
        align: u32,
    },
    /// The segment leaves the 512 MiB of the physical window.
    AddressSpace {
        /// The address of the segment.
        vaddr: u32,
        /// The number of bytes in the memory.
        memsz: u32,
    },
    /// The segment would overwrite memory the ILA works in.
    Protected {
        /// The address of the segment.
        vaddr: u32,
        /// The number of bytes in the memory.
        memsz: u32,
        /// The physical range of the ILA.
        range: Range<u32>,
    },
}

impl fmt::Display for SegmentDefect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MemorySize { filesz, memsz } => write!(f, "p_filesz {filesz:#x} exceeds p_memsz {memsz:#x}"),
            Self::FileRange => write!(f, "data extends past end of file"),
            Self::AlignmentValue { align } => write!(f, "p_align {align:#x} is not a power of two"),
            Self::AddressAlignment { vaddr, offset, align } => write!(
                f,
                "p_vaddr {vaddr:#010x} and p_offset {offset:#x} are not congruent modulo p_align {align:#x} \
                 (0xaa000016)"
            ),
            Self::AddressSpace { vaddr, memsz } => {
                write!(f, "{memsz:#x} B at {vaddr:#010x} extends past 512 MiB physical window")
            }
            Self::Protected { vaddr, memsz, range } => {
                let (first, last) = (range.start, range.end - 1);
                write!(f, "{memsz:#x} B at {vaddr:#010x} overlaps ILA memory {first:#010x}..{last:#010x}")
            }
        }
    }
}

/// Why 512 words cannot be the microcode of a PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WcsDefect {
    /// Every word is the same, as in erased or zeroed memory.
    Filler {
        /// The word.
        word: u32,
    },
    /// There are too few different words for a program.
    FewWords {
        /// How many there are.
        distinct: usize,
    },
    /// The 32-bit sum of the words is 0.
    ZeroSum,
}

impl fmt::Display for WcsDefect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Filler { word } => write!(f, "all words equal {word:#010x}"),
            Self::FewWords { distinct } => write!(f, "only {distinct} distinct words"),
            Self::ZeroSum => write!(f, "word sum is 0"),
        }
    }
}

/// A mismatch between the input and the format, or a change that does not fit the image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Error {
    /// The image is not exactly 4 MiB long.
    ImageSize {
        /// The length of the input.
        actual: usize,
    },
    /// The dump of the flash is not exactly 8 MiB long.
    DumpSize {
        /// The length of the input.
        actual: usize,
    },
    /// There is no `SANDMAN` header with the `BB` and `FW` versions at the offset.
    BadSandman {
        /// The offset in the image.
        offset: usize,
    },
    /// The block at the offset does not start with the `boot_cfg` signature.
    BadBootCfg {
        /// The offset in the image.
        offset: usize,
    },
    /// The Option ROM image at the offset has a bad `55 AA` or `PCIR` header, or leaves its flash window.
    BadOptionRom {
        /// The offset in the flash image.
        offset: usize,
    },
    /// The `cinfo` entry points outside the ILA boot block.
    BadCinfo {
        /// The index of the entry.
        index: usize,
    },
    /// There is no `CPQ_LZH` magic where a container is expected.
    BadContainerMagic,
    /// The name is not 1 to 12 printable ASCII characters usable as a file name, padded with NUL to 13 bytes.
    BadContainerName,
    /// The container ends inside its header.
    TruncatedContainer,
    /// The unpacked size is above [`MAX_UNPACKED_SIZE`].
    UnpackedSizeTooLarge {
        /// The claimed size.
        size: usize,
    },
    /// The compressed stream ends in the middle of the data.
    TruncatedStream {
        /// How many bytes were unpacked before the end.
        unpacked: usize,
    },
    /// The last match of the stream runs past the expected size: the size or the stream is wrong.
    OutputOverrun {
        /// The expected size.
        expected: usize,
    },
    /// The unpacked data does not sum to the checksum in the container header.
    ContainerChecksum {
        /// The checksum in the header.
        stored: u8,
        /// The checksum of the unpacked data.
        actual: u8,
    },
    /// The image has no container with the name.
    MissingComponent {
        /// The name.
        name: ContainerName,
    },
    /// The unpacked component is not a little-endian ELF32 for MIPS.
    BadElf {
        /// What is wrong with it.
        defect: ElfDefect,
    },
    /// The pointer to a WCS table or the table itself is not in the data of a section, or the table is not aligned.
    BadWcsTable {
        /// The revision the table is for.
        revision: AsicRevision,
        /// The address that was to be read.
        vma: u32,
    },
    /// The words at the address of a WCS table are no microcode.
    BadWcsContents {
        /// The revision the table is for.
        revision: AsicRevision,
        /// The address of the table.
        vma: u32,
        /// What is wrong with the words.
        defect: WcsDefect,
    },
    /// The boot block is empty or does not fit its 64 KiB.
    BootblockSize {
        /// The length of the boot block.
        actual: usize,
    },
    /// The new container is longer than the space it may take.
    SlotOverflow {
        /// The name of the container the slot is for.
        slot: ContainerName,
        /// The length of the container.
        needed: usize,
        /// The length of the slot.
        capacity: usize,
    },
    /// The file does not fit the buffer the ILA unpacks it to.
    ElfTooLarge {
        /// The length of the file.
        size: usize,
        /// The length of the buffer.
        capacity: usize,
    },
    /// The ILA would refuse the segment.
    BadSegment {
        /// The index of the program header.
        index: usize,
        /// What is wrong with it.
        defect: SegmentDefect,
    },
    /// No `PT_LOAD` segment has data at the entry of the program.
    EntryOutsideSegments {
        /// The value of `e_entry`.
        entry: u32,
    },
    /// The 8-bit sum the ILA calculates over the image is not 0.
    ImageChecksum {
        /// The sum.
        actual: u8,
    },
    /// The CRC-32 in the trailer of the slot is not the one of its bytes.
    SlotChecksum {
        /// The name of the slot.
        slot: &'static str,
        /// The value in the trailer.
        stored: u32,
        /// The value calculated over the slot.
        actual: u32,
    },
    /// The record of `boot_cfg` does not describe the slot the image has.
    SlotTable {
        /// The name of the slot.
        slot: &'static str,
        /// The address in the record.
        flash_addr: u32,
        /// The length in the record.
        size: u32,
    },
    /// The records of `boot_cfg` do not let the unpack buffer of AAP1 have the length: it must lie between the length of
    /// its own record and the one of the other cores, and both records must have the same address.
    UnpackBufferSize {
        /// The length.
        size: u32,
        /// The records: the one of AAP1, then the one of the other cores.
        recorded: [UnpackBuffer; 2],
    },
    /// The bank to take an image from is erased.
    ErasedBank,
    /// The flash-resident WCS package at [`FLASH_WCS_OFFSET`] is damaged or conflicts with existing data.
    BadFlashWcs {
        /// Why the package is invalid.
        reason: String,
    },
    /// The WCS microcode table does not match any known stock 6.64 SHA-256 digest.
    UnknownWcs {
        /// The ASIC revision of the table.
        revision: AsicRevision,
        /// The SHA-256 digest of the table.
        sha256: [u8; 32],
    },
    /// The input is not a supported EFI PE/COFF image.
    BadEfiImage {
        /// Why the image is refused.
        reason: String,
    },
    /// The Option ROM input does not meet the PCI Firmware Specification requirements.
    BadOptionRomInput {
        /// Why the input is refused.
        reason: String,
    },
    /// The Option ROM image or chain exceeds the allowed size limit.
    OptionRomTooLarge {
        /// The length of the Option ROM in bytes.
        size: usize,
        /// The maximum allowed length in bytes.
        max: usize,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ImageSize { actual } => {
                write!(f, "image size is {actual} B, expected exactly {IMAGE_SIZE} B (4 MiB)")
            }
            Self::DumpSize { actual } => {
                write!(f, "flash dump size is {actual} B, expected exactly {FLASH_DUMP_SIZE} B (8 MiB)")
            }
            Self::BadSandman { offset } => write!(f, "missing SANDMAN header with BB and FW versions @ {offset:#08x}"),
            Self::BadBootCfg { offset } => write!(f, "missing boot_cfg signature 00 a5 5a 96 69 @ {offset:#08x}"),
            Self::BadOptionRom { offset } => write!(f, "corrupted Option ROM image (55 AA, PCIR) @ {offset:#08x}"),
            Self::BadCinfo { index } => write!(f, "cinfo[{index}] entry points outside ILA"),
            Self::BadContainerMagic => write!(f, "missing CPQ_LZH magic"),
            Self::BadContainerName => {
                write!(
                    f,
                    "CPQ_LZH container name must be 1-12 printable ASCII characters without whitespace, '/' or '\\'"
                )
            }
            Self::TruncatedContainer => write!(f, "CPQ_LZH container ends inside header"),
            Self::UnpackedSizeTooLarge { size } => {
                write!(f, "unpacked size {size} B exceeds limit of {MAX_UNPACKED_SIZE} B")
            }
            Self::TruncatedStream { unpacked } => write!(f, "compressed stream ends after {unpacked} B"),
            Self::OutputOverrun { expected } => write!(f, "compressed stream exceeds expected {expected} B"),
            Self::ContainerChecksum { stored, actual } => {
                write!(f, "unpacked data checksum is {actual:#04x}, header has {stored:#04x}")
            }
            Self::MissingComponent { name } => write!(f, "container {name} not found in image"),
            Self::BadElf { defect } => write!(f, "not a little-endian MIPS ELF32: {defect}"),
            Self::BadWcsTable { revision, vma } => {
                let revision = *revision as u8;
                write!(f, "WCS rev {revision}: no section data at {vma:#010x}; image may not be version 6.64")
            }
            Self::BadWcsContents { revision, vma, defect } => {
                let revision = *revision as u8;
                write!(
                    f,
                    "WCS rev {revision}: data at {vma:#010x} is not microcode: {defect}; image may not be version 6.64"
                )
            }
            Self::BootblockSize { actual } => {
                write!(f, "bootblock size is {actual} B, expected 1 to {BOOTBLOCK_SIZE} B")
            }
            Self::SlotOverflow { slot, needed, capacity } => {
                write!(f, "container requires {needed} B, slot {slot} capacity is only {capacity} B")
            }
            Self::ElfTooLarge { size, capacity } => {
                write!(f, "ELF size is {size} B, ILA unpack buffer is {capacity} B; strip unused sections")
            }
            Self::BadSegment { index, defect } => write!(f, "ILA will reject segment {index}: {defect}"),
            Self::EntryOutsideSegments { entry } => {
                write!(f, "entry point {entry:#010x} lies outside PT_LOAD segment data")
            }
            Self::ImageChecksum { actual } => write!(f, "ILA checksum is {actual:#04x}, expected 0x00"),
            Self::SlotChecksum { slot, stored, actual } => {
                write!(f, "slot {slot} CRC-32 is {actual:#010x}, trailer has {stored:#010x}")
            }
            Self::SlotTable { slot, flash_addr, size } => {
                write!(
                    f,
                    "slot {slot} entry points to {flash_addr:#010x}, {size:#x} B, which does not match image slot"
                )
            }
            Self::UnpackBufferSize { size, recorded: [aap1, others] } => write!(
                f,
                "AAP1 unpack buffer cannot be {size:#x} B: boot_cfg has {aap1} for AAP1, {others} for AAP2 and IOP"
            ),
            Self::ErasedBank => write!(f, "bank is erased"),
            Self::BadFlashWcs { reason } => {
                write!(f, "corrupted Flash WCS package @ {FLASH_WCS_OFFSET:#08x}: {reason}")
            }
            Self::UnknownWcs { revision, sha256 } => {
                let rev = *revision as u8;
                write!(f, "WCS rev {rev} has unknown SHA-256 ")?;
                for byte in sha256 {
                    write!(f, "{byte:02x}")?;
                }
                write!(f, " (not from firmware 6.64); pass --allow-unknown-wcs to embed at your own risk")
            }
            Self::BadEfiImage { reason } => write!(f, "invalid EFI PE image: {reason}"),
            Self::BadOptionRomInput { reason } => write!(f, "invalid Option ROM input: {reason}"),
            Self::OptionRomTooLarge { size, max } => {
                write!(f, "Option ROM size {size} B exceeds limit of {max} B")
            }
        }
    }
}

impl std::error::Error for Error {}
