//! The ELF files the ILA `02.31` loads from the `CPQ_LZH` slots: its checks, repeated before a file gets into an image,
//! and the smallest program that keeps a core asleep.
//!
//! The checks come from the static analysis of the loader (`re/firmware-layout/stock-6.64-layout.md`, 3.6). The ILA of a
//! P212 has loaded and started files that pass them, `pm8011-hba` and two parked programs, from both banks.

use std::fmt;
use std::ops::Range;

use crate::error::{ElfDefect, SegmentDefect};
use crate::{Error, UnpackBuffer, read};

/// The number of an executable file in `e_type`.
const ET_EXEC: u16 = 2;
/// The number of MIPS in `e_machine`.
const EM_MIPS: u16 = 8;
/// The type of a segment that is loaded.
const PT_LOAD: u32 = 1;
/// The size of an ELF32 file header.
const FILE_HEADER: usize = 52;
/// The size of an ELF32 program header.
const PROGRAM_HEADER: usize = 32;

/// The bits of an address in kseg0 or kseg1 that make the physical one.
const PHYSICAL: u32 = 0x1fff_ffff;
/// The length of the physical window.
const PHYSICAL_SIZE: u32 = PHYSICAL + 1;
/// The length of the SRAM the ILA works in.
const ILA_SRAM_SIZE: u32 = 0x3_0000;

/// A core the ILA loads a program for in the FFR mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IlaCore {
    /// Core 2, the boot core; its program is in `aap1.mem`.
    Aap1,
    /// Core 4; its program is in `aap2.mem`.
    Aap2,
    /// Core 0; its program is in `firmware.stp`.
    Iop,
}

impl IlaCore {
    /// The cores in the order of their slot records in `boot_cfg`; `core as usize` is the index of a record.
    pub(crate) const ALL: [Self; 3] = [Self::Aap1, Self::Aap2, Self::Iop];

    /// Returns the name of the container the ILA takes the program from.
    pub fn container(self) -> &'static str {
        match self {
            Self::Aap1 => "aap1.mem",
            Self::Aap2 => "aap2.mem",
            Self::Iop => "firmware.stp",
        }
    }

    /// Returns the buffer the ILA unpacks the program to with the `boot_cfg` of the stock 6.64.
    pub fn default_unpack_buffer(self) -> UnpackBuffer {
        let size = match self {
            Self::Aap1 => 0x5_0000,
            Self::Aap2 | Self::Iop => 0x16_0000,
        };
        UnpackBuffer { addr: 0x804a_0000, size }
    }

    /// Returns the physical ranges no segment with data in the file may touch: the SRAM of the ILA, then the buffer with
    /// the file itself.
    fn protected_ranges(self, unpack: UnpackBuffer) -> [Range<u32>; 2] {
        // The same SRAM is at another address for each side.
        let sram = match self {
            Self::Aap1 => 0x1c40_0000,
            Self::Aap2 | Self::Iop => 0x1fc0_0000,
        };
        let buffer = unpack.addr & PHYSICAL;
        [sram..sram + ILA_SRAM_SIZE, buffer..buffer.saturating_add(unpack.size).min(PHYSICAL_SIZE)]
    }
}

impl fmt::Display for IlaCore {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Aap1 => "AAP1",
            Self::Aap2 => "AAP2",
            Self::Iop => "IOP",
        })
    }
}

/// A `PT_LOAD` segment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ProgramSegment {
    /// The address the ILA copies the segment to.
    pub vaddr: u32,
    /// The number of bytes in the file.
    pub filesz: u32,
    /// The number of bytes in the memory; the ILA zeroes those the file does not have.
    pub memsz: u32,
    /// The alignment of the address.
    pub align: u32,
    /// The `PF_*` flags; the ILA does not read them.
    pub flags: u32,
}

impl ProgramSegment {
    /// Reads a segment and checks it as the ILA does; `protected` are the ranges of [`IlaCore::protected_ranges`].
    fn parse(file: &[u8], header: &[u8], protected: &[Range<u32>]) -> Result<Self, SegmentDefect> {
        let field = |offset| read::u32_le(header, offset).ok_or(SegmentDefect::FileRange);
        let segment = Self {
            vaddr: field(0x08)?,
            filesz: field(0x10)?,
            memsz: field(0x14)?,
            align: field(0x1c)?,
            flags: field(0x18)?,
        };
        let Self { vaddr, filesz, memsz, align, .. } = segment;
        let offset = field(0x04)?;
        if filesz > memsz {
            return Err(SegmentDefect::MemorySize { filesz, memsz });
        }
        if u64::from(offset) + u64::from(filesz) > file.len() as u64 {
            return Err(SegmentDefect::FileRange);
        }
        // The ILA compares the address with the offset and does not ask for an aligned address (`0xbfc032dc..0xbfc03334`).
        if align >= 3 && !align.is_power_of_two() {
            return Err(SegmentDefect::AlignmentValue { align });
        }
        if align >= 3 && (vaddr ^ offset) & (align - 1) != 0 {
            return Err(SegmentDefect::AddressAlignment { vaddr, offset, align });
        }

        let start = vaddr & PHYSICAL;
        // Past the window the physical address of the ILA would start over.
        let end = start.checked_add(memsz).filter(|end| *end <= PHYSICAL_SIZE);
        let end = end.ok_or(SegmentDefect::AddressSpace { vaddr, memsz })?;
        // The ILA skips this check when `p_filesz` is 0 (`0xbfc03420..0xbfc03424`): the stock `firmware.stp` has such a
        // segment over the unpack buffer.
        let touches = |range: &&Range<u32>| filesz != 0 && start < range.end && range.start < end;
        match protected.iter().find(touches) {
            Some(range) => Err(SegmentDefect::Protected { vaddr, memsz, range: range.clone() }),
            None => Ok(segment),
        }
    }

    /// Returns whether the byte at the address comes from the file.
    fn has_data_at(&self, address: u32) -> bool {
        address.checked_sub(self.vaddr).is_some_and(|offset| offset < self.filesz)
    }
}

/// What the ILA takes from a file it accepts.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IlaElfReport {
    /// The address the core starts at.
    pub entry: u32,
    /// The length of the file, which the unpack buffer holds.
    pub unpacked_size: usize,
    /// The `PT_LOAD` segments in the order of their headers.
    pub segments: Vec<ProgramSegment>,
}

/// Checks that the ILA would load the file for the core with the `boot_cfg` of the stock 6.64.
///
/// # Errors
///
/// Those of [`validate_ila_elf_with_unpack`].
pub fn validate_ila_elf(bytes: &[u8], core: IlaCore) -> Result<IlaElfReport, Error> {
    validate_ila_elf_with_unpack(bytes, core, core.default_unpack_buffer())
}

/// Checks that the ILA would load the file for the core through the buffer, the one of
/// [`crate::BootCfg::unpack_buffer`] for an image.
///
/// Beyond the checks of the ILA the entry must be in the bytes of a segment: the ILA jumps wherever `e_entry` points.
///
/// # Errors
///
/// - [`Error::BadElf`] when the file is not an executable little-endian ELF32 for MIPS with whole program headers;
/// - [`Error::ElfTooLarge`] when the file does not fit the unpack buffer of the ILA;
/// - [`Error::BadSegment`] with the first segment the ILA would refuse;
/// - [`Error::EntryOutsideSegments`] when no segment has data at the entry.
pub fn validate_ila_elf_with_unpack(bytes: &[u8], core: IlaCore, unpack: UnpackBuffer) -> Result<IlaElfReport, Error> {
    let bad_elf = |defect| Error::BadElf { defect };
    check_ident(bytes).map_err(bad_elf)?;
    if read::u16_le(bytes, 0x10) != Some(ET_EXEC) {
        return Err(bad_elf(ElfDefect::Type));
    }
    let capacity = unpack.size as usize;
    if bytes.len() > capacity {
        return Err(Error::ElfTooLarge { size: bytes.len(), capacity });
    }
    let (entry, headers) = program_headers(bytes).ok_or(bad_elf(ElfDefect::ProgramTable))?;

    let protected = core.protected_ranges(unpack);
    let mut segments = Vec::new();
    for (index, header) in headers.enumerate() {
        if read::u32_le(header, 0) == Some(PT_LOAD) {
            let segment = ProgramSegment::parse(bytes, header, &protected);
            segments.push(segment.map_err(|defect| Error::BadSegment { index, defect })?);
        }
    }
    if segments.is_empty() {
        return Err(bad_elf(ElfDefect::NoLoadSegment));
    }
    if !segments.iter().any(|segment| segment.has_data_at(entry)) {
        return Err(Error::EntryOutsideSegments { entry });
    }
    Ok(IlaElfReport { entry, unpacked_size: bytes.len(), segments })
}

/// Checks the fields every little-endian ELF32 for MIPS has.
pub(crate) fn check_ident(file: &[u8]) -> Result<(), ElfDefect> {
    if !file.starts_with(b"\x7fELF") {
        return Err(ElfDefect::Magic);
    }
    if file.get(4) != Some(&1) {
        return Err(ElfDefect::Class);
    }
    if file.get(5) != Some(&1) {
        return Err(ElfDefect::ByteOrder);
    }
    if read::u16_le(file, 0x12) != Some(EM_MIPS) {
        return Err(ElfDefect::Machine);
    }
    Ok(())
}

/// Returns the entry and the program headers; `None` when there are none, or they are too short or leave the file.
fn program_headers(file: &[u8]) -> Option<(u32, impl Iterator<Item = &[u8]>)> {
    let entry = read::u32_le(file, 0x18)?;
    let offset = usize::try_from(read::u32_le(file, 0x1c)?).ok()?;
    let entry_size = usize::from(read::u16_le(file, 0x2a)?);
    let count = usize::from(read::u16_le(file, 0x2c)?);
    if entry_size < PROGRAM_HEADER || count == 0 {
        return None;
    }
    let table = file.get(offset..)?.get(..count * entry_size)?;
    Some((entry, table.chunks_exact(entry_size)))
}

/// The page of a parked program: the alignment of its only segment and the offset of the segment in the file.
const PARK_PAGE: u32 = 0x1000;
/// The program that keeps a core asleep, MIPS32r2. An interrupt that ends `wait` is not taken, and the loop goes back.
const PARK_CODE: [u32; 4] = [
    0x4160_6000, // di $zero
    0x4200_0020, // 1: wait
    0x1000_fffe, // b 1b
    0x0000_0000, // nop in the delay slot
];
/// `e_flags`: `EF_MIPS_ARCH_32R2`, `EF_MIPS_ABI_O32` and `EF_MIPS_NOREORDER`. The ILA does not read them.
const PARK_FLAGS: u32 = 0x7000_1001;

/// Returns an ELF file whose only segment, at `entry_vaddr`, disables the interrupts and sleeps for ever.
///
/// It takes the place of a stock program whose core must not touch the hardware.
///
/// # Panics
///
/// When `entry_vaddr` is not a multiple of 4 KiB: the ILA would refuse the segment.
pub fn build_mips_park_elf(entry_vaddr: u32) -> Vec<u8> {
    assert!(entry_vaddr.is_multiple_of(PARK_PAGE), "the address {entry_vaddr:#010x} is not a multiple of 4 KiB");
    let code_size = size_of_val(&PARK_CODE) as u32;

    let mut elf = Vec::new();
    let words = |elf: &mut Vec<u8>, words: &[u32]| elf.extend(words.iter().flat_map(|word| word.to_le_bytes()));
    let halves = |elf: &mut Vec<u8>, halves: &[u16]| elf.extend(halves.iter().flat_map(|half| half.to_le_bytes()));
    // ELF32, little-endian, version 1, no ABI of an operating system.
    elf.extend_from_slice(b"\x7fELF\x01\x01\x01\0\0\0\0\0\0\0\0\0");
    halves(&mut elf, &[ET_EXEC, EM_MIPS]);
    // The version, the entry, the program headers, no section headers, the flags.
    words(&mut elf, &[1, entry_vaddr, FILE_HEADER as u32, 0, PARK_FLAGS]);
    // The sizes of the headers and their numbers: one program header, no sections.
    halves(&mut elf, &[FILE_HEADER as u16, PROGRAM_HEADER as u16, 1, 0, 0, 0]);
    // The offset in the file, both addresses, both sizes, PF_R | PF_X, the alignment.
    words(&mut elf, &[PT_LOAD, PARK_PAGE, entry_vaddr, entry_vaddr, code_size, code_size, 5, PARK_PAGE]);
    elf.resize(PARK_PAGE as usize, 0);
    words(&mut elf, &PARK_CODE);
    elf
}

#[cfg(test)]
mod tests {
    use super::{
        IlaCore, IlaElfReport, ProgramSegment, build_mips_park_elf, validate_ila_elf, validate_ila_elf_with_unpack,
    };
    use crate::{ElfDefect, Error, SegmentDefect, UnpackBuffer};

    /// The fields of the only program header of a parked program.
    const OFFSET: usize = 0x38;
    const VADDR: usize = 0x3c;
    const FILESZ: usize = 0x44;
    const MEMSZ: usize = 0x48;
    const ALIGN: usize = 0x50;
    const ENTRY: usize = 0x18;

    /// Returns a file for AAP1, valid until the words at the offsets are changed.
    fn elf_with(patches: &[(usize, u32)]) -> Vec<u8> {
        let mut elf = build_mips_park_elf(0x8018_0000);
        for (offset, word) in patches {
            elf[*offset..offset + 4].copy_from_slice(&word.to_le_bytes());
        }
        elf
    }

    /// Returns a file with the segment moved together with the entry.
    fn elf_at(vaddr: u32, memsz: u32) -> Vec<u8> {
        elf_with(&[(ENTRY, vaddr), (VADDR, vaddr), (MEMSZ, memsz)])
    }

    #[test]
    fn a_parked_program_is_one_segment_of_four_instructions() {
        for (core, entry) in [(IlaCore::Aap2, 0x8032_0000), (IlaCore::Iop, 0x8080_0000)] {
            let elf = build_mips_park_elf(entry);
            let segment = ProgramSegment { vaddr: entry, filesz: 16, memsz: 16, align: 0x1000, flags: 5 };
            let report = IlaElfReport { entry, unpacked_size: 0x1010, segments: vec![segment] };
            assert_eq!(validate_ila_elf(&elf, core), Ok(report), "{core}");
            // di $zero; wait; b to the wait; nop
            assert_eq!(elf[0x1000..], *b"\x00\x60\x60\x41\x20\x00\x00\x42\xfe\xff\x00\x10\x00\x00\x00\x00", "{core}");
        }
    }

    #[test]
    fn the_instructions_of_a_parked_program_have_the_fields_of_the_manual() {
        let elf = build_mips_park_elf(0x8080_0000);
        let code: Vec<u32> = elf[0x1000..].as_chunks().0.iter().map(|word| u32::from_le_bytes(*word)).collect();
        // COP0 (0x10), MFMC0 (0x0b), rt = $zero, CP0 register 12 (Status), sc = 0 for DI.
        assert_eq!(code[0], 0x10 << 26 | 0x0b << 21 | 12 << 11);
        // COP0 with the CO bit and the function WAIT (0x20).
        assert_eq!(code[1], 0x10 << 26 | 1 << 25 | 0x20);
        // BEQ $zero, $zero: the offset counts words from the delay slot.
        assert_eq!(code[2] >> 16, 0x04 << 10);
        let target = 3 + i32::from(code[2] as u16 as i16);
        assert_eq!((target, code[3]), (1, 0), "the branch goes to the wait, with a nop after it");
    }

    #[test]
    #[should_panic(expected = "is not a multiple of 4 KiB")]
    fn a_parked_program_starts_at_a_page() {
        build_mips_park_elf(0x8080_0320);
    }

    #[test]
    fn a_file_the_ila_cannot_read_is_refused() {
        let good = elf_with(&[]);
        let with = |offset: usize, patch: &[u8]| {
            let mut elf = good.clone();
            elf[offset..offset + patch.len()].copy_from_slice(patch);
            elf
        };
        let cases = [
            ("nothing", Vec::new(), ElfDefect::Magic),
            ("big-endian", with(5, &[2]), ElfDefect::ByteOrder),
            ("a relocatable file", with(0x10, &[1]), ElfDefect::Type),
            ("cut in the header", good[..0x2d].to_vec(), ElfDefect::ProgramTable),
            ("no program headers", with(0x2c, &[0]), ElfDefect::ProgramTable),
            ("short program headers", with(0x2a, &[31]), ElfDefect::ProgramTable),
            ("program headers past the end", with(0x1c, &[0xff; 4]), ElfDefect::ProgramTable),
            ("cut in the program header", good[..0x53].to_vec(), ElfDefect::ProgramTable),
            ("no segment to load", with(0x34, &[4]), ElfDefect::NoLoadSegment),
        ];
        for (case, elf, defect) in cases {
            assert_eq!(validate_ila_elf(&elf, IlaCore::Aap1), Err(Error::BadElf { defect }), "{case}");
        }
    }

    #[test]
    fn a_segment_the_ila_refuses_is_named_with_the_reason() {
        let cases = [
            ("less memory than data", (MEMSZ, 15), SegmentDefect::MemorySize { filesz: 16, memsz: 15 }),
            ("data past the end of the file", (OFFSET, 0x1001), SegmentDefect::FileRange),
            ("an offset at the end of the memory", (OFFSET, u32::MAX), SegmentDefect::FileRange),
            ("an alignment that is no power of two", (ALIGN, 3), SegmentDefect::AlignmentValue { align: 3 }),
        ];
        for (case, patch, defect) in cases {
            let elf = elf_with(&[patch]);
            assert_eq!(validate_ila_elf(&elf, IlaCore::Aap1), Err(Error::BadSegment { index: 0, defect }), "{case}");
        }
    }

    #[test]
    fn an_address_and_an_offset_have_one_remainder_by_the_alignment() {
        let cases = [
            ("the 64 KiB pages of lld", 0x8018_1000, 0x1000, 0x1_0000, true),
            ("an aligned address with an offset that is not", 0x8018_0000, 0x10, 0x40, false),
            ("an aligned offset with an address that is not", 0x8018_1000, 0, 0x1_0000, false),
            ("a difference in the highest bit of the remainder", 0x8018_0020, 0, 0x40, false),
            ("a difference of the whole alignment", 0x8018_0040, 0, 0x40, true),
        ];
        for (case, vaddr, offset, align, is_accepted) in cases {
            let elf = elf_with(&[(ENTRY, vaddr), (VADDR, vaddr), (OFFSET, offset), (ALIGN, align)]);
            let defect = SegmentDefect::AddressAlignment { vaddr, offset, align };
            let expected = (!is_accepted).then_some(Error::BadSegment { index: 0, defect });
            assert_eq!(validate_ila_elf(&elf, IlaCore::Aap1).err(), expected, "{case}");
        }
    }

    #[test]
    fn an_alignment_below_three_binds_no_address() {
        for align in [0, 1, 2] {
            let elf = elf_with(&[(ALIGN, align), (VADDR, 0x8018_0001), (ENTRY, 0x8018_0001)]);
            assert!(validate_ila_elf(&elf, IlaCore::Aap1).is_ok(), "{align}");
        }
        let elf = elf_with(&[(ALIGN, 4), (VADDR, 0x8018_0002)]);
        let defect = SegmentDefect::AddressAlignment { vaddr: 0x8018_0002, offset: 0x1000, align: 4 };
        assert_eq!(validate_ila_elf(&elf, IlaCore::Aap1), Err(Error::BadSegment { index: 0, defect }));
    }

    #[test]
    fn a_segment_may_touch_the_memory_of_the_ila_but_not_enter_it() {
        let (aap1, aap2, iop) = (IlaCore::Aap1, IlaCore::Aap2, IlaCore::Iop);
        let sram = Some(0x1c40_0000..0x1c43_0000);
        let other_sram = Some(0x1fc0_0000..0x1fc3_0000);
        let buffer = Some(0x004a_0000..0x004f_0000);
        let large_buffer = Some(0x004a_0000..0x0060_0000);
        let cases = [
            (aap1, 0x8049_f000, 0x1000, None),
            (aap1, 0x8049_f000, 0x1001, buffer.clone()),
            (aap1, 0x8018_0000, 0x0100_0000, buffer.clone()),
            (aap1, 0xa04e_f000, 0x1000, buffer),
            (aap1, 0x804f_0000, 0x1000, None),
            (aap1, 0xbc3f_f000, 0x1000, None),
            (aap1, 0xbc3f_f000, 0x1001, sram.clone()),
            (aap1, 0x9c42_f000, 0x1000, sram),
            (aap1, 0xbc43_0000, 0x1000, None),
            (aap1, 0xbfc0_0000, 0x1000, None),
            (aap2, 0x804f_0000, 0x1000, large_buffer.clone()),
            (iop, 0x805f_f000, 0x1000, large_buffer),
            (iop, 0x8060_0000, 0x1000, None),
            (aap2, 0x9fc2_f000, 0x1000, other_sram.clone()),
            (iop, 0xbfc0_0000, 0x1000, other_sram),
            (iop, 0xbc40_0000, 0x1000, None),
        ];
        for (core, vaddr, memsz, range) in cases {
            let defect = range.map(|range| SegmentDefect::Protected { vaddr, memsz, range });
            let expected = defect.map(|defect| Error::BadSegment { index: 0, defect });
            let result = validate_ila_elf(&elf_at(vaddr, memsz), core);
            assert_eq!(result.err(), expected, "{core} {vaddr:#x} + {memsz:#x}");
        }
    }

    #[test]
    fn only_a_segment_without_data_may_enter_the_memory_of_the_ila() {
        // The address and the length of the segment 11 of the stock `firmware.stp` 6.64.
        let (vaddr, memsz) = (0x804a_0000, 0x1e_f800);
        let elf = |filesz: u32| {
            // A second program header in the zeros after the first one.
            let mut elf = build_mips_park_elf(0x8080_0000);
            elf[0x2c] = 2;
            elf.copy_within(0x34..0x54, 0x54);
            for (field, word) in [(VADDR, vaddr), (FILESZ, filesz), (MEMSZ, memsz)] {
                elf[field + 0x20..field + 0x24].copy_from_slice(&word.to_le_bytes());
            }
            elf
        };
        let segments = vec![
            ProgramSegment { vaddr: 0x8080_0000, filesz: 16, memsz: 16, align: 0x1000, flags: 5 },
            ProgramSegment { vaddr, filesz: 0, memsz, align: 0x1000, flags: 5 },
        ];
        let report = IlaElfReport { entry: 0x8080_0000, unpacked_size: 0x1010, segments };
        assert_eq!(validate_ila_elf(&elf(0), IlaCore::Iop), Ok(report));

        let defect = SegmentDefect::Protected { vaddr, memsz, range: 0x4a_0000..0x60_0000 };
        assert_eq!(validate_ila_elf(&elf(1), IlaCore::Iop), Err(Error::BadSegment { index: 1, defect }));
    }

    #[test]
    fn a_segment_ends_with_the_physical_window() {
        let refused = |vaddr, memsz| validate_ila_elf(&elf_at(vaddr, memsz), IlaCore::Aap1).err();
        assert_eq!(refused(0x9fff_f000, 0x1000), None);
        for (vaddr, memsz) in [(0x9fff_f000, 0x1001), (0x8018_0000, u32::MAX)] {
            let defect = SegmentDefect::AddressSpace { vaddr, memsz };
            assert_eq!(refused(vaddr, memsz), Some(Error::BadSegment { index: 0, defect }));
        }
    }

    #[test]
    fn every_segment_is_checked() {
        // The second header overwrites nothing: the bytes after the first one are zeros.
        let mut elf = elf_with(&[]);
        elf[0x2c] = 2;
        elf.copy_within(0x34..0x54, 0x54);
        elf[0x54 + 8..0x54 + 12].copy_from_slice(&0x804a_0000_u32.to_le_bytes());
        let defect = SegmentDefect::Protected { vaddr: 0x804a_0000, memsz: 16, range: 0x4a_0000..0x4f_0000 };
        assert_eq!(validate_ila_elf(&elf, IlaCore::Aap1), Err(Error::BadSegment { index: 1, defect }));
    }

    #[test]
    fn the_entry_is_in_the_data_of_a_segment() {
        // The memory is longer than the data: zeros are no code.
        for (entry, is_accepted) in
            [(0x8017_ffff, false), (0x8018_0000, true), (0x8018_000f, true), (0x8018_0010, false)]
        {
            let result = validate_ila_elf(&elf_with(&[(ENTRY, entry), (MEMSZ, 0x100)]), IlaCore::Aap1);
            let expected = (!is_accepted).then_some(Error::EntryOutsideSegments { entry });
            assert_eq!(result.err(), expected, "{entry:#x}");
        }
        assert!(validate_ila_elf(&elf_with(&[(FILESZ, 0)]), IlaCore::Aap1).is_err());
    }

    #[test]
    fn a_file_fills_the_unpack_buffer_at_most() {
        for (core, capacity) in [(IlaCore::Aap1, 0x5_0000), (IlaCore::Aap2, 0x16_0000), (IlaCore::Iop, 0x16_0000)] {
            let mut elf = elf_with(&[]);
            elf.resize(capacity, 0);
            assert!(validate_ila_elf(&elf, core).is_ok(), "{core}");
            elf.push(0);
            let error = Error::ElfTooLarge { size: capacity + 1, capacity };
            assert_eq!(validate_ila_elf(&elf, core), Err(error), "{core}");
        }
    }

    #[test]
    fn a_buffer_of_boot_cfg_sets_both_the_limit_and_the_closed_range() {
        let check = |vaddr, addr, size| {
            validate_ila_elf_with_unpack(&elf_at(vaddr, 0x1000), IlaCore::Aap1, UnpackBuffer { addr, size }).err()
        };
        let closed = |vaddr, range| {
            Some(Error::BadSegment { index: 0, defect: SegmentDefect::Protected { vaddr, memsz: 0x1000, range } })
        };
        // The file is 0x1010 bytes long. The buffer is somewhere else, so the default one is free.
        let too_large = Some(Error::ElfTooLarge { size: 0x1010, capacity: 0x100f });
        let up_to_the_window = closed(0x9fff_f000, 0x1fff_0000..0x2000_0000);
        let cases = [
            ("the default buffer", 0x804a_0000, 0x8100_0000, 0x1010, None),
            ("before the buffer", 0x80ff_f000, 0x8100_0000, 0x1010, None),
            ("the last bytes", 0x8100_1000, 0x8100_0000, 0x1010, closed(0x8100_1000, 0x0100_0000..0x0100_1010)),
            ("after the buffer", 0x8100_2000, 0x8100_0000, 0x1010, None),
            ("a buffer in kseg1", 0x8100_0000, 0xa100_0000, 0x1010, closed(0x8100_0000, 0x0100_0000..0x0100_1010)),
            ("a short buffer", 0x8018_0000, 0x8100_0000, 0x100f, too_large),
            ("a buffer past the window", 0x9fff_f000, 0x9fff_0000, u32::MAX, up_to_the_window),
        ];
        for (case, vaddr, addr, size, expected) in cases {
            assert_eq!(check(vaddr, addr, size), expected, "{case}");
        }
    }
}
