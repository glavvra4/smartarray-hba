//! The extraction of the WCS, on a synthetic ELF file: the words of the vendor stay out of the repository.

use pm8011_image::{AsicRevision, ElfDefect, Error, WcsDefect, extract_wcs_from_aap2_elf};

#[path = "common/aap2.rs"]
mod aap2;

#[test]
fn both_tables_are_read_through_their_pointers() {
    let elf = aap2::elf();
    let wcs = extract_wcs_from_aap2_elf(&elf).unwrap();
    let cases = [
        (&wcs.rev_b, AsicRevision::RevB, 0x9c87_1000, 0x200, 0x0100_0000),
        (&wcs.rev_c, AsicRevision::RevC, 0x9c87_1800, 0xa00, 0x0200_0000),
    ];
    for (table, revision, vma, elf_offset, first) in cases {
        assert_eq!((table.revision, table.vma, table.elf_offset), (revision, vma, elf_offset));
        assert_eq!(table.words, std::array::from_fn(|index| first + index as u32), "{revision:?}");
        assert_eq!(table.to_le_bytes(), elf[elf_offset..elf_offset + 2048], "{revision:?}");
    }
}

#[test]
fn a_file_that_is_no_elf32_le_for_mips_is_refused() {
    let good = aap2::elf();
    let with = |offset: usize, patch: &[u8]| {
        let mut elf = good.clone();
        elf[offset..offset + patch.len()].copy_from_slice(patch);
        elf
    };
    let cases = [
        ("nothing", Vec::new(), ElfDefect::Magic),
        ("the magic", with(3, b"X"), ElfDefect::Magic),
        ("only the magic", good[..4].to_vec(), ElfDefect::Class),
        ("ELF64", with(4, &[2]), ElfDefect::Class),
        ("big-endian", with(5, &[2]), ElfDefect::ByteOrder),
        ("x86-64", with(0x12, &[0x3e]), ElfDefect::Machine),
        ("cut in the header", good[..0x31].to_vec(), ElfDefect::SectionTable),
        ("no sections", with(0x30, &[0]), ElfDefect::SectionTable),
        ("headers of another size", with(0x2e, &[41]), ElfDefect::SectionTable),
        ("one header too many", with(0x30, &[3]), ElfDefect::SectionTable),
        ("cut in the section table", good[..good.len() - 1].to_vec(), ElfDefect::SectionTable),
        ("a section table at the end of the memory", with(0x20, &[0xff; 4]), ElfDefect::SectionTable),
    ];
    for (case, elf, defect) in cases {
        // Only the error here and below: a failure would print all the words.
        assert_eq!(extract_wcs_from_aap2_elf(&elf).err(), Some(Error::BadElf { defect }), "{case}");
    }
}

#[test]
fn words_that_are_no_program_are_refused() {
    let with = |words: &dyn Fn(u32) -> u32| {
        let mut elf = aap2::elf();
        for (index, word) in elf[0xa00..0x1200].as_chunks_mut::<4>().0.iter_mut().enumerate() {
            *word = words(index as u32).to_le_bytes();
        }
        extract_wcs_from_aap2_elf(&elf).err()
    };
    let refused = |defect| Some(Error::BadWcsContents { revision: AsicRevision::RevC, vma: 0x9c87_1800, defect });
    assert_eq!(with(&|_| 0), refused(WcsDefect::Filler { word: 0 }));
    assert_eq!(with(&|_| u32::MAX), refused(WcsDefect::Filler { word: u32::MAX }));
    assert_eq!(with(&|index| 1 + index % 7), refused(WcsDefect::FewWords { distinct: 7 }));
    assert_eq!(with(&|index| 1 + index % 8), None);
    // 0 + 1 + … + 510 is 130305; the last word takes it off.
    assert_eq!(
        with(&|index| if index == 511 { 130_305_u32.wrapping_neg() } else { index }),
        refused(WcsDefect::ZeroSum)
    );
}

#[test]
fn a_table_outside_the_data_of_a_section_is_refused() {
    let (rev_b, rev_c) = (AsicRevision::RevB, AsicRevision::RevC);
    let no_pointer = (rev_b, 0x9c87_0f64);
    // The fields of the section header start at 0x1228.
    let cases = [
        ("a section without data", 0x122c, 8, no_pointer),
        ("a section out of the memory", 0x1230, 0, no_pointer),
        ("a section above the pointers", 0x1234, 0x9c87_0f68, no_pointer),
        ("data past the end of the file", 0x1238, 0x1300, no_pointer),
        ("data at the end of the memory", 0x1238, 0xffff_ffff, no_pointer),
        ("a section that ends in the first pointer", 0x123c, 0x67, no_pointer),
        ("a section that ends in the second pointer", 0x123c, 0x6b, (rev_b, 0x9c87_1000)),
        ("a section one byte short of the last table", 0x123c, 0x10ff, (rev_c, 0x9c87_1800)),
        ("a table one word past the section", 0x168, 0x9c87_1804, (rev_c, 0x9c87_1804)),
        ("a table below the section", 0x164, 0x9c87_0efc, (rev_b, 0x9c87_0efc)),
        ("a table at the end of the memory", 0x164, 0xffff_fffc, (rev_b, 0xffff_fffc)),
        ("an unaligned table", 0x164, 0x9c87_1001, (rev_b, 0x9c87_1001)),
    ];
    for (case, offset, value, (revision, vma)) in cases {
        let mut elf = aap2::elf();
        elf[offset..offset + 4].copy_from_slice(&u32::to_le_bytes(value));
        assert_eq!(extract_wcs_from_aap2_elf(&elf).err(), Some(Error::BadWcsTable { revision, vma }), "{case}");
    }
}
