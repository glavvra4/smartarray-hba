//! The extraction of the WCS, on a synthetic ELF file: the words of the vendor stay out of the repository.

use pm8011_image::checksum::{crc32_ieee, ila_image_checksum8};
use pm8011_image::{
    AsicRevision, ElfDefect, Error, FLASH_WCS_FLAG_REV1, FLASH_WCS_FLAG_REV2, FLASH_WCS_HEADER_SIZE, FLASH_WCS_MAGIC,
    FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FLASH_WCS_VERSION, FlashWcsInfo, IMAGE_SIZE, KNOWN_WCS, WcsDefect,
    encode_flash_wcs, extract_wcs_from_aap2_elf, known_wcs_name, parse_flash_wcs,
};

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

#[test]
fn flash_wcs_package_encodes_and_validates_byte_for_byte() {
    let wcs = extract_wcs_from_aap2_elf(&aap2::elf()).unwrap();
    let pkg = encode_flash_wcs(&wcs);
    assert_eq!(pkg.len(), FLASH_WCS_PACKAGE_SIZE);
    assert_eq!(&pkg[0x00..0x08], &FLASH_WCS_MAGIC);
    assert_eq!(u16::from_le_bytes(pkg[0x08..0x0a].try_into().unwrap()), FLASH_WCS_VERSION);
    assert_eq!(u16::from_le_bytes(pkg[0x0a..0x0c].try_into().unwrap()), FLASH_WCS_FLAG_REV1 | FLASH_WCS_FLAG_REV2);
    assert_eq!(u32::from_le_bytes(pkg[0x0c..0x10].try_into().unwrap()), FLASH_WCS_HEADER_SIZE as u32);
    let rev1_crc = crc32_ieee(&wcs.rev_b.to_le_bytes());
    let rev2_crc = crc32_ieee(&wcs.rev_c.to_le_bytes());
    assert_eq!(u32::from_le_bytes(pkg[0x10..0x14].try_into().unwrap()), rev1_crc);
    assert_eq!(u32::from_le_bytes(pkg[0x14..0x18].try_into().unwrap()), rev2_crc);
    assert_eq!(&pkg[0x18..0x20], &[0; 8]);
    assert_eq!(&pkg[0x20..0x820], &wcs.rev_b.to_le_bytes());
    assert_eq!(&pkg[0x820..0x1020], &wcs.rev_c.to_le_bytes());

    let mut image = vec![0xff_u8; IMAGE_SIZE];
    assert_eq!(parse_flash_wcs(&image), Ok(None));

    image[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE].copy_from_slice(&pkg);
    assert_eq!(
        parse_flash_wcs(&image),
        Ok(Some(FlashWcsInfo { has_rev1: true, has_rev2: true, rev1_crc32: rev1_crc, rev2_crc32: rev2_crc }))
    );

    // Every corruption vector is rejected.
    let corrupt_cases: [(&str, usize, u8); 6] = [
        ("bad version", 0x08, 2),
        ("unknown flag", 0x0a, 0x04),
        ("bad header_len", 0x0c, 64),
        ("non-zero reserved", 0x18, 1),
        ("corrupted rev1 payload", 0x20 + 17, 0xff),
        ("corrupted rev2 payload", 0x820 + 33, 0xff),
    ];
    for (case, rel, val) in corrupt_cases {
        let mut bad = image.clone();
        bad[FLASH_WCS_OFFSET + rel] ^= val.max(1);
        assert!(matches!(parse_flash_wcs(&bad), Err(Error::BadFlashWcs { .. })), "{case}");
    }

    // Filler table with matching CRC is still rejected by check_words.
    let mut filler = image;
    filler[FLASH_WCS_OFFSET + 0x20..FLASH_WCS_OFFSET + 0x820].fill(0xff);
    let filler_crc = crc32_ieee(&filler[FLASH_WCS_OFFSET + 0x20..FLASH_WCS_OFFSET + 0x820]);
    filler[FLASH_WCS_OFFSET + 0x10..FLASH_WCS_OFFSET + 0x14].copy_from_slice(&filler_crc.to_le_bytes());
    assert!(matches!(parse_flash_wcs(&filler), Err(Error::BadFlashWcs { .. })));

    // Verify ila_image_checksum8 works alongside.
    let _ = ila_image_checksum8(&filler);
}

#[test]
fn known_wcs_digests_match_published_6_64_values_and_require_matching_revision() {
    let hex = |bytes: &[u8; 32]| bytes.iter().map(|b| format!("{b:02x}")).collect::<String>();
    assert_eq!(KNOWN_WCS[0].0, "6.64 rev B");
    assert_eq!(KNOWN_WCS[0].1, AsicRevision::RevB);
    assert_eq!(hex(&KNOWN_WCS[0].2), "0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534");
    assert_eq!(KNOWN_WCS[1].0, "6.64 rev C");
    assert_eq!(KNOWN_WCS[1].1, AsicRevision::RevC);
    assert_eq!(hex(&KNOWN_WCS[1].2), "0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a");

    assert_eq!(known_wcs_name(AsicRevision::RevB, &KNOWN_WCS[0].2), Some("6.64 rev B"));
    assert_eq!(known_wcs_name(AsicRevision::RevC, &KNOWN_WCS[1].2), Some("6.64 rev C"));
    assert_eq!(known_wcs_name(AsicRevision::RevB, &KNOWN_WCS[1].2), None);
    assert_eq!(known_wcs_name(AsicRevision::RevC, &[0; 32]), None);
}
