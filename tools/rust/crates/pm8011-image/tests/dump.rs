//! The dump of the whole flash, made of synthetic images.

use pm8011_image::checksum::recalculate_checksum8;
use pm8011_image::{
    Aap1SlotPlacement, Bank, BankSelector, BankState, BoardModel, Error, FIRMWARE_SLOTS, FLASH_DUMP_SIZE,
    FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FlashDump, HbaBuildOptions, IMAGE_SIZE, build_hba_image_with_options,
    build_mips_park_elf, encode_flash_wcs, extract_wcs_from_aap2_elf, replace_container, verify_checksums,
    verify_slot_crc,
};

#[path = "common/aap2.rs"]
mod aap2;
mod common;
#[path = "common/live.rs"]
mod live;

/// What a bank holds, without the 4 MiB a failed assertion would print.
#[derive(Debug, PartialEq)]
enum Summary {
    Board(BoardModel),
    /// The board, the number of containers and the firmware version at the end of the bank.
    WithoutIla(BoardModel, usize, Option<String>),
    Erased,
    Invalid(Error),
}

fn summaries(dump: &FlashDump<'_>) -> [Summary; 2] {
    dump.banks().each_ref().map(|bank| match bank {
        BankState::Valid(image) => Summary::Board(image.pcie().board_model()),
        BankState::SecondBank(bank) => Summary::WithoutIla(
            bank.boot_cfg().pcie.board_model(),
            bank.containers().len(),
            bank.tail_header().map(|header| header.firmware.clone()),
        ),
        BankState::Erased => Summary::Erased,
        BankState::Invalid(error) => Summary::Invalid(error.clone()),
    })
}

#[test]
fn each_bank_has_a_state_of_its_own() {
    let image = common::synthetic_image();
    let with = |offset: usize, byte: u8| {
        let mut bank = image.clone();
        bank[offset] = byte;
        bank
    };
    let erased = vec![0xff; IMAGE_SIZE];
    let mut erased_with_selector = erased.clone();
    erased_with_selector[0] = 1;
    let mut nearly_erased = erased.clone();
    nearly_erased[1] = 0;
    let p212 = || Summary::Board(BoardModel::P212);
    let no_header = || Summary::Invalid(Error::BadSandman { offset: 0x01_0000 });
    let cases = [
        ("two images", &image, with(0x28_1065, 0x45), [p212(), Summary::Board(BoardModel::P410i)]),
        ("an erased second bank", &image, erased.clone(), [p212(), Summary::Erased]),
        ("an erased second bank with a selector", &image, erased_with_selector.clone(), [p212(), Summary::Erased]),
        ("a second bank with one byte written", &image, nearly_erased, [p212(), no_header()]),
        ("a damaged second bank", &image, with(0x01_0000, 0), [p212(), no_header()]),
        ("an erased first bank", &erased, image.clone(), [Summary::Erased, p212()]),
        ("a first bank with one byte written", &erased_with_selector, image.clone(), [no_header(), p212()]),
    ];
    for (case, first, second, expected) in cases {
        let bytes = [first.as_slice(), &second].concat();
        assert_eq!(summaries(&FlashDump::parse(&bytes).unwrap()), expected, "{case}");
    }
}

#[test]
fn a_bank_without_an_ila_is_known_by_the_sector_of_the_selector() {
    let image = common::synthetic_image();
    let without_ila = |tail: Option<&str>| Summary::WithoutIla(BoardModel::P212, 8, tail.map(str::to_owned));
    let no_header = |offset| Summary::Invalid(Error::BadSandman { offset });
    let header = b"SANDMAN\n\rBB=2.00\n\rFW=6.64\0".as_slice();
    // The selector, then what is written over the bank and where.
    let cases = [
        ("the first bank selected", 1, 0x40_ffff, b"\x55".as_slice(), without_ila(None)),
        ("the second bank selected", 2, 0x40_ffff, b"\x55", without_ila(None)),
        ("the selector of an image written as a whole", 0, 0x40_ffff, b"\x55", without_ila(None)),
        ("an erased selector", 0xff, 0x40_ffff, b"\x55", without_ila(None)),
        ("an erased sector", 0xff, 0x40_ffff, b"\xff", without_ila(None)),
        ("another balance of the sector", 2, 0x40_ffff, b"\x00", without_ila(None)),
        ("a header at the end", 1, 0x7f_0000, header, without_ila(Some("6.64"))),
        ("something else at the end", 1, 0x7f_0000, b"SANDMAN", without_ila(None)),
        ("a container past the firmware", 1, 0x79_0000, b"CPQ_LZHx", without_ila(None)),
        ("a damaged firmware", 1, 0x41_0000, b"\x00", no_header(0x01_0000)),
        // Without the sector the bank is a full image, which has a second header.
        ("another selector", 3, 0x40_ffff, b"\x55", no_header(0x3f_0000)),
        ("the first byte after the selector", 2, 0x40_0001, b"\xfe", no_header(0x3f_0000)),
        ("the last byte before the balance", 2, 0x40_fffe, b"\xfe", no_header(0x3f_0000)),
    ];
    for (case, selector, offset, patch, expected) in cases {
        let mut bytes = live::dump(&image, &image, selector);
        bytes[offset..offset + patch.len()].copy_from_slice(patch);
        let expected = [Summary::Board(BoardModel::P212), expected];
        assert_eq!(summaries(&FlashDump::parse(&bytes).unwrap()), expected, "{case}");
    }

    let mut bytes = image.repeat(2);
    // The first entry of `cinfo` in a full image with a selector.
    (bytes[0x40_0000], bytes[0x40_ea27]) = (2, 0);
    let expected = [Summary::Board(BoardModel::P212), Summary::Invalid(Error::BadCinfo { index: 0 })];
    assert_eq!(summaries(&FlashDump::parse(&bytes).unwrap()), expected, "a damaged full image");

    bytes[0x40_0001..].fill(0xff);
    bytes[0x40_ffff] = 0x55;
    let expected = [Summary::Board(BoardModel::P212), Summary::Erased];
    assert_eq!(summaries(&FlashDump::parse(&bytes).unwrap()), expected, "only the sector of the selector");
}

#[test]
fn an_extracted_second_bank_is_an_image_with_the_ila_of_the_first() {
    let mut first = common::synthetic_image();
    first[0] = 0x42;
    let mut image = replace_container(&common::synthetic_image(), "aap1.mem", b"\x7fELF mine", None).unwrap().image;
    image[0] = 0x42;
    let mut dump = live::dump(&first, &image, 1);
    // A byte outside the checksums, which the image keeps.
    (dump[0x7a_0000], image[0x3a_0000]) = (7, 7);
    let extracted = FlashDump::extract_bank(&dump, Bank::Second).unwrap();
    assert!(extracted.is_tail_header_copied && extracted.bytes == image);

    let header = b"SANDMAN\n\rBB=2.00\n\rFW=6.64\0";
    dump[0x7f_0000..0x7f_0000 + header.len()].copy_from_slice(header);
    image[0x3f_0000..0x3f_0000 + header.len()].copy_from_slice(header);
    let extracted = FlashDump::extract_bank(&dump, Bank::Second).unwrap();
    assert!(!extracted.is_tail_header_copied && extracted.bytes == image);

    let extracted = FlashDump::extract_bank(&dump, Bank::First).unwrap();
    assert!(!extracted.is_tail_header_copied && extracted.bytes == first);
}

#[test]
fn a_second_bank_may_have_the_aap_slots_exchanged_beside_the_stock_first_one() {
    let first = common::synthetic_image();
    let options = HbaBuildOptions { aap1_slot: Aap1SlotPlacement::PreferWide, ..HbaBuildOptions::default() };
    let second = build_hba_image_with_options(&first, &build_mips_park_elf(0x8018_0000), options).unwrap().image;
    let bytes = live::dump(&first, &second, 2);
    let expected = [Summary::Board(BoardModel::P212), Summary::WithoutIla(BoardModel::P212, 8, None)];
    assert_eq!(summaries(&FlashDump::parse(&bytes).unwrap()), expected);

    let extracted = FlashDump::extract_bank(&bytes, Bank::Second).unwrap().bytes;
    assert!(extracted == second);
    assert_eq!(verify_checksums(&extracted), Ok(()));
}

#[test]
fn a_bank_that_is_not_intact_is_not_extracted() {
    let image = common::synthetic_image();
    let good = live::dump(&image, &image, 1);
    let with = |offset: usize, byte: u8| {
        let mut dump = good.clone();
        dump[offset] = byte;
        dump
    };
    // A byte of the uncompressed IOP under a correct sum of the whole image.
    let mut damaged_slot = image.clone();
    damaged_slot[0x0b_0000] = 0;
    recalculate_checksum8(&mut damaged_slot).unwrap();
    let crc = verify_slot_crc(&damaged_slot, &FIRMWARE_SLOTS[1]).unwrap();
    let slot_error = Error::SlotChecksum { slot: "uncompressed IOP", stored: crc.stored, actual: crc.actual };
    let erased = live::dump(&image, &vec![0xff; IMAGE_SIZE], 1);
    let cases = [
        ("the sum of the second bank", with(0x70_0000, 0), Bank::Second, Error::ImageChecksum { actual: 1 }),
        ("the sum of the first bank", with(0x30_0000, 0), Bank::First, Error::ImageChecksum { actual: 1 }),
        ("a slot", live::dump(&image, &damaged_slot, 1), Bank::Second, slot_error),
        ("an erased bank", erased, Bank::Second, Error::ErasedBank),
        ("a header", with(0x41_0000, 0), Bank::Second, Error::BadSandman { offset: 0x01_0000 }),
        ("bytes at the end of the bank", with(0x7f_0000, 0), Bank::Second, Error::BadSandman { offset: 0x3f_0000 }),
        ("the ILA of the first bank", with(0xea27, 0), Bank::Second, Error::BadCinfo { index: 0 }),
        ("the size", good[1..].to_vec(), Bank::First, Error::DumpSize { actual: FLASH_DUMP_SIZE - 1 }),
    ];
    for (case, dump, bank, error) in cases {
        assert_eq!(FlashDump::extract_bank(&dump, bank).err(), Some(error), "{case}");
    }
}

#[test]
fn the_selector_is_the_first_byte_of_the_second_bank() {
    let mut bytes = vec![0xff; FLASH_DUMP_SIZE];
    let cases = [
        (0, BankSelector::Other(0), true),
        (1, BankSelector::First, false),
        (2, BankSelector::Second, false),
        (3, BankSelector::Other(3), false),
        (0xff, BankSelector::Other(0xff), true),
    ];
    for (byte, selector, is_unset) in cases {
        bytes[0x40_0000] = byte;
        let found = FlashDump::parse(&bytes).unwrap().selector();
        assert_eq!((found, found.is_unset()), (selector, is_unset));
    }
}

#[test]
fn a_dump_of_another_size_is_refused() {
    let bytes = vec![0xff; FLASH_DUMP_SIZE + 1];
    for actual in [0, IMAGE_SIZE, FLASH_DUMP_SIZE - 1, FLASH_DUMP_SIZE + 1] {
        assert_eq!(FlashDump::parse(&bytes[..actual]).err(), Some(Error::DumpSize { actual }));
    }
}

#[test]
fn second_bank_exposes_flash_wcs_when_present() {
    let first = common::synthetic_image();
    let mut second = first.clone();
    let wcs = extract_wcs_from_aap2_elf(&aap2::elf()).unwrap();
    let pkg = encode_flash_wcs(&wcs);
    second[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE].copy_from_slice(&pkg);
    recalculate_checksum8(&mut second).unwrap();
    let dump_bytes = live::dump(&first, &second, 2);
    let dump = FlashDump::parse(&dump_bytes).unwrap();
    let [BankState::Valid(b1), BankState::SecondBank(b2)] = dump.banks() else {
        panic!("expected valid bank 1 and second-bank bank 2");
    };
    assert_eq!(b1.flash_wcs, None);
    assert!(b2.flash_wcs.is_some_and(|info| info.has_rev1 && info.has_rev2));
}
