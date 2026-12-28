//! The modified copies of an image, on a synthetic one.

#![allow(clippy::unwrap_used, reason = "clippy exempts the test functions, but not their helpers")]

use pm8011_image::checksum::{crc32_bzip2, ila_image_checksum8, recalculate_checksum8};
use pm8011_image::{
    ContainerName, CpqLzhContainer, ElfDefect, Error, FIRMWARE_SLOTS, FirmwareImage, HbaImage, IMAGE_SIZE,
    ReplacedContainer, SegmentDefect, SlotUsage, build_hba_image, build_mips_park_elf, patch_ila_bootblock,
    replace_container, verify_checksums, verify_slot_crc,
};

mod common;

/// The offset of the container `HOSTINIT.TMP`; the next one is `0x6000` bytes further.
const HOSTINIT: usize = 0x1c_0000;
const BALANCE: usize = 0x38_ffff;

/// Returns bytes that hardly compress.
fn noise(length: usize) -> Vec<u8> {
    let mut state = 0x2545_f491_u32;
    let mut next = || {
        state = state.wrapping_mul(0x19_660d).wrapping_add(0x3c6e_f35f);
        (state >> 24) as u8
    };
    (0..length).map(|_| next()).collect()
}

/// Returns the length of the container `HOSTINIT.TMP` with the payload.
fn packed_len(payload: &[u8]) -> usize {
    CpqLzhContainer::encode("HOSTINIT.TMP", [0; 5], payload).unwrap().len()
}

fn overflow(slot: &str, needed: usize, capacity: usize) -> Error {
    Error::SlotOverflow { slot: ContainerName::new(slot).unwrap(), needed, capacity }
}

#[test]
fn a_boot_block_replaces_the_whole_ila() {
    let base = common::synthetic_image();
    let image = patch_ila_bootblock(&base, b"boot").unwrap();
    assert_eq!(image[..4], *b"boot");
    assert!(image[4..0x1_0000].iter().all(|byte| *byte == 0xff));
    assert!(image[0x1_0000..] == base[0x1_0000..]);

    let largest = patch_ila_bootblock(&base, &[0x5a; 0x1_0000]).unwrap();
    assert!(largest[..0x1_0000] == [0x5a; 0x1_0000] && largest[0x1_0000..] == base[0x1_0000..]);
}

#[test]
fn a_boot_block_brings_a_wrong_sum_of_the_base_to_zero() {
    let mut base = common::synthetic_image();
    let balance = base[BALANCE];
    base[BALANCE] = balance.wrapping_add(1);
    assert_eq!(patch_ila_bootblock(&base, b"boot").unwrap()[BALANCE], balance);
}

#[test]
fn a_boot_block_or_a_base_of_a_wrong_size_is_refused() {
    let base = common::synthetic_image();
    for actual in [0, 0x1_0001] {
        assert_eq!(patch_ila_bootblock(&base, &vec![0; actual]).err(), Some(Error::BootblockSize { actual }));
    }
    let actual = IMAGE_SIZE - 1;
    assert_eq!(patch_ila_bootblock(&base[1..], b"boot").err(), Some(Error::ImageSize { actual }));
}

#[test]
fn a_replaced_container_changes_only_its_slot_and_the_balance() {
    let base = common::synthetic_image();
    let long = replace_container(&base, "HOSTINIT.TMP", &noise(5000), None).unwrap().image;
    // The second replacement leaves nothing of the longer first one.
    for (case, from, payload) in [("longer", &base, noise(5000)), ("shorter", &long, b"new".to_vec())] {
        let image = replace_container(from, "HOSTINIT.TMP", &payload, None).unwrap().image;
        assert_eq!(ila_image_checksum8(&image), 0, "{case}");
        let parsed = FirmwareImage::parse(&image).unwrap();
        let container = parsed.containers().iter().find(|it| it.offset() == HOSTINIT).unwrap();
        assert_eq!(container.meta()[1..], [0, 0, 0x7b, 0x30], "{case}");
        assert!(container.decompress().unwrap().0 == payload, "{case}");

        let end = HOSTINIT + packed_len(&payload);
        assert!(image[end..HOSTINIT + 0x6000].iter().all(|byte| *byte == 0xff), "{case}");
        assert!(image[..HOSTINIT] == base[..HOSTINIT], "{case}");
        assert!(image[HOSTINIT + 0x6000..BALANCE] == base[HOSTINIT + 0x6000..BALANCE], "{case}");
        assert!(image[BALANCE + 1..] == base[BALANCE + 1..], "{case}");
    }
}

#[test]
fn a_container_before_a_trailer_changes_its_crc_and_nothing_else_there() {
    let base = common::synthetic_image();
    for slot in FIRMWARE_SLOTS.iter().filter(|slot| slot.start != 0x0b_0000) {
        let name = slot.name;
        let ReplacedContainer { image, usage } = replace_container(&base, name, &noise(5000), None).unwrap();
        let crc = verify_slot_crc(&image, slot).unwrap();
        assert_eq!(usage.crc, Some(crc.actual), "{name}");
        assert_eq!(crc.stored, crc.actual, "{name}");
        assert_ne!(crc.stored, verify_slot_crc(&base, slot).unwrap().stored, "{name}");
        assert_eq!(ila_image_checksum8(&image), 0, "{name}");

        let stored = slot.end - 0x208;
        assert!(image[..slot.start] == base[..slot.start], "{name}");
        assert!(image[slot.end - 0x211..stored] == base[slot.end - 0x211..stored], "{name}");
        assert!(image[stored + 4..BALANCE] == base[stored + 4..BALANCE], "{name}");
        assert!(image[BALANCE + 1..] == base[BALANCE + 1..], "{name}");
    }
}

#[test]
fn a_slot_never_takes_the_balance_byte_of_its_trailer() {
    // The balance byte of the synthetic slot looks erased.
    let base = common::synthetic_image();
    let payload = noise(0x1_1000);
    let needed = CpqLzhContainer::encode("aap1.mem", [0; 5], &payload).unwrap().len();
    let result = replace_container(&base, "aap1.mem", &payload, None);
    assert_eq!(result.err(), Some(overflow("aap1.mem", needed, 0xfdef)));
}

#[test]
fn a_slot_with_a_trailer_is_whole_whatever_is_after_the_old_container() {
    let clean = common::synthetic_image();
    let expected = replace_container(&clean, "aap1.mem", &noise(5000), None).unwrap();
    assert_eq!(expected.usage.slot_capacity, 0xfdef);
    // The last of the free bytes, one right after the old container, one of the stream.
    for offset in [0x29_fdee, 0x29_0200, 0x29_0030] {
        let mut base = clean.clone();
        base[offset] ^= 0x55;
        assert!(replace_container(&base, "aap1.mem", &noise(5000), None).as_ref() == Ok(&expected), "{offset:#x}");
    }
}

#[test]
fn the_usage_tells_how_much_of_the_slot_is_free() {
    let base = common::synthetic_image();
    let payload = noise(100);
    let packed_len = packed_len(&payload);
    let usage = replace_container(&base, "HOSTINIT.TMP", &payload, None).unwrap().usage;
    let name = ContainerName::new("HOSTINIT.TMP").unwrap();
    let expected =
        SlotUsage { name, offset: HOSTINIT, unpacked_len: 100, packed_len, slot_capacity: 0x6000, crc: None };
    assert_eq!((usage.free_bytes(), usage), (0x6000 - packed_len, expected));
}

/// Makes the slot of the record shorter, as on another board, with the CRC-32 in its new trailer.
fn shorten_slot(image: &mut [u8], record: usize, start: usize, size: usize) {
    let length = 0x28_1014 + record * 0x18;
    image[length..length + 4].copy_from_slice(&(size as u32).to_be_bytes());
    let crc = crc32_bzip2(&image[start..start + size - 0x210]);
    let stored = start + size - 0x208;
    image[stored..stored + 4].copy_from_slice(&crc.to_be_bytes());
}

#[test]
fn a_slot_is_as_long_as_the_record_of_boot_cfg_says() {
    let mut base = common::synthetic_image();
    shorten_slot(&mut base, 0, 0x29_0000, 0x8000);
    let replaced = replace_container(&base, "aap1.mem", &noise(5000), None).unwrap();
    assert_eq!(replaced.usage.slot_capacity, 0x8000 - 0x211);
    assert_eq!(verify_checksums(&replaced.image), Ok(()));
    assert!(replaced.image[0x29_7def..0x29_7df8] == base[0x29_7def..0x29_7df8]);
    assert!(replaced.image[0x29_7dfc..BALANCE] == base[0x29_7dfc..BALANCE]);
}

#[test]
fn an_overflow_of_a_parked_program_names_its_own_slot() {
    let elf = hba_elf(0x2000);
    for (record, start, slot, vaddr) in
        [(1, 0x20_0000, "aap2.mem", 0x8032_0000), (2, 0x01_0100, "firmware.stp", 0x8080_0000)]
    {
        let mut base = common::synthetic_image();
        shorten_slot(&mut base, record, start, 0x280);
        let needed = CpqLzhContainer::encode(slot, [0; 5], &build_mips_park_elf(vaddr)).unwrap().len();
        assert_eq!(build_hba_image(&base, &elf).err(), Some(overflow(slot, needed, 0x280 - 0x211)));
    }
}

#[test]
fn a_slot_ends_before_the_first_byte_of_something_else() {
    let clean = common::synthetic_image();
    let payload = noise(0x7000);
    let needed = packed_len(&payload);
    // An offset in the slot and the byte to put there; 0xff at 0x5fff changes nothing.
    let cases = [
        ("the next container", 0x5fff, 0xff, None, 0x6000),
        ("an unknown byte", 0x1234, 0, None, 0x1234),
        ("a closer limit", 0x5fff, 0xff, Some(HOSTINIT + 0x800), 0x800),
        ("a limit past the next container", 0x5fff, 0xff, Some(HOSTINIT + 0x6001), 0x6000),
        ("a limit before the container", 0x5fff, 0xff, Some(0), 0),
    ];
    for (case, offset, byte, limit, capacity) in cases {
        let mut base = clean.clone();
        base[HOSTINIT + offset] = byte;
        let result = replace_container(&base, "HOSTINIT.TMP", &payload, limit);
        assert_eq!(result.err(), Some(overflow("HOSTINIT.TMP", needed, capacity)), "{case}");
    }
}

#[test]
fn a_container_may_fill_its_slot_to_the_last_byte() {
    let base = common::synthetic_image();
    let payload = noise(100);
    let needed = packed_len(&payload);
    let replace = |limit| replace_container(&base, "HOSTINIT.TMP", &payload, Some(limit)).err();
    assert_eq!(replace(HOSTINIT + needed), None);
    assert_eq!(replace(HOSTINIT + needed - 1), Some(overflow("HOSTINIT.TMP", needed, needed - 1)));
}

#[test]
fn a_slot_never_takes_the_balance_byte() {
    let mut base = common::synthetic_image();
    let offset = 0x38_f000;
    let container = CpqLzhContainer::encode("last.mem", [0; 5], b"last").unwrap();
    base[offset..offset + container.len()].copy_from_slice(&container);
    // The balance moves to a free byte, so that its own one looks erased.
    base[0x30_0000] = recalculate_checksum8(&mut base).unwrap();
    base[BALANCE] = 0xff;
    assert_eq!(ila_image_checksum8(&base), 0);

    let payload = noise(0x2000);
    let needed = CpqLzhContainer::encode("last.mem", [0; 5], &payload).unwrap().len();
    let result = replace_container(&base, "last.mem", &payload, None);
    assert_eq!(result.err(), Some(overflow("last.mem", needed, 0xfff)));
}

/// Returns a program for AAP1 of the length.
fn hba_elf(length: usize) -> Vec<u8> {
    let mut elf = build_mips_park_elf(0x8018_0000);
    elf.extend(noise(length - elf.len()));
    elf
}

#[test]
fn an_hba_image_differs_from_the_base_in_the_slots_of_three_cores_only() {
    let base = common::synthetic_image();
    let elf = hba_elf(0x4000);
    let HbaImage { image, slots } = build_hba_image(&base, &elf).unwrap();
    assert_eq!(verify_checksums(&image), Ok(()));
    let ranges = slots.each_ref().map(|usage| (usage.name.as_str(), usage.offset, usage.slot_capacity));
    let expected =
        [("aap1.mem", 0x29_0000, 0xfdef), ("aap2.mem", 0x20_0000, 0x3_fdef), ("firmware.stp", 0x01_0100, 0x9_fcef)];
    assert_eq!(ranges, expected);

    let parsed = FirmwareImage::parse(&image).unwrap();
    let programs = [
        ("aap1.mem", elf),
        ("aap2.mem", build_mips_park_elf(0x8032_0000)),
        ("firmware.stp", build_mips_park_elf(0x8080_0000)),
    ];
    for (name, program) in programs {
        let container = parsed.container(&ContainerName::new(name).unwrap()).unwrap();
        assert!(container.decompress().unwrap().0 == program, "{name}");
    }

    let unchanged =
        [0..0x1_0100, 0x0b_0000..0x20_0000, 0x24_0000..0x29_0000, 0x2a_0000..BALANCE, BALANCE + 1..IMAGE_SIZE];
    for range in unchanged {
        assert!(image[range.clone()] == base[range.clone()], "{range:#x?}");
    }
}

#[test]
fn a_program_the_ila_would_refuse_gets_into_no_image() {
    let base = common::synthetic_image();
    let build = |elf: &[u8]| build_hba_image(&base, elf).err();
    assert_eq!(build(b"\x7fELF"), Some(Error::BadElf { defect: ElfDefect::Class }));
    let defect = SegmentDefect::Protected { vaddr: 0x804a_0000, memsz: 16, range: 0x4a_0000..0x4f_0000 };
    assert_eq!(build(&build_mips_park_elf(0x804a_0000)), Some(Error::BadSegment { index: 0, defect }));

    let large = hba_elf(0x2_0000);
    let needed = CpqLzhContainer::encode("aap1.mem", [0; 5], &large).unwrap().len();
    assert_eq!(build(&large), Some(overflow("aap1.mem", needed, 0xfdef)));
}

#[test]
fn an_hba_image_is_not_built_over_a_damaged_slot() {
    let mut base = common::synthetic_image();
    // The slot stays as it is, so nothing would correct its CRC.
    base[0x0b_0000] = 0;
    let crc = verify_slot_crc(&base, &FIRMWARE_SLOTS[1]).unwrap();
    let error = Error::SlotChecksum { slot: "uncompressed IOP", stored: crc.stored, actual: crc.actual };
    assert_eq!(build_hba_image(&base, &hba_elf(0x2000)).err(), Some(error));
}

#[test]
fn a_container_that_cannot_be_replaced_is_named() {
    let mut base = common::synthetic_image();
    let replace = |base: &[u8], name| replace_container(base, name, b"new", None).err().unwrap();
    assert_eq!(replace(&base, "AAP2.MEM").to_string(), "container AAP2.MEM not found in image");
    assert_eq!(replace(&base, "../aap2.mem"), Error::BadContainerName);
    let stored = base[HOSTINIT + 0x14] ^ 1;
    base[HOSTINIT + 0x14] = stored;
    assert_eq!(replace(&base, "HOSTINIT.TMP"), Error::ContainerChecksum { stored, actual: stored ^ 1 });
}
