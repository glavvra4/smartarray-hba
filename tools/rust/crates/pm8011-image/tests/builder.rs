//! The modified copies of an image, on a synthetic one.

#![allow(clippy::unwrap_used, reason = "clippy exempts the test functions, but not their helpers")]

use pm8011_image::checksum::{crc32_bzip2, crc32_ieee, ila_image_checksum8, recalculate_checksum8};
use pm8011_image::{
    Aap1SlotPlacement, AsicRevision, CodeType, ContainerName, CpqLzhContainer, EfiMachine, ElfDefect, Error,
    FIRMWARE_SLOTS, FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FirmwareImage, FlashWcsInfo, HbaBuildOptions, HbaImage,
    IMAGE_SIZE, IlaCore, OPTION_ROM_MAX_SIZE, PciClass, ReplacedContainer, SegmentDefect, SlotLayout, SlotUsage,
    UnpackBuffer, build_hba_image, build_hba_image_with_options, build_mips_park_elf, build_option_rom_chain,
    patch_ila_bootblock, replace_container, verify_checksums, verify_slot_crc,
};

#[path = "common/aap2.rs"]
mod aap2;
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

/// Returns a program for AAP1 of the length that packs well.
fn sparse_elf(length: usize) -> Vec<u8> {
    let mut elf = build_mips_park_elf(0x8018_0000);
    elf.resize(length, 0);
    elf
}

/// Returns the length of the container `aap1.mem` with the program.
fn packed_program(elf: &[u8]) -> usize {
    CpqLzhContainer::encode("aap1.mem", [0; 5], elf).unwrap().len()
}

/// Returns the buffer of the length at the address of the stock `boot_cfg`.
fn unpack_buffer(size: u32) -> UnpackBuffer {
    UnpackBuffer { addr: 0x804a_0000, size }
}

/// Returns the name, the offset and the capacity of every slot of the image.
fn slot_ranges(built: &HbaImage) -> [(&str, usize, usize); 3] {
    built.slots.each_ref().map(|usage| (usage.name.as_str(), usage.offset, usage.slot_capacity))
}

#[test]
fn an_hba_image_differs_from_the_base_in_the_slots_of_three_cores_only() {
    let base = common::synthetic_image();
    let elf = hba_elf(0x4000);
    let built = build_hba_image(&base, &elf).unwrap();
    assert_eq!((built.swapped_with, built.flash_wcs), (None, None));
    assert_eq!((built.aap1_unpack_buffer, built.is_aap1_unpack_expanded), (unpack_buffer(0x5_0000), false));
    assert_eq!(verify_checksums(&built.image), Ok(()));
    let expected =
        [("aap1.mem", 0x29_0000, 0xfdef), ("aap2.mem", 0x20_0000, 0x3_fdef), ("firmware.stp", 0x01_0100, 0x9_fcef)];
    assert_eq!(slot_ranges(&built), expected);
    let image = built.image;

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
}

#[test]
fn an_overflow_tells_the_longest_slot_the_placement_allows() {
    let base = common::synthetic_image();
    // Each program is too long for the slots of its placement only; the last two would also fit the unpack buffer.
    let (short, medium, long) = (hba_elf(0x2_0000), hba_elf(0x4_8000), hba_elf(0xa_8000));
    let cases = [
        (Aap1SlotPlacement::KeepBase, &short, 0xfdef),
        (Aap1SlotPlacement::PreferWide, &medium, 0x3_fdef),
        (Aap1SlotPlacement::Auto, &long, 0x9_fcef),
        (Aap1SlotPlacement::PreferMax, &long, 0x9_fcef),
    ];
    for (placement, elf, capacity) in cases {
        let error = build_with(&base, elf, placement).err();
        assert_eq!(error, Some(overflow("aap1.mem", packed_program(elf), capacity)), "{placement:?}");
    }
}

/// Builds an image with the program in the slot of the policy.
fn build_with(base: &[u8], elf: &[u8], aap1_slot: Aap1SlotPlacement) -> Result<HbaImage, Error> {
    build_hba_image_with_options(base, elf, HbaBuildOptions { aap1_slot, ..HbaBuildOptions::default() })
}

#[test]
fn a_program_is_checked_against_the_unpack_buffer_of_the_base() {
    let mut base = common::synthetic_image();
    base[0x28_1000..0x28_1008].copy_from_slice(b"\x81\x00\x00\x00\x00\x00\x20\x00");
    recalculate_checksum8(&mut base).unwrap();
    let error = build_hba_image(&base, &hba_elf(0x2001)).err();
    assert_eq!(error, Some(Error::ElfTooLarge { size: 0x2001, capacity: 0x2000 }));
    let defect = SegmentDefect::Protected { vaddr: 0x8100_0000, memsz: 16, range: 0x0100_0000..0x0100_2000 };
    let error = build_hba_image(&base, &build_mips_park_elf(0x8100_0000)).err();
    assert_eq!(error, Some(Error::BadSegment { index: 0, defect }));
}

#[test]
fn a_program_takes_the_slot_of_aap2_when_it_must_or_is_told_to() {
    let base = common::synthetic_image();
    let cases = [
        ("too long for its own slot", Aap1SlotPlacement::Auto, hba_elf(0x2_0000)),
        ("short", Aap1SlotPlacement::PreferWide, hba_elf(0x2000)),
    ];
    for (case, placement, elf) in cases {
        let built = build_with(&base, &elf, placement).unwrap();
        assert_eq!(built.swapped_with, Some(IlaCore::Aap2), "{case}");
        let expected =
            [("aap1.mem", 0x20_0000, 0x3_fdef), ("aap2.mem", 0x29_0000, 0xfdef), ("firmware.stp", 0x01_0100, 0x9_fcef)];
        assert_eq!(slot_ranges(&built), expected, "{case}");
        let image = built.image;
        assert_eq!(verify_checksums(&image), Ok(()), "{case}");
        assert_eq!(SlotLayout::of_image(&image).verify_boot_cfg(), Ok(()), "{case}");

        let parsed = FirmwareImage::parse(&image).unwrap();
        for (name, offset, program) in
            [("aap1.mem", 0x20_0000, elf), ("aap2.mem", 0x29_0000, build_mips_park_elf(0x8032_0000))]
        {
            let container = parsed.container(&ContainerName::new(name).unwrap()).unwrap();
            assert!(container.offset() == offset && container.decompress().unwrap().0 == program, "{case}: {name}");
            assert_eq!(container.meta()[1..], [0, 0, 0x7b, 0x30], "{case}: {name}");
        }

        // The two records are exchanged whole.
        assert!(image[0x28_1010..0x28_1028] == base[0x28_1028..0x28_1040], "{case}");
        assert!(image[0x28_1028..0x28_1040] == base[0x28_1010..0x28_1028], "{case}");
        // The ILA, the programs of the ZMR mode, the rest of `boot_cfg` and the trailers, their CRC-32 aside.
        let unchanged = [
            0..0x1_0100,
            0x0b_0000..0x20_0000,
            0x23_fdef..0x23_fdf8,
            0x23_fdfc..0x28_1010,
            0x28_1040..0x29_0000,
            0x29_fdef..0x29_fdf8,
            0x29_fdfc..BALANCE,
            BALANCE + 1..IMAGE_SIZE,
        ];
        for range in unchanged {
            assert!(image[range.clone()] == base[range.clone()], "{case}: {range:#x?}");
        }
    }
}

#[test]
fn a_program_takes_the_slot_of_the_iop_when_it_must_or_is_told_to() {
    let base = common::synthetic_image();
    let cases = [
        ("too long for the slot of aap2.mem", Aap1SlotPlacement::Auto, hba_elf(0x4_8000)),
        ("short", Aap1SlotPlacement::PreferMax, hba_elf(0x2000)),
    ];
    for (case, placement, elf) in cases {
        let built = build_with(&base, &elf, placement).unwrap();
        assert_eq!((built.swapped_with, built.is_aap1_unpack_expanded), (Some(IlaCore::Iop), false), "{case}");
        let expected =
            [("aap1.mem", 0x01_0100, 0x9_fcef), ("aap2.mem", 0x20_0000, 0x3_fdef), ("firmware.stp", 0x29_0000, 0xfdef)];
        assert_eq!(slot_ranges(&built), expected, "{case}");
        let image = built.image;
        assert_eq!(verify_checksums(&image), Ok(()), "{case}");

        let parsed = FirmwareImage::parse(&image).unwrap();
        for (name, offset, program) in
            [("aap1.mem", 0x01_0100, elf), ("firmware.stp", 0x29_0000, build_mips_park_elf(0x8080_0000))]
        {
            let container = parsed.container(&ContainerName::new(name).unwrap()).unwrap();
            assert!(container.offset() == offset && container.decompress().unwrap().0 == program, "{case}: {name}");
        }
        // The records of AAP1 and of the IOP are exchanged whole; the ones before and between them stay.
        assert!(image[0x28_1010..0x28_1028] == base[0x28_1040..0x28_1058], "{case}");
        assert!(image[0x28_1040..0x28_1058] == base[0x28_1010..0x28_1028], "{case}");
        for range in [0..0x1_0100, 0x0b_0000..0x20_0000, 0x24_0000..0x28_1010, 0x28_1028..0x28_1040] {
            assert!(image[range.clone()] == base[range.clone()], "{case}: {range:#x?}");
        }
    }
}

#[test]
fn auto_leaves_the_slot_of_the_base_only_when_the_container_is_longer() {
    let base = common::synthetic_image();
    let elf = hba_elf(0x1_1000);
    let needed = packed_program(&elf);
    for (size, expected) in [(needed + 0x211, None), (needed + 0x210, Some(IlaCore::Aap2))] {
        let mut base = base.clone();
        base[0x28_1014..0x28_1018].copy_from_slice(&(size as u32).to_be_bytes());
        // A longer slot of AAP1 takes the place of `aap1_zmr.mem`.
        let crc = crc32_bzip2(&base[0x29_0000..0x29_0000 + size - 0x210]);
        base[0x29_0000 + size - 0x208..0x29_0000 + size - 0x204].copy_from_slice(&crc.to_be_bytes());
        let built = build_with(&base, &elf, Aap1SlotPlacement::Auto).unwrap();
        assert_eq!(built.swapped_with, expected, "{size:#x}");
    }
}

#[test]
fn a_program_longer_than_the_unpack_buffer_extends_it_unless_the_base_is_kept() {
    let base = common::synthetic_image();
    let stock = unpack_buffer(0x5_0000);
    let expanded = unpack_buffer(0x16_0000);
    for (length, buffer) in [(0x5_0000, stock), (0x5_0001, expanded), (350 << 10, expanded), (0x16_0000, expanded)] {
        let elf = sparse_elf(length);
        let built = build_with(&base, &elf, Aap1SlotPlacement::Auto).unwrap();
        let is_expanded = buffer == expanded;
        assert_eq!((built.aap1_unpack_buffer, built.is_aap1_unpack_expanded), (buffer, is_expanded), "{length:#x}");
        assert_eq!(verify_checksums(&built.image), Ok(()), "{length:#x}");
        let parsed = FirmwareImage::parse(&built.image).unwrap();
        assert_eq!(parsed.boot_cfg().unpack_buffers, [buffer, expanded], "{length:#x}");
    }
    let too_large = |size, capacity| Some(Error::ElfTooLarge { size, capacity });
    let build = |length, placement| build_with(&base, &sparse_elf(length), placement).err();
    assert_eq!(build(0x5_0001, Aap1SlotPlacement::KeepBase), too_large(0x5_0001, 0x5_0000));
    assert_eq!(build(0x16_0001, Aap1SlotPlacement::Auto), too_large(0x16_0001, 0x16_0000));

    // The longer buffer closes more memory to the segments.
    let mut elf = build_mips_park_elf(0x8050_0000);
    assert_eq!(build_with(&base, &elf, Aap1SlotPlacement::Auto).err(), None);
    elf.resize(0x5_0001, 0);
    let defect = SegmentDefect::Protected { vaddr: 0x8050_0000, memsz: 16, range: 0x4a_0000..0x60_0000 };
    let error = build_with(&base, &elf, Aap1SlotPlacement::Auto).err();
    assert_eq!(error, Some(Error::BadSegment { index: 0, defect }));
}

#[test]
fn a_changed_image_is_a_base_like_any_other() {
    let base = replace_container(&common::synthetic_image(), "aap2.mem", &aap2::elf(), None).unwrap().image;
    let build = |base: &[u8], elf: &[u8], aap1_slot| {
        let options =
            HbaBuildOptions { embed_wcs: true, allow_unknown_wcs: true, aap1_slot, ..HbaBuildOptions::default() };
        build_hba_image_with_options(base, elf, options).unwrap()
    };
    let (auto, keep) = (Aap1SlotPlacement::Auto, Aap1SlotPlacement::KeepBase);
    let (wide, max) = (Aap1SlotPlacement::PreferWide, Aap1SlotPlacement::PreferMax);
    // With the longer buffer the program is above the 320 KiB of the stock one.
    let cases = [
        (wide, hba_elf(0x2000), IlaCore::Aap2, false, vec![auto, keep, wide]),
        (max, hba_elf(0x2000), IlaCore::Iop, false, vec![auto, keep, wide, max]),
        (auto, hba_elf(0x5_8000), IlaCore::Iop, true, vec![auto, keep, wide, max]),
    ];
    for (placement, elf, other, is_expanded, again) in cases {
        let first = build(&base, &elf, placement);
        assert_eq!((first.swapped_with, first.is_aap1_unpack_expanded), (Some(other), is_expanded), "{placement:?}");
        assert!(first.flash_wcs.is_some(), "{placement:?}");
        for next in again {
            let second = build(&first.image, &elf, next);
            assert_eq!((second.swapped_with, second.is_aap1_unpack_expanded), (None, false), "{placement:?} {next:?}");
            assert_eq!(second.aap1_unpack_buffer, first.aap1_unpack_buffer, "{placement:?} {next:?}");
            assert!(second.image == first.image, "{placement:?} {next:?}");
        }
    }
}

#[test]
fn a_damaged_swapped_slot_is_named_by_its_program() {
    let elf = hba_elf(0x2000);
    let build = |base: &[u8], placement| build_with(base, &elf, placement).unwrap().image;
    let base = common::synthetic_image();
    let wide = build(&base, Aap1SlotPlacement::PreferWide);
    let max = build(&base, Aap1SlotPlacement::PreferMax);
    // The second exchange leaves no program in its slot of the P212.
    let twice = build(&wide, Aap1SlotPlacement::PreferMax);
    let cases = [
        (&wide, "aap1.mem", 0x20_0100),
        (&wide, "aap2.mem", 0x29_0080),
        (&max, "aap1.mem", 0x01_0100),
        (&max, "firmware.stp", 0x29_0080),
        (&twice, "aap1.mem", 0x01_0100),
        (&twice, "aap2.mem", 0x29_0000),
        (&twice, "firmware.stp", 0x20_0000),
        (&twice, "firmware.stp", 0x20_0080),
    ];
    for (good, name, offset) in cases {
        assert_eq!(verify_checksums(good), Ok(()), "{name} {offset:#x}");
        let mut image = good.clone();
        image[offset] ^= 1;
        recalculate_checksum8(&mut image).unwrap();
        let layout = SlotLayout::of_image(&image);
        assert_eq!(layout.verify_boot_cfg(), Ok(()), "{name} {offset:#x}");
        let slot = layout.slots().iter().find(|slot| (slot.start..slot.end).contains(&offset)).unwrap();
        let crc = verify_slot_crc(&image, slot).unwrap();
        let error = Error::SlotChecksum { slot: name, stored: crc.stored, actual: crc.actual };
        assert_eq!(verify_checksums(&image), Err(error), "{offset:#x}");
    }
}

#[test]
fn slots_are_exchanged_whatever_the_old_aap1_slot_holds() {
    let good = common::synthetic_image();
    let mut damaged = good.clone();
    damaged[0x29_0000..0x29_0100].fill(0xff);
    let [expected, image] =
        [&good, &damaged].map(|base| build_with(base, &hba_elf(0x2000), Aap1SlotPlacement::PreferWide).unwrap().image);
    assert!(image == expected);
}

#[test]
fn a_slot_too_short_for_a_parked_program_is_not_exchanged() {
    let mut base = common::synthetic_image();
    shorten_slot(&mut base, 0, 0x29_0000, 0x220);
    for (placement, slot, vaddr) in [
        (Aap1SlotPlacement::PreferWide, "aap2.mem", 0x8032_0000),
        (Aap1SlotPlacement::PreferMax, "firmware.stp", 0x8080_0000),
    ] {
        let needed = CpqLzhContainer::encode(slot, [0; 5], &build_mips_park_elf(vaddr)).unwrap().len();
        let error = build_with(&base, &hba_elf(0x2000), placement).err();
        assert_eq!(error, Some(overflow(slot, needed, 0x220 - 0x211)), "{placement:?}");
    }
}

#[test]
fn an_image_with_a_bad_slot_table_is_not_built() {
    let mut base = common::synthetic_image();
    base[0x28_1011] = 0x2c;
    let error = Error::SlotTable { slot: "aap1.mem", flash_addr: 0xb82c_0000, size: 0x1_0000 };
    for placement in [Aap1SlotPlacement::KeepBase, Aap1SlotPlacement::PreferWide] {
        let result = build_with(&base, &hba_elf(0x2000), placement).err();
        assert_eq!(result, Some(error.clone()), "{placement:?}");
    }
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

fn sample_efi_pe_x64() -> Vec<u8> {
    let mut pe = vec![0_u8; 512];
    pe[0..2].copy_from_slice(b"MZ");
    pe[0x3c..0x40].copy_from_slice(&0x80_u32.to_le_bytes());
    pe[0x80..0x84].copy_from_slice(b"PE\0\0");
    pe[0x84..0x86].copy_from_slice(&0x8664_u16.to_le_bytes());
    pe[0x84 + 16..0x84 + 18].copy_from_slice(&0x70_u16.to_le_bytes());
    pe[0x98..0x9a].copy_from_slice(&0x020b_u16.to_le_bytes());
    pe[0x98 + 0x44..0x98 + 0x46].copy_from_slice(&11_u16.to_le_bytes());
    pe
}

#[test]
fn hba_image_builder_embeds_flash_wcs_and_option_rom() {
    let aap2_elf = aap2::elf();
    let mut base = replace_container(&common::synthetic_image(), "aap2.mem", &aap2_elf, None).unwrap().image;
    // Put a sentinel byte at 0x37ffff (sector marker) to verify it stays untouched.
    base[0x37_ffff] = 0x5a;
    recalculate_checksum8(&mut base).unwrap();

    let hba = hba_elf(0x2000);
    let rom = build_option_rom_chain(None, Some(&sample_efi_pe_x64()), 0x103c, 0x323a, None).unwrap();

    // Unknown (synthetic, non-6.64) WCS is rejected unless allow_unknown_wcs is explicitly set.
    assert!(matches!(
        build_hba_image_with_options(
            &base,
            &hba,
            HbaBuildOptions { embed_wcs: true, option_rom: Some(&rom), ..HbaBuildOptions::default() }
        ),
        Err(Error::UnknownWcs { revision: AsicRevision::RevB, .. })
    ));

    let built = build_hba_image_with_options(
        &base,
        &hba,
        HbaBuildOptions {
            embed_wcs: true,
            allow_unknown_wcs: true,
            option_rom: Some(&rom),
            ..HbaBuildOptions::default()
        },
    )
    .unwrap();

    let expected_wcs = FlashWcsInfo {
        has_rev1: true,
        has_rev2: true,
        rev1_crc32: crc32_ieee(&aap2_elf[0x200..0xa00]),
        rev2_crc32: crc32_ieee(&aap2_elf[0xa00..0x1200]),
    };
    assert_eq!(built.flash_wcs, Some(expected_wcs));
    assert_eq!(verify_checksums(&built.image), Ok(()));
    assert_eq!(built.image[0x37_ffff], 0x5a, "0x37ff00..0x380000 must stay untouched");
    assert!(built.image[0x34_0000 + rom.len()..0x37_ff00].iter().all(|b| *b == 0xff));

    let parsed = FirmwareImage::parse(&built.image).unwrap();
    assert_eq!(parsed.flash_wcs, Some(expected_wcs));
    assert_eq!(parsed.option_rom().len(), 1);
    assert_eq!(parsed.option_rom()[0].code_type, CodeType::Efi);
    assert_eq!(parsed.option_rom()[0].efi_machine, Some(EfiMachine::X64));
    assert_eq!(parsed.option_rom()[0].pci_class(), Some(PciClass::Sas));
    // boot_cfg + 0x10da is automatically synced to match the embedded SAS Option ROM, preserving revision byte 0x76.
    assert_eq!(parsed.pcie().class_rev, 0x0107_0076);

    // Rebuilding from an already-built HBA image (where aap2.mem is the park stub) reuses the validated PM8011WC.
    assert!(matches!(
        build_hba_image_with_options(
            &built.image,
            &hba,
            HbaBuildOptions { embed_wcs: true, allow_unknown_wcs: false, ..HbaBuildOptions::default() }
        ),
        Err(Error::UnknownWcs { revision: AsicRevision::RevB, .. })
    ));
    let rebuilt = build_hba_image_with_options(
        &built.image,
        &hba,
        HbaBuildOptions { embed_wcs: true, allow_unknown_wcs: true, ..HbaBuildOptions::default() },
    )
    .unwrap();
    assert_eq!(rebuilt.flash_wcs, Some(expected_wcs));
    assert_eq!(
        rebuilt.image[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE],
        built.image[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE]
    );
    assert_eq!(verify_checksums(&rebuilt.image), Ok(()));

    // Non-erased non-PM8011WC region at 0x300000 is refused when embed_wcs is true.
    let mut occupied = base.clone();
    occupied[FLASH_WCS_OFFSET + 100] = 0x42;
    recalculate_checksum8(&mut occupied).unwrap();
    assert!(matches!(
        build_hba_image_with_options(
            &occupied,
            &hba,
            HbaBuildOptions { embed_wcs: true, allow_unknown_wcs: true, ..HbaBuildOptions::default() }
        ),
        Err(Error::BadFlashWcs { .. })
    ));

    // Safe overwrite of an existing valid PM8011WC package succeeds when aap2.mem still has WCS.
    let mut base_with_wcs = base;
    base_with_wcs[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE]
        .copy_from_slice(&built.image[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE]);
    recalculate_checksum8(&mut base_with_wcs).unwrap();
    assert!(
        build_hba_image_with_options(
            &base_with_wcs,
            &hba,
            HbaBuildOptions { embed_wcs: true, allow_unknown_wcs: true, ..HbaBuildOptions::default() }
        )
        .is_ok()
    );

    // Oversized Option ROM is refused.
    let mut big_rom = vec![0_u8; OPTION_ROM_MAX_SIZE + 256];
    big_rom[0..2].copy_from_slice(&[0x55, 0xaa]);
    big_rom[0x18..0x1a].copy_from_slice(&0x1c_u16.to_le_bytes());
    big_rom[0x1c..0x20].copy_from_slice(b"PCIR");
    let blocks = (big_rom.len() / 512) as u16;
    big_rom[0x2c..0x2e].copy_from_slice(&blocks.to_le_bytes());
    big_rom[0x31] = 0x80;
    assert!(matches!(
        build_hba_image_with_options(
            &base_with_wcs,
            &hba,
            HbaBuildOptions { option_rom: Some(&big_rom), ..HbaBuildOptions::default() }
        ),
        Err(Error::OptionRomTooLarge { .. })
    ));
}

#[test]
fn hba_image_builder_patches_and_validates_pci_class_against_option_rom() {
    let base = common::synthetic_image();
    let hba = hba_elf(0x2000);
    let sas_rom =
        build_option_rom_chain(None, Some(&sample_efi_pe_x64()), 0x103c, 0x323a, Some(PciClass::Sas)).unwrap();
    let raid_rom =
        build_option_rom_chain(None, Some(&sample_efi_pe_x64()), 0x103c, 0x323a, Some(PciClass::Raid)).unwrap();

    // Explicit pci_class without option_rom patches boot_cfg + 0x10da and preserves revision byte 0x76.
    let patched = build_hba_image_with_options(
        &base,
        &hba,
        HbaBuildOptions { pci_class: Some(PciClass::Sas), ..HbaBuildOptions::default() },
    )
    .unwrap();
    assert_eq!(verify_checksums(&patched.image), Ok(()));
    assert_eq!(FirmwareImage::parse(&patched.image).unwrap().pcie().class_rev, 0x0107_0076);

    // Matching pci_class + option_rom succeeds.
    let matched = build_hba_image_with_options(
        &base,
        &hba,
        HbaBuildOptions { option_rom: Some(&raid_rom), pci_class: Some(PciClass::Raid), ..HbaBuildOptions::default() },
    )
    .unwrap();
    assert_eq!(FirmwareImage::parse(&matched.image).unwrap().pcie().class_rev, 0x0104_0076);

    // Mismatched pci_class vs option_rom PCIR class is refused.
    assert!(matches!(
        build_hba_image_with_options(
            &base,
            &hba,
            HbaBuildOptions {
                option_rom: Some(&sas_rom),
                pci_class: Some(PciClass::Raid),
                ..HbaBuildOptions::default()
            },
        ),
        Err(Error::BadOptionRomInput { .. })
    ));
    assert!(matches!(
        build_hba_image_with_options(
            &base,
            &hba,
            HbaBuildOptions {
                option_rom: Some(&raid_rom),
                pci_class: Some(PciClass::Sas),
                ..HbaBuildOptions::default()
            },
        ),
        Err(Error::BadOptionRomInput { .. })
    ));
}
