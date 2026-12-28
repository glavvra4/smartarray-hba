//! The map of the flash image, on a synthetic one.

use pm8011_image::{
    BootCfgSlot, ByteOrder, CldKind, CldTable, CodeType, Error, FirmwareImage, IMAGE_SIZE, InboundAtuWindow,
    Initstring, InitstringDefect, MAX_UNPACKED_SIZE, OptionRomImage, OutboundAtuWindow, PcieConfig, SandmanHeader,
};

mod common;

#[test]
fn every_structure_of_an_image_is_parsed() {
    let bytes = common::synthetic_image();
    let image = FirmwareImage::parse(&bytes).unwrap();

    let sandman = |offset| SandmanHeader { offset, boot_block: "2.00".to_owned(), firmware: "6.63".to_owned() };
    assert_eq!(image.sandman(), &[sandman(0x01_0000), sandman(0x3f_0000)]);
    let outbound = |axi_addr, pci_addr, mask, attr| OutboundAtuWindow { axi_addr, pci_addr, mask, attr };
    let inbound = |axi_addr, mask| InboundAtuWindow { axi_addr, mask };
    let pcie = PcieConfig {
        default_msix_vector: 3,
        cfg_table_bar_offset: 0x18,
        device_id: 0x323a,
        vendor_id: 0x103c,
        subsys_device: 0x3241,
        subsys_vendor: 0x103c,
        outbound_atu: [
            outbound(0x0102_0304_0506_0708, 0x2122_2324_2526_2728, 0x4142_4344_4546_4748, 0x6162_6364),
            outbound(0x090a_0b0c_0d0e_0f10, 0x292a_2b2c_2d2e_2f30, 0x494a_4b4c_4d4e_4f50, 0x6566_6768),
            outbound(0x1112_1314_1516_1718, 0x3132_3334_3536_3738, 0x5152_5354_5556_5758, 0x696a_6b6c),
            outbound(0x191a_1b1c_1d1e_1f20, 0x393a_3b3c_3d3e_3f40, 0x595a_5b5c_5d5e_5f60, 0x6d6e_6f70),
        ],
        flags: 0x71,
        caps_bitmap: 0x72,
        class_rev: 0x7374_7576,
        exp_rom_atu: inbound(0x7c_7d7e_7f80, 0x8182_8384),
        inbound_atu: [
            inbound(0x88_898a_8b8c, 0x8d8e_8f90),
            inbound(0x94_9596_9798, 0x999a_9b9c),
            inbound(0xa0_a1a2_a3a4, 0xa5a6_a7a8),
            inbound(0xac_adae_afb0, 0xb1b2_b3b4),
        ],
        bar_masks: [0x1f_ffff, 0, 0xfff, 0, 1, 0],
        exp_rom_mask: 0x7_ffff,
    };
    assert_eq!(image.pcie(), &pcie);
    let (vendor_id, x86, efi) = (0x103c, CodeType::X86, CodeType::Efi);
    let roms = [
        OptionRomImage { offset: 0x34_0000, length: 1024, vendor_id, device_id: 0x323a, code_type: x86 },
        OptionRomImage { offset: 0x34_0400, length: 512, vendor_id, device_id: 0x3230, code_type: efi },
    ];
    assert_eq!(image.option_rom(), roms);
    assert_eq!(image.option_rom_bytes(), &bytes[0x34_0000..0x34_0600]);
    let blobs = image.cinfo().each_ref().map(|entry| entry.unpack().unwrap());
    assert_eq!(blobs, [b"data".as_slice(), b"tail", b"PMC ILA: ILA version: 02.31\n"]);
    let containers: Vec<_> = image.containers().iter().map(|it| (it.offset(), it.name().as_str())).collect();
    let expected = [
        (0x01_0100, "firmware.stp"),
        (0x1c_0000, "HOSTINIT.TMP"),
        (0x1c_6000, "orca.tmp"),
        (0x20_0000, "aap2.mem"),
        (0x24_0000, "aap2_zmr.mem"),
        (0x29_0000, "aap1.mem"),
        (0x2a_0000, "aap1_zmr.mem"),
        (0x2c_0000, "flash.tmp"),
    ];
    assert_eq!(containers, expected);
}

#[test]
fn the_tables_of_boot_cfg_are_parsed() {
    let bytes = common::synthetic_image();
    let image = FirmwareImage::parse(&bytes).unwrap();
    let boot_cfg = image.boot_cfg();

    let mut depths = [0; 128];
    (depths[0], depths[9], depths[127]) = (0x20, 0x400, 0x10);
    assert_eq!(boot_cfg.gsm_queue_depths, depths);
    let slot =
        |flash_addr, size, checksum_addr, extra_word| BootCfgSlot { flash_addr, size, checksum_addr, extra_word };
    let slots = [
        slot(0xb829_0000, 0x1_0000, 0xb829_fdf8, 0x11),
        slot(0xb820_0000, 0x4_0000, 0xb823_fdf8, 0x22),
        slot(0xb801_0100, 0x9_ff00, 0xb80a_fdf8, 0x44),
    ];
    assert_eq!(boot_cfg.slots, slots);
    let initstring = Initstring { keys: vec![1, 6, 6, 0xf0], bytes: &bytes[0x28_1608..0x28_1640] };
    assert_eq!(boot_cfg.initstring, Ok(initstring));
    let table = |kind, offset: usize| {
        Some(CldTable { kind, byte_order: ByteOrder::Little, bytes: &bytes[offset..offset + 0x8c] })
    };
    let tables = [
        table(CldKind::SataG1, 0x2b_8000),
        table(CldKind::SataG2, 0x2b_808c),
        table(CldKind::SasG2, 0x2b_8118),
        table(CldKind::SasG3, 0x2b_81a4),
    ];
    assert_eq!(boot_cfg.cld, tables);
}

#[test]
fn a_damaged_initstring_is_a_state_of_a_valid_image() {
    let good = common::synthetic_image();
    let keys_of = |bytes: &[u8]| {
        let image = FirmwareImage::parse(bytes).unwrap();
        image.boot_cfg().initstring.clone().map(|initstring| initstring.keys)
    };
    let mut unmarked = good.clone();
    unmarked[0x28_160b] = 0xff;
    assert_eq!(keys_of(&unmarked), Err(InitstringDefect::Marker { found: 0xff }));

    // Ten records of 1020 bytes end at 0x3de0, 0x220 bytes before the end of the block.
    let mut long = good.clone();
    long[0x28_1608..0x28_4000].fill(0xff);
    long[0x28_160b] = 0xa5;
    assert_eq!(keys_of(&long), Err(InitstringDefect::PastBlock { offset: 0x3de0 }));
    long[0x28_3de0] = 0x88;
    assert_eq!(keys_of(&long), Err(InitstringDefect::PastBlock { offset: 0x4000 }), "no place for the final zero");

    let mut endless = good;
    endless[0x28_1608..0x28_2608].as_chunks_mut().0.fill(*b"\x02\x07\0\xa5\0\0\0\0");
    assert_eq!(keys_of(&endless), Ok(vec![7; 255]));
}

#[test]
fn a_cld_table_is_known_by_its_mark_in_either_byte_order() {
    let mut bytes = common::synthetic_image();
    // The third one has the mark in the upper half.
    let words = [b"\x00\xa0\xca\xfe", b"\xfe\xca\x60\x01", b"\xca\xfe\x00\x20", b"\xff\xff\xff\xff"];
    for (index, word) in words.iter().enumerate() {
        bytes[0x2b_8000 + index * 0x8c..][..4].copy_from_slice(*word);
    }
    let image = FirmwareImage::parse(&bytes).unwrap();
    let found = image.boot_cfg().cld.each_ref().map(|table| table.as_ref().map(|it| (it.kind, it.byte_order)));
    let expected = [Some((CldKind::SasG2, ByteOrder::Big)), Some((CldKind::Other(5), ByteOrder::Little)), None, None];
    assert_eq!(found, expected);
}

#[test]
fn a_damaged_structure_is_named() {
    let good = common::synthetic_image();
    let size = MAX_UNPACKED_SIZE + 1;
    let size_field = (size as u32).to_le_bytes();
    let cases: [(&str, usize, &[u8], Error); 13] = [
        ("the first SANDMAN", 0x01_0000, b"X", Error::BadSandman { offset: 0x01_0000 }),
        ("the second SANDMAN", 0x3f_0000, b"X", Error::BadSandman { offset: 0x3f_0000 }),
        ("an empty version", 0x01_000c, b"\n\rFW=6.63", Error::BadSandman { offset: 0x01_0000 }),
        ("the boot_cfg signature", 0x28_0001, b"\0", Error::BadBootCfg { offset: 0x28_0000 }),
        ("the 55 AA header", 0x34_0400, b"\0", Error::BadOptionRom { offset: 0x34_0400 }),
        ("the PCIR signature", 0x34_001c, b"X", Error::BadOptionRom { offset: 0x34_0000 }),
        ("the PCIR pointer", 0x34_0018, b"\xff\xff", Error::BadOptionRom { offset: 0x34_0000 }),
        ("an Option ROM of zero length", 0x34_002c, b"\0\0", Error::BadOptionRom { offset: 0x34_0000 }),
        // The window is 512 blocks long, the first image takes two of them.
        ("an Option ROM past its window", 0x34_042c, b"\xff\x01", Error::BadOptionRom { offset: 0x34_0400 }),
        ("a cinfo address below the ILA", 0xea24, b"\0\0\0\0", Error::BadCinfo { index: 0 }),
        ("a cinfo blob past the ILA", 0xea34, b"\0\x10\0\0", Error::BadCinfo { index: 1 }),
        ("an empty cinfo blob", 0xea40, b"\0\0\0\0", Error::BadCinfo { index: 2 }),
        ("the size of a container", 0x01_0119, &size_field, Error::UnpackedSizeTooLarge { size }),
    ];
    for (case, offset, patch, error) in cases {
        let mut bytes = good.clone();
        bytes[offset..offset + patch.len()].copy_from_slice(patch);
        // Only the error: a failure would print the 4 MiB of a parsed image.
        assert_eq!(FirmwareImage::parse(&bytes).err(), Some(error), "{case}");
    }
}

#[test]
fn an_input_of_another_size_is_refused() {
    let mut bytes = common::synthetic_image();
    bytes.push(0xff);
    for actual in [0, IMAGE_SIZE - 1, IMAGE_SIZE + 1] {
        assert_eq!(FirmwareImage::parse(&bytes[..actual]).err(), Some(Error::ImageSize { actual }));
    }
}
