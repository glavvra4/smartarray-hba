//! The map of the flash image, on a synthetic one.

use pm8011_image::checksum::sum8;
use pm8011_image::{
    BootCfgSlot, ByteOrder, CldKind, CldTable, CodeType, EfiMachine, Error, FirmwareImage, IMAGE_SIZE,
    InboundAtuWindow, Initstring, InitstringDefect, MAX_UNPACKED_SIZE, OPTION_ROM_MAX_SIZE, OptionRomImage,
    OutboundAtuWindow, PciClass, PcieConfig, SandmanHeader, build_option_rom_chain, parse_standalone_chain,
    patch_boot_cfg_pci_class, wrap_efi_option_rom,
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
        OptionRomImage {
            offset: 0x34_0000,
            length: 1024,
            vendor_id,
            device_id: 0x323a,
            class_code: [0xff, 0xff, 0xff],
            code_type: x86,
            efi_machine: None,
            efi_subsystem: None,
            efi_compression: None,
            checksum_ok: Some(true),
            pnp_bcv: None,
        },
        OptionRomImage {
            offset: 0x34_0400,
            length: 512,
            vendor_id,
            device_id: 0x3230,
            class_code: [0xff, 0xff, 0xff],
            code_type: efi,
            efi_machine: None,
            efi_subsystem: None,
            efi_compression: None,
            checksum_ok: None,
            pnp_bcv: None,
        },
    ];
    assert_eq!(image.option_rom(), roms);
    assert_eq!(image.flash_wcs, None);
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

/// Builds a minimal valid PE32 / PE32+ EFI binary for Option ROM tests.
fn sample_efi_pe(machine: u16, magic: u16, subsystem: u16, total_len: usize) -> Vec<u8> {
    let pe_off = 0x80_usize;
    let opt_size = 0x70_u16;
    let min_len = pe_off + 4 + 20 + usize::from(opt_size);
    let mut pe = vec![0_u8; total_len.max(min_len)];
    pe[0..2].copy_from_slice(b"MZ");
    pe[0x3c..0x40].copy_from_slice(&(pe_off as u32).to_le_bytes());
    pe[pe_off..pe_off + 4].copy_from_slice(b"PE\0\0");
    let coff = pe_off + 4;
    pe[coff..coff + 2].copy_from_slice(&machine.to_le_bytes());
    pe[coff + 16..coff + 18].copy_from_slice(&opt_size.to_le_bytes());
    let opt = coff + 20;
    pe[opt..opt + 2].copy_from_slice(&magic.to_le_bytes());
    pe[opt + 0x44..opt + 0x46].copy_from_slice(&subsystem.to_le_bytes());
    pe
}

/// Builds a minimal Legacy x86 Option ROM with a valid `$PnP` header, BCV and PCI class code.
fn sample_legacy_rom(blocks: u16, bcv: u16, class_code: [u8; 3]) -> Vec<u8> {
    let mut rom = vec![0_u8; usize::from(blocks) * 512];
    rom[0..2].copy_from_slice(&[0x55, 0xaa]);
    rom[2] = blocks as u8;
    rom[0x18..0x1a].copy_from_slice(&0x20_u16.to_le_bytes());
    rom[0x1a..0x1c].copy_from_slice(&0x40_u16.to_le_bytes());
    rom[0x20..0x24].copy_from_slice(b"PCIR");
    rom[0x24..0x26].copy_from_slice(&0x103c_u16.to_le_bytes());
    rom[0x26..0x28].copy_from_slice(&0x323a_u16.to_le_bytes());
    rom[0x2a..0x2c].copy_from_slice(&24_u16.to_le_bytes());
    rom[0x2d..0x30].copy_from_slice(&class_code);
    rom[0x30..0x32].copy_from_slice(&blocks.to_le_bytes());
    rom[0x34] = 0; // x86
    rom[0x35] = 0x80; // last image initially
    rom[0x40..0x44].copy_from_slice(b"$PnP");
    rom[0x40 + 4] = 1; // revision 1.0
    rom[0x40 + 5] = 2; // 2 * 16 = 32 bytes
    rom[0x40 + 0x16..0x40 + 0x18].copy_from_slice(&bcv.to_le_bytes());
    let pnp_sum = sum8(&rom[0x40..0x60]);
    rom[0x40 + 9] = pnp_sum.wrapping_neg();
    rom
}

#[test]
fn efi_pe_is_wrapped_into_a_pci_30_option_rom() {
    for (machine, expected, magic, subsys) in [
        (0x8664, EfiMachine::X64, 0x020b, 11),
        (0x014c, EfiMachine::Ia32, 0x010b, 12),
        (0xaa64, EfiMachine::AArch64, 0x020b, 10),
    ] {
        let pe = sample_efi_pe(machine, magic, subsys, 600);
        let rom = wrap_efi_option_rom(&pe, 0x103c, 0x323a, [0x00, 0x04, 0x01]).unwrap();
        assert_eq!(rom.len(), 1024);
        assert_eq!(&rom[0x34..0x34 + pe.len()], pe.as_slice());
        assert_eq!(&rom[0x1c..0x20], b"PCIR");
        assert_eq!(&rom[0x29..0x2c], &[0x00, 0x04, 0x01]);
        let parsed = parse_standalone_chain(&rom).unwrap();
        assert_eq!(
            parsed,
            [OptionRomImage {
                offset: 0,
                length: 1024,
                vendor_id: 0x103c,
                device_id: 0x323a,
                class_code: [0x00, 0x04, 0x01],
                code_type: CodeType::Efi,
                efi_machine: Some(expected),
                efi_subsystem: Some(subsys),
                efi_compression: Some(0),
                checksum_ok: None,
                pnp_bcv: None,
            }]
        );
    }
}

#[test]
fn malformed_or_oversized_efi_pe_is_refused() {
    let valid = sample_efi_pe(0x8664, 0x020b, 11, 512);
    let with = |offset: usize, patch: &[u8]| {
        let mut pe = valid.clone();
        pe[offset..offset + patch.len()].copy_from_slice(patch);
        pe
    };
    let bad_cases = [
        ("no MZ", with(0, b"NO")),
        ("truncated DOS", vec![b'M', b'Z', 0]),
        ("bad PE signature", with(0x80, b"XX\0\0")),
        ("bad machine", with(0x84, &0x0200_u16.to_le_bytes())),
        ("relocs stripped", with(0x84 + 18, &0x0001_u16.to_le_bytes())),
        ("short opt header", with(0x84 + 16, &40_u16.to_le_bytes())),
        ("bad opt magic", with(0x84 + 20, &0x9999_u16.to_le_bytes())),
        ("x64 with PE32 magic", with(0x84 + 20, &0x010b_u16.to_le_bytes())),
        ("ia32 with PE32+ magic", sample_efi_pe(0x014c, 0x020b, 11, 512)),
        ("aarch64 with PE32 magic", sample_efi_pe(0xaa64, 0x010b, 11, 512)),
        ("non-EFI subsystem", with(0x84 + 20 + 0x44, &3_u16.to_le_bytes())),
    ];
    for (case, pe) in bad_cases {
        assert!(
            matches!(wrap_efi_option_rom(&pe, 0x103c, 0x323a, [0, 4, 1]), Err(Error::BadEfiImage { .. })),
            "{case}"
        );
    }
    let oversized = sample_efi_pe(0x8664, 0x020b, 11, OPTION_ROM_MAX_SIZE);
    assert!(matches!(wrap_efi_option_rom(&oversized, 0x103c, 0x323a, [0, 4, 1]), Err(Error::OptionRomTooLarge { .. })));
}

#[test]
fn option_rom_chain_combines_legacy_and_efi_and_balances_checksum() {
    let legacy = sample_legacy_rom(2, 0x0098, PciClass::Sas.class_code_pcir());
    let pe = sample_efi_pe(0x8664, 0x020b, 11, 600);

    // Chained Legacy + EFI: EFI automatically inherits Legacy's SAS PCIR class code.
    let chain = build_option_rom_chain(Some(&legacy), Some(&pe), 0x103c, 0x323a, None).unwrap();
    assert_eq!(chain.len(), 2048);
    assert_eq!(chain[0x35] & 0x80, 0, "Legacy is no longer the last image");
    assert_eq!(sum8(&chain[..1024]), 0, "Legacy checksum balanced to 0");
    let parsed = parse_standalone_chain(&chain).unwrap();
    assert_eq!(parsed.len(), 2);
    assert_eq!(parsed[0].code_type, CodeType::X86);
    assert_eq!(parsed[0].class_code, PciClass::Sas.class_code_pcir());
    assert_eq!(parsed[0].checksum_ok, Some(true));
    assert_eq!(parsed[0].pnp_bcv, Some(0x0098));
    assert_eq!(parsed[1].offset, 1024);
    assert_eq!(parsed[1].code_type, CodeType::Efi);
    assert_eq!(parsed[1].class_code, PciClass::Sas.class_code_pcir());
    assert_eq!(parsed[1].efi_machine, Some(EfiMachine::X64));

    // Chained RAID Legacy + EFI: EFI automatically inherits RAID class code.
    let legacy_raid = sample_legacy_rom(2, 0x0098, PciClass::Raid.class_code_pcir());
    let raid_chain = build_option_rom_chain(Some(&legacy_raid), Some(&pe), 0x103c, 0x323a, None).unwrap();
    let parsed_raid = parse_standalone_chain(&raid_chain).unwrap();
    assert_eq!(parsed_raid[0].pci_class(), Some(PciClass::Raid));
    assert_eq!(parsed_raid[1].pci_class(), Some(PciClass::Raid));

    // EFI-only defaults to SAS and honors explicit RAID override.
    let efi_default = build_option_rom_chain(None, Some(&pe), 0x103c, 0x323a, None).unwrap();
    assert_eq!(parse_standalone_chain(&efi_default).unwrap()[0].pci_class(), Some(PciClass::Sas));
    let efi_raid = build_option_rom_chain(None, Some(&pe), 0x103c, 0x323a, Some(PciClass::Raid)).unwrap();
    assert_eq!(parse_standalone_chain(&efi_raid).unwrap()[0].pci_class(), Some(PciClass::Raid));

    // Mismatched explicit pci_class vs Legacy PCIR class is refused.
    assert!(matches!(
        build_option_rom_chain(Some(&legacy), Some(&pe), 0x103c, 0x323a, Some(PciClass::Raid)),
        Err(Error::BadOptionRomInput { .. })
    ));
    assert!(matches!(
        build_option_rom_chain(Some(&legacy_raid), None, 0x103c, 0x323a, Some(PciClass::Sas)),
        Err(Error::BadOptionRomInput { .. })
    ));

    // Legacy-only sets last-image indicator and balances checksum.
    let mut non_last = legacy.clone();
    non_last[0x35] = 0;
    let only_legacy = build_option_rom_chain(Some(&non_last), None, 0x103c, 0x323a, Some(PciClass::Sas)).unwrap();
    assert_eq!(only_legacy[0x35] & 0x80, 0x80);
    assert_eq!(sum8(&only_legacy), 0);
    assert_eq!(parse_standalone_chain(&only_legacy).unwrap().len(), 1);

    // Trailing garbage is rejected by parse_standalone_chain.
    let mut with_garbage = only_legacy;
    with_garbage.push(0xff);
    assert_eq!(parse_standalone_chain(&with_garbage), Err(Error::BadOptionRom { offset: 1024 }));

    // Empty inputs and invalid legacy inputs are rejected.
    assert!(matches!(build_option_rom_chain(None, None, 0x103c, 0x323a, None), Err(Error::BadOptionRomInput { .. })));
    assert!(matches!(
        build_option_rom_chain(Some(&legacy[..500]), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));
    let mut efi_as_legacy = legacy.clone();
    efi_as_legacy[0x34] = 3;
    assert!(matches!(
        build_option_rom_chain(Some(&efi_as_legacy), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));

    // Legacy header size field (bytes[2]) mismatch is refused.
    let mut bad_header_blocks = legacy.clone();
    bad_header_blocks[2] = 1;
    assert!(matches!(
        build_option_rom_chain(Some(&bad_header_blocks), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));
    let mut zero_header_blocks = legacy.clone();
    zero_header_blocks[2] = 0;
    assert!(matches!(
        build_option_rom_chain(Some(&zero_header_blocks), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));

    // Bad $PnP header checksum and invalid $PnP length are refused.
    let mut bad_pnp_sum = legacy.clone();
    bad_pnp_sum[0x40 + 9] ^= 1;
    assert!(matches!(
        build_option_rom_chain(Some(&bad_pnp_sum), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));
    let mut bad_pnp_len = legacy.clone();
    bad_pnp_len[0x40 + 5] = 1; // 16 bytes < 32 minimum
    assert!(matches!(
        build_option_rom_chain(Some(&bad_pnp_len), None, 0x103c, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));

    // Mismatched Legacy PCIR VID:DID vs requested vendor_id:device_id is refused.
    assert!(matches!(
        build_option_rom_chain(Some(&legacy), Some(&pe), 0x103c, 0x9999, None),
        Err(Error::BadOptionRomInput { .. })
    ));
    assert!(matches!(
        build_option_rom_chain(Some(&legacy), None, 0x9999, 0x323a, None),
        Err(Error::BadOptionRomInput { .. })
    ));
}

#[test]
fn pci_class_conversions_and_boot_cfg_patching_preserve_revision_byte() {
    assert_eq!(PciClass::Raid.class_code_pcir(), [0x00, 0x04, 0x01]);
    assert_eq!(PciClass::Raid.class_code_be(), [0x01, 0x04, 0x00]);
    assert_eq!(PciClass::Raid.name(), "RAID (01:04:00)");
    assert_eq!(PciClass::from_pcir([0x00, 0x04, 0x01]), Some(PciClass::Raid));
    assert_eq!(PciClass::from_be([0x01, 0x04, 0x00]), Some(PciClass::Raid));

    assert_eq!(PciClass::Sas.class_code_pcir(), [0x00, 0x07, 0x01]);
    assert_eq!(PciClass::Sas.class_code_be(), [0x01, 0x07, 0x00]);
    assert_eq!(PciClass::Sas.name(), "SAS (01:07:00)");
    assert_eq!(PciClass::from_pcir([0x00, 0x07, 0x01]), Some(PciClass::Sas));
    assert_eq!(PciClass::from_be([0x01, 0x07, 0x00]), Some(PciClass::Sas));

    assert_eq!(PciClass::from_pcir([0x00, 0x00, 0x00]), None);
    assert_eq!(PciClass::from_be([0x01, 0x08, 0x02]), None);

    let mut image = common::synthetic_image();
    assert_eq!(image[0x28_10dd], 0x76);
    patch_boot_cfg_pci_class(&mut image, PciClass::Sas).unwrap();
    assert_eq!(&image[0x28_10da..0x28_10de], &[0x01, 0x07, 0x00, 0x76]);
    let parsed = FirmwareImage::parse(&image).unwrap();
    assert_eq!(parsed.pcie().class_rev, 0x0107_0076);
    assert_eq!(parsed.pcie().pci_class(), Some(PciClass::Sas));

    // Wrong size and damaged boot_cfg signature are refused.
    assert_eq!(
        patch_boot_cfg_pci_class(&mut image[1..], PciClass::Raid),
        Err(Error::ImageSize { actual: IMAGE_SIZE - 1 })
    );
    image[0x28_0001] = 0;
    assert_eq!(patch_boot_cfg_pci_class(&mut image, PciClass::Raid), Err(Error::BadBootCfg { offset: 0x28_0000 }));
}
