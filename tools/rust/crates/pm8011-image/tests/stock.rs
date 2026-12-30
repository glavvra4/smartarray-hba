//! The stock 6.64 image of HPE. It is proprietary and stays out of the repository: without it the tests have nothing
//! to check and pass. Set `PM8011_STOCK_FW` to the path of a 4 MiB image to run them.

#![allow(clippy::unwrap_used, reason = "clippy exempts the test functions, but not their helpers")]

use std::fs;

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{
    Aap1SlotPlacement, CodeType, ContainerName, CpqLzhContainer, EfiMachine, Error, FIRMWARE_SLOTS, FirmwareImage,
    HbaBuildOptions, InboundAtuWindow, OptionRomImage, OutboundAtuWindow, PcieConfig, SlotCrcReport, SlotLayout,
    UnpackBuffer, build_hba_image, build_hba_image_with_options, build_mips_park_elf, replace_container, sha256,
    verify_checksums, verify_slot_crc,
};

#[path = "common/stock.rs"]
mod stock;

fn hex(digest: [u8; 32]) -> String {
    digest.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn stock_image() -> Option<Vec<u8>> {
    stock::path().map(|path| fs::read(path).unwrap())
}

#[test]
fn the_records_of_the_stock_image_give_the_known_slots() {
    let Some(bytes) = stock_image() else { return };
    let layout = SlotLayout::of_image(&bytes);
    assert_eq!((layout.slots(), layout.verify_boot_cfg()), (FIRMWARE_SLOTS.as_slice(), Ok(())));
}

#[test]
fn the_wcs_of_the_stock_image_is_found() {
    let Some(bytes) = stock_image() else { return };
    let wcs = FirmwareImage::parse(&bytes).unwrap().extract_wcs().unwrap();
    // The digests only: the words belong to the vendor.
    let found = [wcs.rev_b, wcs.rev_c].map(|table| (table.vma, table.elf_offset, hex(table.sha256())));
    let expected = [
        (0x9c87_1788, 0x3_1c50, "0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534"),
        (0x9c87_0f88, 0x3_1450, "0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a"),
    ];
    assert_eq!(found, expected.map(|(vma, offset, digest)| (vma, offset, digest.to_owned())));
}

#[test]
fn a_slot_of_the_stock_image_ends_before_the_unmarked_data() {
    let Some(bytes) = stock_image() else { return };
    let image = FirmwareImage::parse(&bytes).unwrap();
    // Over 1 MiB when packed, more than any slot: half of it is packed already.
    let payload = &bytes[0x1_0100..0x18_8700];
    let ends: Vec<_> = image
        .containers()
        .iter()
        .map(|container| {
            let name = container.name().as_str();
            let error = replace_container(&bytes, name, payload, None).err();
            let Some(Error::SlotOverflow { capacity, .. }) = error else { panic!("{name}: {error:?}") };
            (name, container.offset() + capacity)
        })
        .collect();
    // All end at a trailer or a marker of the flash sectors, before the next container.
    let expected = [
        ("firmware.stp", 0x0a_fdef),
        ("HOSTINIT.TMP", 0x1c_5fff),
        ("orca.tmp", 0x1e_5fff),
        ("aap2.mem", 0x23_fdef),
        ("aap2_zmr.mem", 0x27_fdef),
        ("aap1.mem", 0x29_fdef),
        ("aap1_zmr.mem", 0x2a_fdef),
        ("flash.tmp", 0x2e_ffff),
    ];
    assert_eq!(ends, expected);
}

#[test]
fn the_crc_of_every_slot_of_the_stock_image_matches_its_trailer() {
    let Some(bytes) = stock_image() else { return };
    let expected = [
        ("firmware.stp", 0x2c65_2213),
        ("uncompressed IOP", 0x93ed_7abb),
        ("aap2.mem", 0x27dd_4be4),
        ("aap2_zmr.mem", 0xdf02_e6ef),
        ("aap1.mem", 0x372b_539e),
        ("aap1_zmr.mem", 0x1dea_77c0),
    ];
    let found = FIRMWARE_SLOTS.each_ref().map(|slot| (slot.name, verify_slot_crc(&bytes, slot).unwrap()));
    assert_eq!(found, expected.map(|(name, crc)| (name, SlotCrcReport { stored: crc, actual: crc })));
}

#[test]
fn the_stock_image_with_another_aap1_passes_every_checksum() {
    let Some(bytes) = stock_image() else { return };
    let payload = b"\x7fELF payload ".repeat(1000);
    let image = replace_container(&bytes, "aap1.mem", &payload, None).unwrap().image;
    assert_eq!(ila_image_checksum8(&image), 0);
    for slot in &FIRMWARE_SLOTS {
        let crc = verify_slot_crc(&image, slot).unwrap();
        assert_eq!(crc.stored, crc.actual, "{}", slot.name);
    }
    let parsed = FirmwareImage::parse(&image).unwrap();
    let container = parsed.container(&ContainerName::new("aap1.mem").unwrap()).unwrap();
    assert!(container.offset() == 0x29_0000 && container.decompress().unwrap().0 == payload);
}

#[test]
fn an_hba_image_over_the_stock_one_keeps_the_ila_and_passes_every_checksum() {
    let Some(bytes) = stock_image() else { return };
    let elf = build_mips_park_elf(0x8018_0000);
    let image = build_hba_image(&bytes, &elf).unwrap().image;
    assert_eq!(verify_checksums(&image), Ok(()));
    assert!(image[..0x1_0000] == bytes[..0x1_0000]);
    let parsed = FirmwareImage::parse(&image).unwrap();
    let container = parsed.container(&ContainerName::new("aap1.mem").unwrap()).unwrap();
    assert!(container.offset() == 0x29_0000 && container.decompress().unwrap().0 == elf);
}

#[test]
fn an_hba_image_over_the_stock_one_may_have_the_slots_exchanged() {
    let Some(bytes) = stock_image() else { return };
    let boot_cfg_slots =
        |image: &[u8]| FirmwareImage::parse(image).unwrap().boot_cfg().slots.map(|slot| (slot.flash_addr, slot.size));
    let (aap1, aap2, iop) = ((0xb829_0000, 0x1_0000), (0xb820_0000, 0x4_0000), (0xb801_0100, 0x9_ff00));
    assert_eq!(boot_cfg_slots(&bytes), [aap1, aap2, iop]);

    // The second program is longer than the 320 KiB of the stock unpack buffer.
    let short = build_mips_park_elf(0x8018_0000);
    let mut long = short.clone();
    long.resize(350 << 10, 0);
    let cases = [
        (Aap1SlotPlacement::PreferWide, &short, [aap2, aap1, iop], 0x20_0000, 0x5_0000),
        (Aap1SlotPlacement::PreferMax, &short, [iop, aap2, aap1], 0x01_0100, 0x5_0000),
        (Aap1SlotPlacement::PreferMax, &long, [iop, aap2, aap1], 0x01_0100, 0x16_0000),
    ];
    for (aap1_slot, elf, records, offset, unpack_size) in cases {
        let options = HbaBuildOptions { aap1_slot, ..HbaBuildOptions::default() };
        let image = build_hba_image_with_options(&bytes, elf, options).unwrap().image;
        assert_eq!(verify_checksums(&image), Ok(()), "{aap1_slot:?}");
        assert_eq!(boot_cfg_slots(&image), records);
        assert!(image[..0x1_0000] == bytes[..0x1_0000], "{aap1_slot:?}");
        let parsed = FirmwareImage::parse(&image).unwrap();
        let buffers = [unpack_size, 0x16_0000].map(|size| UnpackBuffer { addr: 0x804a_0000, size });
        assert_eq!(parsed.boot_cfg().unpack_buffers, buffers, "{aap1_slot:?}");
        let container = parsed.container(&ContainerName::new("aap1.mem").unwrap()).unwrap();
        assert!(container.offset() == offset && container.decompress().unwrap().0 == *elf, "{aap1_slot:?}");
    }
}

#[test]
fn the_stock_image_is_unpacked_and_its_segments_fit_back() {
    let Some(bytes) = stock_image() else { return };
    assert_eq!(hex(sha256(&bytes)), "f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286");
    assert_eq!(ila_image_checksum8(&bytes), 0);

    let image = FirmwareImage::parse(&bytes).unwrap();
    let outbound = |axi_addr, mask| OutboundAtuWindow { axi_addr, pci_addr: 0, mask, attr: 2 };
    let inbound = |axi_addr, mask| InboundAtuWindow { axi_addr, mask };
    let pcie = PcieConfig {
        default_msix_vector: 0,
        cfg_table_bar_offset: 0x10,
        device_id: 0x323a,
        vendor_id: 0x103c,
        subsys_device: 0x3241,
        subsys_vendor: 0x103c,
        outbound_atu: [
            outbound(0x100_0000_0000, 0x03ff_f001),
            outbound(0x140_0000_0000, 0x03ff_f001),
            outbound(0x180_0000_0000, 0x03ff_f001),
            outbound(0, 0),
        ],
        flags: 1,
        caps_bitmap: 0x0f,
        class_rev: 0x0104_0001,
        exp_rom_atu: inbound(0x18_4034_0000, 0x0007_fffd),
        inbound_atu: [
            inbound(0x10_0040_0000, 0x001f_ff03),
            inbound(0x0a60_4000, 0x000f_ff03),
            inbound(0, 1),
            inbound(0x10_0040_0000, 0x000f_ff01),
        ],
        bar_masks: [0x1f_ffff, 0, 0xfff, 0, 1, 0],
        exp_rom_mask: 0x7_ffff,
    };
    assert_eq!(image.pcie(), &pcie);
    let (vendor_id, x86, efi) = (0x103c, CodeType::X86, CodeType::Efi);
    let roms = [
        OptionRomImage {
            offset: 0x34_0000,
            length: 0x4000,
            vendor_id,
            device_id: 0x323a,
            class_code: [0x00, 0x04, 0x01],
            code_type: x86,
            efi_machine: None,
            efi_subsystem: None,
            efi_compression: None,
            checksum_ok: Some(true),
            pnp_bcv: Some(0x0098),
        },
        OptionRomImage {
            offset: 0x34_4000,
            length: 154_624,
            vendor_id,
            device_id: 0x3230,
            class_code: [0x00, 0x00, 0x00],
            code_type: efi,
            efi_machine: Some(EfiMachine::Ia64),
            efi_subsystem: Some(11),
            efi_compression: Some(1),
            checksum_ok: None,
            pnp_bcv: None,
        },
    ];
    assert_eq!(image.option_rom(), roms);

    let blobs = image.cinfo().each_ref().map(|entry| entry.unpack().unwrap());
    assert_eq!(blobs.each_ref().map(Vec::len), [68, 4, 10776]);
    let version = b"PMC ILA: ILA version: 02.31";
    assert!(blobs[2].windows(version.len()).any(|window| window == version));

    let mut segments = Vec::new();
    for container in image.containers() {
        let name = container.name().as_str();
        let (data, stream_len) = container.decompress().unwrap();
        let repacked = CpqLzhContainer::encode(name, container.meta(), &data).unwrap();
        // 29 bytes of the header.
        assert!(repacked.len() <= stream_len + 29, "{name}: {} > {stream_len} + 29", repacked.len());
        let parsed = CpqLzhContainer::parse(&repacked, 0).unwrap();
        assert!(parsed.meta() == container.meta() && parsed.decompress().unwrap().0 == data, "{name}");
        segments.push((name, data.len(), hex(sha256(&data))));
    }
    let expected = [
        ("firmware.stp", 1_151_373, "8e21066bcda1ead913eacf0c0351b0826743a3d618aba34ba829a74daf251747"),
        ("HOSTINIT.TMP", 8_192, "fa9bef4e5c028bc59262b67ee17b71a4f7000c7cfe862c26e91b03042aaa571c"),
        ("orca.tmp", 212_581, "be84d3aedecd7f273c4e9204128e7a06b0a40488984f1e66dda4050c1606c70c"),
        ("aap2.mem", 441_683, "2f12c0bfb38351bfdaba7ddb36f21126898a5a66f89772a3833a4e4784907791"),
        ("aap2_zmr.mem", 320_203, "24ee724e557962e551fd6a0dd66f10bd44c8352af3934c7e1dcd31db5efd2a25"),
        ("aap1.mem", 118_773, "bb79a24a48506209c4c1475c1c2fb7bb3b6aa6779d478945c80138651bb3613b"),
        ("aap1_zmr.mem", 117_587, "4aab8654e54d742d16f1acd531eb0bbf0cd1647e75e1416bc2099a9a12625d39"),
        ("flash.tmp", 201_336, "ba670940ff550488ae8335f4ba25c25fb23baad23ef942a7c6a0431c5bbe02ad"),
    ];
    assert_eq!(segments, expected.map(|(name, length, digest)| (name, length, digest.to_owned())));
}
