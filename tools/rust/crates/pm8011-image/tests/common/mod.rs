//! A flash image with every structure of the stock one and small contents of its own.

#![allow(clippy::unwrap_used, reason = "clippy exempts the test functions, but not their helpers")]

use pm8011_image::checksum::{recalculate_checksum8, sum8};
use pm8011_image::{CpqLzhContainer, FIRMWARE_SLOTS, IMAGE_SIZE, build_mips_park_elf, update_slot_crc};

/// Returns the containers of the stock image, with a payload that starts as the stock one does.
///
/// The programs of the FFR mode are ones the ILA accepts, at other addresses than the parked programs of an HBA image.
fn containers() -> [(usize, &'static str, Vec<u8>); 8] {
    [
        (0x01_0100, "firmware.stp", build_mips_park_elf(0x8081_0000)),
        (0x1c_0000, "HOSTINIT.TMP", b"\x55\xaa hostinit".to_vec()),
        (0x1c_6000, "orca.tmp", b"orca".to_vec()),
        (0x20_0000, "aap2.mem", build_mips_park_elf(0x8033_0000)),
        (0x24_0000, "aap2_zmr.mem", b"\x7fELF aap2 zmr".to_vec()),
        (0x29_0000, "aap1.mem", build_mips_park_elf(0x8019_0000)),
        (0x2a_0000, "aap1_zmr.mem", b"\x7fELF aap1 zmr".to_vec()),
        (0x2c_0000, "flash.tmp", b"Flashlight FPGA Image Rev=0x38".to_vec()),
    ]
}

/// Returns the image, valid as a whole.
pub(crate) fn synthetic_image() -> Vec<u8> {
    let mut image = vec![0xff; IMAGE_SIZE];
    let mut put = |offset: usize, bytes: &[u8]| image[offset..offset + bytes.len()].copy_from_slice(bytes);

    // Two stored blobs, then one of LZSS literals: a flag byte before every eight.
    let mut packed = Vec::new();
    for chunk in b"PMC ILA: ILA version: 02.31\n".chunks(8) {
        packed.push(0xff);
        packed.extend_from_slice(chunk);
    }
    let packed_len = packed.len() as u32;
    let table = [0x9fc1_d000, 0x9fc0_f000, 4, 0x9fc2_4e30, 0x9fc0_f004, 4, 0x9fc1_d5d8, 0x9fc0_f008, packed_len];
    for (index, word) in table.iter().enumerate() {
        put(0xea20 + index * 4, &word.to_le_bytes());
    }
    put(0xf000, b"datatail");
    put(0xf008, &packed);
    // The string literal of the code that looks for containers.
    put(0xf100, b"CPQ_LZH\0Host-to-local\0");

    for offset in [0x01_0000, 0x3f_0000] {
        put(offset, b"SANDMAN\n\rBB=2.00\n\rFW=6.63\0");
    }

    put(0x28_0000, b"\x00\xa5\x5a\x96\x69");
    put(0x28_0084, b"\x03\x18");
    put(0x28_1060, b"\x32\x3a\x10\x3c\x32\x41\x10\x3c");
    // The windows, the flags and the class: every byte differs, so no field passes for another one.
    let windows: Vec<u8> = (0x01..=0xb4).collect();
    put(0x28_1068, &windows);
    for (index, mask) in [0x1f_ffff, 0, 0xfff, 0, 1, 0, 0x7_ffff_u32].iter().enumerate() {
        put(0x28_1120 + index * 4, &mask.to_be_bytes());
    }

    // Three GSM queues, the first and the last numbers among them.
    put(0x28_0680, &[0; 256]);
    for (queue, depth) in [(0, 0x20_u16), (9, 0x400), (127, 0x10)] {
        put(0x28_0680 + queue * 2, &depth.to_be_bytes());
    }
    // The buffers the ILA unpacks to, of AAP1 and of the other cores: the address, the length.
    for (index, word) in [0x804a_0000, 0x5_0000, 0x804a_0000, 0x16_0000_u32].iter().enumerate() {
        put(0x28_1000 + index * 4, &word.to_be_bytes());
    }
    // AAP1, AAP2, IOP: the address, the length, the address of the CRC-32, a word of the test; two words more.
    let slots = [
        [0xb829_0000, 0x1_0000, 0xb829_fdf8, 0x11, 0, 0],
        [0xb820_0000, 0x4_0000, 0xb823_fdf8, 0x22, 0, 0],
        [0xb801_0100, 0x9_ff00, 0xb80a_fdf8, 0x44, 0, 0_u32],
    ];
    for (index, word) in slots.iter().flatten().enumerate() {
        put(0x28_1010 + index * 4, &word.to_be_bytes());
    }
    // The initstring: a record without data, one with a pair and another with the same key, one with the key 0xf0.
    put(0x28_1608, b"\x02\x01\0\xa5\0\0\0\0");
    put(0x28_1610, b"\x04\x06\x07\0\x40\0\0\0\xbf\x82\x01\0\0\0\0\x01");
    put(0x28_1620, b"\x04\x06\0\0\0\0\0\0\xbf\x82\x09\x20\0\0\0\x02");
    put(0x28_1630, b"\x04\xf0\0\0\0\0\0\0\xbf\x80\0\xc0\0\0\0\x03\0");
    for kind in 0..4_u32 {
        let word: u32 = kind << 22 | 0x20 << 16 | 0xcafe;
        put(0x2b_8000 + kind as usize * 0x8c, &word.to_le_bytes());
    }

    // One image for the BIOS and one for UEFI, 1024 and 512 bytes long.
    for (offset, device, blocks, code_type, indicator) in [(0x34_0000, 0x3a, 2, 0, 0), (0x34_0400, 0x30, 1, 3, 0x80)] {
        put(offset, b"\x55\xaa");
        put(offset + 0x02, &[blocks]);
        put(offset + 0x18, b"\x1c\x00");
        put(offset + 0x1c, b"PCIR\x3c\x10");
        put(offset + 0x22, &[device, 0x32]);
        put(offset + 0x2c, &[blocks, 0, 0, 0, code_type, indicator]);
    }

    for (offset, name, payload) in containers() {
        put(offset, &CpqLzhContainer::encode(name, [0, 0, 0, 0x7b, 0x30], &payload).unwrap());
    }
    // The trailers; the balance bytes before them stay erased.
    for slot in &FIRMWARE_SLOTS {
        put(slot.end - 0x210, &[0; 0x210]);
        put(slot.end - 0x209, b"\x38");
        put(slot.end - 8, &((slot.end - 8 - slot.start) as u32).to_be_bytes());
    }
    let rom_sum = sum8(&image[0x34_0000..0x34_0400]);
    image[0x34_03ff] = image[0x34_03ff].wrapping_sub(rom_sum);
    for slot in &FIRMWARE_SLOTS {
        update_slot_crc(&mut image, slot).unwrap();
    }
    recalculate_checksum8(&mut image).unwrap();
    image
}
