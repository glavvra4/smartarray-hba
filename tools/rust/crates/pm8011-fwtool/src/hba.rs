//! The programs the ILA loads: the check of an ELF file and the image with `pm8011-hba`.

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{
    FLASH_WCS_OFFSET, HbaImage, IlaCore, IlaElfReport, OptionRomImage, SlotUsage, UnpackBuffer, sha256,
};

use crate::inspect::{self, hex};

/// What is known about the changes of `boot_cfg` (`re/firmware-layout/stock-6.64-layout.md`, 3.2).
const UNPROVEN: &str = "verified against ILA 02.31 code, not yet tested on hardware";

/// Returns the text about a file that has passed the checks with the buffer.
pub(crate) fn describe_elf(report: &IlaElfReport, core: IlaCore, unpack: UnpackBuffer) -> String {
    let mut lines = vec![
        format!("Entry point: {:#010x}", report.entry),
        format!("Size:        {} B, ILA unpack buffer is {} B", report.unpacked_size, unpack.size),
    ];
    let stock = core.default_unpack_buffer();
    if unpack != stock {
        lines.push(format!(
            "WARNING:     ELF exceeds stock buffer {} B: build-hba-image will expand it at boot_cfg + 0x1004 \
             (unless --aap1-slot keep; {UNPROVEN})",
            stock.size
        ));
    }
    lines.push("\nPT_LOAD".to_owned());
    for segment in &report.segments {
        let flag = |bit, letter| if segment.flags & bit == 0 { '-' } else { letter };
        lines.push(format!(
            "  {:#010x}  filesz {:>7} B  memsz {:>7} B  align {:#x}  {}{}{}",
            segment.vaddr,
            segment.filesz,
            segment.memsz,
            segment.align,
            flag(4, 'R'),
            flag(2, 'W'),
            flag(1, 'X'),
        ));
    }
    lines.push(format!("\nILA checks for {core} ({}) passed", core.container()));
    lines.join("\n")
}

/// Returns the text about an image with custom programs for all three cores.
///
/// `base_unpack` is the unpack buffer of AAP1 in the base.
pub(crate) fn describe_image(
    HbaImage { image, slots, swapped_with, aap1_unpack_buffer, is_aap1_unpack_expanded, flash_wcs }: &HbaImage,
    base_unpack: UnpackBuffer,
    replaced_option_rom: Option<&[OptionRomImage]>,
) -> String {
    let mut lines = Vec::new();
    for usage in slots {
        lines.push(format!("{}: {}", usage.name, fill(usage)));
        let (offset, size, crc) = (usage.offset, usage.unpacked_len, slot_crc(usage));
        lines.push(format!("  @ {offset:#08x}, ELF {size} B, slot CRC-32 {crc}"));
    }
    let [aap1, ..] = slots;
    let table = match swapped_with {
        Some(other) => format!("aap1.mem and {} entries swapped in boot_cfg ({UNPROVEN})", other.container()),
        None => "boot_cfg slot table unchanged from base image".to_owned(),
    };
    lines.push(format!("aap1.mem slot: {:#08x}, {table}", aap1.offset));
    if *is_aap1_unpack_expanded {
        let (old, new) = (base_unpack.size, aap1_unpack_buffer.size);
        lines.push(format!("aap1.mem unpack buffer: {old} B -> {new} B at boot_cfg + 0x1004 ({UNPROVEN})"));
    }
    if let Some(wcs) = flash_wcs {
        lines.push(format!("Flash WCS: {} @ {FLASH_WCS_OFFSET:#08x}", inspect::format_flash_wcs(*wcs)));
    }
    if let Some(chain) = replaced_option_rom {
        lines.push(format!("Option ROM: {}", inspect::option_rom_summary(chain)));
    }
    lines.push(format!("ILA checksum: {:#04x}", ila_image_checksum8(image)));
    lines.push(format!("SHA-256:      {}", hex(&sha256(image))));
    lines.join("\n")
}

/// Returns how much of its slot a container takes and how much is free.
pub(crate) fn fill(usage: &SlotUsage) -> String {
    format!("{} / {} B ({} B free)", usage.packed_len, usage.slot_capacity, usage.free_bytes())
}

/// Returns the CRC-32 in the trailer of the slot, or why there is none.
pub(crate) fn slot_crc(usage: &SlotUsage) -> String {
    usage.crc.map_or_else(|| "none: slot has no trailer".to_owned(), |crc| format!("{crc:#010x}"))
}
