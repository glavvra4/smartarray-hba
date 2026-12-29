//! The programs the ILA loads: the check of an ELF file and the image with `pm8011-hba`.

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{FLASH_WCS_OFFSET, HbaImage, IlaCore, IlaElfReport, OptionRomImage, SlotUsage, sha256};

use crate::inspect::{self, hex};

/// Returns the text about a file that has passed the checks.
pub(crate) fn describe_elf(report: &IlaElfReport, core: IlaCore) -> String {
    let mut lines = vec![
        format!("Entry point: {:#010x}", report.entry),
        format!("Size:        {} B, ILA unpack buffer is {} B", report.unpacked_size, core.unpack_capacity()),
        "\nPT_LOAD".to_owned(),
    ];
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
pub(crate) fn describe_image(
    HbaImage { image, slots, flash_wcs }: &HbaImage,
    replaced_option_rom: Option<&[OptionRomImage]>,
) -> String {
    let mut lines = Vec::new();
    for usage in slots {
        lines.push(format!("{}: {}", usage.name, fill(usage)));
        let (offset, size, crc) = (usage.offset, usage.unpacked_len, slot_crc(usage));
        lines.push(format!("  @ {offset:#08x}, ELF {size} B, slot CRC-32 {crc}"));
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
