//! The comparison of two images, or of the two banks of a dump, part by part.

use pm8011_image::checksum::{ILA_REGION, crc32_bzip2};
use pm8011_image::{
    BOOTBLOCK_SIZE, CpqLzhContainer, Error, FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, sha256, verify_slot_crc,
};

use crate::inspect::{self, hex};
use crate::summary::{self, Summary};

/// The lines about the parts.
#[derive(Default)]
struct Comparison {
    lines: Vec<String>,
    differences: usize,
}

impl Comparison {
    /// Adds a line about a part: its text on both sides and whether its contents are the same.
    fn add(&mut self, part: &str, [a, b]: [String; 2], is_same: bool) {
        if is_same {
            self.lines.push(format!("[=] {part}: {a}"));
            return;
        }
        self.differences += 1;
        self.lines.push(if a == b {
            format!("[!] {part}: {a}, contents differ")
        } else {
            format!("[!] {part}: {a} -> {b}")
        });
    }

    /// Adds a line about a part whose text tells everything about it.
    fn add_text(&mut self, part: &str, texts: [String; 2]) {
        let is_same = texts[0] == texts[1];
        self.add(part, texts, is_same);
    }
}

/// Returns the text about what is the same and what differs. The offsets are those in an image or a bank.
pub(crate) fn compare(a: &Summary<'_, '_>, b: &Summary<'_, '_>) -> Result<String, Error> {
    let sides = [a, b];
    let mut comparison = Comparison::default();
    comparison.add_text("SHA-256 of full 4 MiB", sides.map(|side| hex(&sha256(side.bytes))));
    let region = format!("SHA-256 {:#08x}..{:#08x}", ILA_REGION.start, ILA_REGION.end - 1);
    comparison.add_text(&region, sides.map(|side| hex(&sha256(&side.bytes[ILA_REGION]))));
    comparison.add_text("SANDMAN", sides.map(|side| summary::versions(side.header)));
    comparison.add_text("ILA", sides.map(ila));

    let (cfg_a, cfg_b) = (a.boot_cfg, b.boot_cfg);
    let configs = [cfg_a, cfg_b];
    comparison.add(
        "boot_cfg PCIe",
        configs.map(|cfg| {
            format!(
                "subsystem {}, class {}",
                summary::subsystem(&cfg.pcie),
                summary::format_pci_class_be(cfg.pcie.class_code_be())
            )
        }),
        cfg_a.pcie == cfg_b.pcie,
    );
    comparison.add("boot_cfg GSM", configs.map(summary::gsm), cfg_a.gsm_queue_depths == cfg_b.gsm_queue_depths);
    comparison.add_text("boot_cfg unpack buffers", configs.map(summary::unpack_buffers));
    comparison.add("boot_cfg ILA slots", sides.map(summary::slots), cfg_a.slots == cfg_b.slots);
    comparison.add("boot_cfg initstring", configs.map(summary::initstring), cfg_a.initstring == cfg_b.initstring);
    comparison.add("CLD", configs.map(summary::cld), cfg_a.cld == cfg_b.cld);
    comparison.add("Option ROM", sides.map(|side| data(side.option_rom)), a.option_rom == b.option_rom);
    let wcs_slices = sides.map(|side| &side.bytes[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE]);
    comparison.add(
        &format!("Flash WCS ({FLASH_WCS_OFFSET:#08x})"),
        sides.map(flash_wcs),
        a.flash_wcs == b.flash_wcs && wcs_slices[0] == wcs_slices[1],
    );

    let slots_a = a.layout.slots();
    let only_b = b.layout.slots().iter().filter(|slot| !slots_a.iter().any(|other| other.name == slot.name));
    for slot in slots_a.iter().chain(only_b) {
        comparison.add_text(&format!("slot {}", slot.name), [slot_crc(a, slot.name)?, slot_crc(b, slot.name)?]);
    }
    let only_b = b.containers.iter().filter(|container| find(a, container).is_none());
    for container in a.containers.iter().chain(only_b) {
        let payloads = sides.map(|side| find(side, container).map(|found| found.decompress().map(|(data, _)| data)));
        let is_same = payloads[0] == payloads[1];
        let texts = payloads.map(|payload| match payload {
            Some(Ok(payload)) => data(&payload),
            Some(Err(error)) => format!("failed to decompress: {error}"),
            None => "missing".to_owned(),
        });
        comparison.add(&format!("container {}", container.name()), texts, is_same);
    }

    let tails = sides.map(|side| &side.bytes[ILA_REGION.end..]);
    comparison.add(&format!("tail {:#08x}..0x3fffff", ILA_REGION.end), sides.map(tail), tails[0] == tails[1]);
    let Comparison { lines, differences } = comparison;
    Ok(format!("{}\n\nDifferences: {differences}", lines.join("\n")))
}

/// Returns the text about the slot of the side with the name; the two sides may have it at different places.
fn slot_crc(side: &Summary<'_, '_>, name: &str) -> Result<String, Error> {
    match side.layout.slots().iter().find(|slot| slot.name == name) {
        Some(slot) => Ok(format!("CRC-32 {:#010x}", verify_slot_crc(side.bytes, slot)?.actual)),
        None => Ok("none".to_owned()),
    }
}

/// Returns the container of the side with the name of the given one.
fn find<'i, 'a>(side: &Summary<'i, 'a>, like: &CpqLzhContainer<'_>) -> Option<&'i CpqLzhContainer<'a>> {
    side.containers.iter().find(|container| container.name() == like.name())
}

fn ila(side: &Summary<'_, '_>) -> String {
    if side.has_ila {
        format!("SHA-256 {}", hex(&sha256(&side.bytes[..BOOTBLOCK_SIZE])))
    } else {
        "none, selector sector occupies its space".to_owned()
    }
}

fn tail(side: &Summary<'_, '_>) -> String {
    side.tail_header.map_or_else(|| "no SANDMAN".to_owned(), |header| format!("SANDMAN {}", summary::versions(header)))
}

fn data(bytes: &[u8]) -> String {
    format!("{} B, CRC-32 {:#010x}", bytes.len(), crc32_bzip2(bytes))
}

fn flash_wcs(side: &Summary<'_, '_>) -> String {
    side.flash_wcs.map_or_else(|| "none".to_owned(), inspect::format_flash_wcs)
}
