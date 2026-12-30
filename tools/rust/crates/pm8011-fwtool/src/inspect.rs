//! The description of an image or of a dump of the flash. It unpacks nothing: that is the matter of [`crate::verify`].

use pm8011_image::checksum::{ILA_REGION, ila_image_checksum8};
use pm8011_image::{
    BankSelector, BankState, CinfoEncoding, CodeType, Error, FLASH_WCS_OFFSET, FirmwareImage, FlashDump, FlashWcsInfo,
    IMAGE_SIZE, InboundAtuWindow, OptionRomImage, OutboundAtuWindow, PcieConfig, sha256,
};

use crate::summary::{self, Summary};

/// Returns the text about a dump of the whole flash: the selector of the bank and a summary of both banks.
pub(crate) fn describe_dump(bytes: &[u8]) -> Result<String, Error> {
    let dump = FlashDump::parse(bytes)?;
    let (first, second) = FlashDump::split_banks(bytes)?;
    let selector = match dump.selector() {
        BankSelector::First => "0x01 (bank 1)".to_owned(),
        BankSelector::Second => "0x02 (bank 2)".to_owned(),
        selector @ BankSelector::Other(byte) => {
            let status = if selector.is_unset() { "unset" } else { "neither 1 nor 2" };
            format!("{byte:#04x} ({status}, ILA boots bank 1)")
        }
    };
    let [first_state, second_state] = dump.banks();
    let lines = [
        format!("Size:          {} B (flash dump, 2 x 4 MiB banks)", bytes.len()),
        format!("SHA-256:       {}", hex(&sha256(bytes))),
        format!("Bank selector: {selector} @ {IMAGE_SIZE:#08x}"),
        format!("\nBank 1 @ 0x000000\n{}", bank(first, first_state)?),
        format!("\nBank 2 @ {IMAGE_SIZE:#08x}\n{}", bank(second, second_state)?),
    ];
    Ok(lines.join("\n"))
}

/// Returns the summary of a bank.
fn bank(bytes: &[u8], state: &BankState<'_>) -> Result<String, Error> {
    match state {
        BankState::Valid(_) | BankState::SecondBank(_) => bank_with_image(&Summary::of_bank(bytes, state)?),
        BankState::Erased => Ok("  erased".to_owned()),
        BankState::Invalid(error) => Ok(format!("  not a firmware image: {error}")),
    }
}

fn bank_with_image(summary: &Summary<'_, '_>) -> Result<String, Error> {
    let bytes = summary.bytes;
    let mut lines = Vec::new();
    if summary.has_ila {
        lines.push(format!("  SHA-256    {}", hex(&sha256(bytes))));
    } else {
        // Only the second bank has no ILA, and the firmware writes nothing past the region.
        let (start, last) = (IMAGE_SIZE + ILA_REGION.start, IMAGE_SIZE + ILA_REGION.end - 1);
        lines.push("  image without ILA: selector sector occupies its space".to_owned());
        lines.push(format!("  SHA-256    {} ({start:#08x}..{last:#08x})", hex(&sha256(&bytes[ILA_REGION]))));
    }
    lines.push(format!("  ILA sum    {:#04x} (expected 0x00)", ila_image_checksum8(bytes)));
    lines.push(format!("  CRC-32     {}", summary.slot_crcs()?));
    lines.push(format!("  SANDMAN    {}", summary::versions(summary.header)));
    if !summary.has_ila {
        let tail = summary.tail_header.map_or_else(|| "none".to_owned(), summary::versions);
        lines.push(format!("  SANDMAN    {tail} (tail @ 0x7f0000)"));
    }
    lines.push(subsystem(&summary.boot_cfg.pcie));
    lines.extend(summary::boot_cfg_tables(summary));
    if let Some(wcs) = summary.flash_wcs {
        lines.push(format!("  Flash WCS  {}", format_flash_wcs(wcs)));
    }
    lines.push(format!("  CPQ_LZH containers: {}", summary.containers.len()));
    Ok(lines.join("\n"))
}

/// Returns the line about the subsystem. The block is the same for the whole family, so it does not tell the board.
fn subsystem(pcie: &PcieConfig) -> String {
    format!("  subsystem {} (boot_cfg default; ILA overrides actual ID)", summary::subsystem(pcie))
}

/// Returns the text about the image.
pub(crate) fn describe<'a>(bytes: &'a [u8], image: &FirmwareImage<'a>) -> String {
    let mut lines = vec![
        format!("Size:         {} B", bytes.len()),
        format!("SHA-256:      {}", hex(&sha256(bytes))),
        format!("ILA checksum: {:#04x} (0x010000..0x390000, expected 0x00)", ila_image_checksum8(bytes)),
    ];

    lines.push("\nSANDMAN".to_owned());
    for header in image.sandman() {
        lines.push(format!("  {:#08x}  BB={} FW={}", header.offset, header.boot_block, header.firmware));
    }

    let pcie = image.pcie();
    lines.push("\nboot_cfg PCIe @ 0x281060".to_owned());
    lines.push(format!("  device {:04x}:{:04x}", pcie.vendor_id, pcie.device_id));
    lines.push(subsystem(pcie));
    for (index, mask) in pcie.bar_masks.iter().enumerate() {
        lines.push(format!("  BAR{index}   {mask:#010x}"));
    }
    lines.push(format!("  ExpROM {:#010x}", pcie.exp_rom_mask));
    lines.push(format!(
        "  class/rev {:#010x} ({})",
        pcie.class_rev,
        summary::format_pci_class_be(pcie.class_code_be())
    ));
    lines.push(format!("  flags {:#04x}, capabilities {:#04x}", pcie.flags, pcie.caps_bitmap));
    lines.push(format!("  default MSI-X vector {:#04x} (0x280084)", pcie.default_msix_vector));
    lines.push(format!("  CfgTable BAR offset {:#04x} (0x280085)", pcie.cfg_table_bar_offset));

    lines.push("\nboot_cfg ATU".to_owned());
    for (index, window) in pcie.outbound_atu.iter().enumerate() {
        let OutboundAtuWindow { axi_addr, pci_addr, mask, attr } = window;
        lines.push(format!(
            "  outbound {index}  AXI {axi_addr:#018x} -> PCI {pci_addr:#018x}  mask {mask:#018x}  attr {attr:#010x}"
        ));
    }
    for (index, window) in pcie.inbound_atu.iter().enumerate() {
        lines.push(format!("  inbound {index}   {}", inbound(window)));
    }
    lines.push(format!("  ExpROM      {}", inbound(&pcie.exp_rom_atu)));

    lines.push("\nboot_cfg: tables".to_owned());
    lines.extend(summary::boot_cfg_tables(&Summary::of_image(bytes, image)));

    lines.push("\nOption ROM".to_owned());
    for rom in image.option_rom() {
        lines.push(format_option_rom_line(rom));
    }

    if let Some(wcs) = image.flash_wcs {
        lines.push(format!("\nFlash WCS @ {FLASH_WCS_OFFSET:#08x}"));
        if wcs.has_rev1 {
            lines.push(format!("  rev1 (Rev B)  CRC-32 {:#010x}", wcs.rev1_crc32));
        }
        if wcs.has_rev2 {
            lines.push(format!("  rev2 (Rev C)  CRC-32 {:#010x}", wcs.rev2_crc32));
        }
    }

    lines.push("\ncinfo @ 0x00ea20".to_owned());
    for entry in image.cinfo() {
        let encoding = match entry.encoding {
            CinfoEncoding::Stored => "uncompressed",
            CinfoEncoding::Lzss => "GHS-LZSS",
        };
        let (offset, length) = (entry.offset, entry.blob.len());
        lines.push(format!("  {offset:#08x}  {length:>7} B  -> {:#010x}  {encoding}", entry.destination));
    }

    lines.push("\nCPQ_LZH".to_owned());
    for container in image.containers() {
        let (offset, name, size) = (container.offset(), container.name(), container.unpacked_size());
        lines.push(format!("  {offset:#08x}  {size:>7} B  {name:<12}  meta {}", hex(&container.meta())));
    }
    lines.join("\n")
}

/// Returns the text describing a standalone PCI Option ROM file.
pub(crate) fn describe_option_rom(bytes: &[u8], chain: &[OptionRomImage]) -> String {
    let mut lines = vec![
        format!("Size:    {} B (images: {})", bytes.len(), chain.len()),
        format!("SHA-256: {}", hex(&sha256(bytes))),
        "\nOption ROM".to_owned(),
    ];
    for rom in chain {
        lines.push(format_option_rom_line(rom));
    }
    lines.join("\n")
}

/// Formats one Option ROM image line for `inspect` and `inspect-rom`.
pub(crate) fn format_option_rom_line(rom: &OptionRomImage) -> String {
    let details = format_option_rom_details(rom);
    let (vendor, device) = (rom.vendor_id, rom.device_id);
    format!("  {:#08x}  {:>7} B  {vendor:04x}:{device:04x}  {details}", rom.offset, rom.length)
}

/// Formats a compact one-line summary of an Option ROM chain for `verify` and `build-hba-image`.
pub(crate) fn option_rom_summary(chain: &[OptionRomImage]) -> String {
    chain
        .iter()
        .map(|rom| {
            format!(
                "{} ({} B, {:04x}:{:04x})",
                format_option_rom_details(rom),
                rom.length,
                rom.vendor_id,
                rom.device_id
            )
        })
        .collect::<Vec<_>>()
        .join("; ")
}

fn format_option_rom_details(rom: &OptionRomImage) -> String {
    let class_tag = rom.has_class_code().then(|| format!("class {}", summary::format_pci_class_pcir(rom.class_code)));
    match rom.code_type {
        CodeType::X86 => {
            let mut parts = Vec::new();
            if let Some(ok) = rom.checksum_ok {
                parts.push(if ok { "checksum OK".to_owned() } else { "checksum != 0x00".to_owned() });
            }
            if let Some(bcv) = rom.pnp_bcv {
                parts.push(format!("$PnP BCV {bcv:#06x}"));
            }
            if let Some(tag) = class_tag {
                parts.push(tag);
            }
            if parts.is_empty() { "x86 Legacy".to_owned() } else { format!("x86 Legacy ({})", parts.join(", ")) }
        }
        CodeType::Efi => {
            let head = match rom.efi_machine {
                Some(machine) => format!("EFI {machine}"),
                None => "EFI".to_owned(),
            };
            let mut parts = Vec::new();
            if let Some(subsystem) = rom.efi_subsystem {
                parts.push(format!("subsystem {}", efi_subsystem_name(subsystem)));
            }
            if let Some(compression) = rom.efi_compression {
                parts.push(efi_compression_name(compression));
            }
            if let Some(tag) = class_tag {
                parts.push(tag);
            }
            if parts.is_empty() { head } else { format!("{head} ({})", parts.join(", ")) }
        }
        CodeType::Other(code) => match class_tag {
            Some(tag) => format!("type {code:#04x} ({tag})"),
            None => format!("type {code:#04x}"),
        },
    }
}

fn efi_subsystem_name(subsystem: u16) -> String {
    match subsystem {
        10 => "10 (Application)".to_owned(),
        11 => "11 (Boot Service Driver)".to_owned(),
        12 => "12 (Runtime Driver)".to_owned(),
        other => other.to_string(),
    }
}

fn efi_compression_name(compression: u16) -> String {
    match compression {
        0 => "uncompressed".to_owned(),
        1 => "compressed (EFI 1.1)".to_owned(),
        other => format!("compression {other}"),
    }
}

/// Formats a compact one-line summary of a validated flash-resident WCS package.
pub(crate) fn format_flash_wcs(wcs: FlashWcsInfo) -> String {
    let mut parts = Vec::new();
    if wcs.has_rev1 {
        parts.push(format!("rev1 CRC-32 {:#010x}", wcs.rev1_crc32));
    }
    if wcs.has_rev2 {
        parts.push(format!("rev2 CRC-32 {:#010x}", wcs.rev2_crc32));
    }
    if parts.is_empty() { "no tables".to_owned() } else { parts.join(", ") }
}

fn inbound(window: &InboundAtuWindow) -> String {
    format!("AXI {:#018x}  mask {:#010x}", window.axi_addr, window.mask)
}

/// Returns the bytes as lowercase hexadecimal digits.
pub(crate) fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}
