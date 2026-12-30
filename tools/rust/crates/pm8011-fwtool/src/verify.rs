//! The checks of an image whose headers are valid: checksums, the tables of `boot_cfg`, unpacking and the contents of
//! the components.

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{
    BootCfg, FLASH_WCS_OFFSET, FirmwareImage, IlaCore, OptionRomImage, SlotCrcReport, SlotLayout,
    validate_ila_elf_with_unpack, verify_slot_crc,
};

use crate::{inspect, summary};

const ELF: &[u8] = b"\x7fELF";
/// What the version of the ILA follows in its strings.
const ILA_VERSION: &[u8] = b"PMC ILA: ILA version: ";

/// The containers the boot chain needs and what their data starts with; `orca.tmp` has no signature. The programs of
/// the FFR mode also go through the checks of the ILA.
const COMPONENTS: [(&str, &[u8]); 8] = [
    ("firmware.stp", ELF),
    ("HOSTINIT.TMP", b"\x55\xaa"),
    ("orca.tmp", b""),
    ("aap2.mem", ELF),
    ("aap2_zmr.mem", ELF),
    ("aap1.mem", ELF),
    ("aap1_zmr.mem", ELF),
    ("flash.tmp", b"Flashlight FPGA "),
];

/// The results of the checks.
#[derive(Default)]
pub(crate) struct Report {
    /// A line about each check.
    pub(crate) text: String,
    /// The number of failed checks.
    pub(crate) failures: usize,
}

impl Report {
    /// Adds the result of a check: a note about the success or the reason of the failure.
    fn add(&mut self, what: &str, result: Result<String, String>) {
        let (mark, note) = match result {
            Ok(note) => ("OK  ", note),
            Err(reason) => {
                self.failures += 1;
                ("FAIL", reason)
            }
        };
        self.text.push_str(&format!("[{mark}] {what}: {note}\n"));
    }
}

/// Checks everything in the image that its parsing does not.
pub(crate) fn check(bytes: &[u8], image: &FirmwareImage<'_>) -> Report {
    let mut report = Report::default();
    report.add("headers", Ok("SANDMAN, boot_cfg, Option ROM, cinfo".to_owned()));
    let sum = ila_image_checksum8(bytes);
    let sum_note = format!("{sum:#04x}");
    report.add("ILA checksum", if sum == 0 { Ok(sum_note) } else { Err(sum_note + ", expected 0x00") });
    let layout = SlotLayout::of_image(bytes);
    for slot in layout.slots() {
        let result = verify_slot_crc(bytes, slot).map_err(|error| error.to_string());
        report.add(&format!("slot {} CRC-32", slot.name), result.and_then(check_crc));
    }
    let slots = layout.verify_boot_cfg().map(|()| "aap1.mem, aap2.mem, firmware.stp".to_owned());
    report.add("boot_cfg slot table", slots.map_err(|error| error.to_string()));
    let boot_cfg = image.boot_cfg();
    report.add("initstring", check_initstring(boot_cfg));
    report.add("CLD tables", check_cld(boot_cfg));
    report.add("Option ROM", check_option_rom(image.option_rom(), boot_cfg.pcie.class_code_be()));
    if let Some(wcs) = image.flash_wcs {
        report.add(&format!("Flash WCS ({FLASH_WCS_OFFSET:#08x})"), Ok(inspect::format_flash_wcs(wcs)));
    }

    for container in image.containers() {
        let name = container.name().as_str();
        let result = container.decompress().map_err(|error| error.to_string());
        report.add(name, result.and_then(|(data, _)| check_contents(name, &data, boot_cfg)));
    }
    for (name, _) in COMPONENTS {
        if !image.containers().iter().any(|container| container.name().as_str() == name) {
            report.add(name, Err("container not found in image".to_owned()));
        }
    }

    for (index, entry) in image.cinfo().iter().enumerate() {
        let result = entry.unpack().map_err(|error| error.to_string());
        report.add(&format!("cinfo[{index}]"), result.map(|data| format!("{} B", data.len())));
    }
    // The strings of the ILA, its version among them, are in the last blob.
    let [.., strings] = image.cinfo();
    let strings = strings.unpack().map_err(|_| "failed to unpack ILA strings".to_owned());
    report.add("ILA version", strings.and_then(|strings| ila_version(&strings)));
    report
}

fn check_crc(SlotCrcReport { stored, actual }: SlotCrcReport) -> Result<String, String> {
    if stored == actual {
        Ok(format!("{actual:#010x}"))
    } else {
        Err(format!("{actual:#010x}, trailer has {stored:#010x}"))
    }
}

/// Checks that the initstring is whole and has records: without them the ILA and the cores set up no registers.
fn check_initstring(boot_cfg: &BootCfg<'_>) -> Result<String, String> {
    let is_valid = boot_cfg.initstring.as_ref().is_ok_and(|initstring| !initstring.keys.is_empty());
    let text = summary::initstring(boot_cfg);
    if is_valid { Ok(text) } else { Err(text) }
}

/// Checks that all four tables have their mark.
fn check_cld(boot_cfg: &BootCfg<'_>) -> Result<String, String> {
    let text = summary::cld(boot_cfg);
    if boot_cfg.cld.iter().all(Option::is_some) { Ok(text) } else { Err(text) }
}

/// Checks that every Legacy x86 Option ROM in the chain has a valid 8-bit checksum and every non-zero `PCIR` class
/// code matches `boot_cfg`.
fn check_option_rom(chain: &[OptionRomImage], boot_cfg_class_be: [u8; 3]) -> Result<String, String> {
    let text = inspect::option_rom_summary(chain);
    if chain.iter().any(|rom| rom.checksum_ok == Some(false)) {
        return Err(text);
    }
    if boot_cfg_class_be != [0, 0, 0] {
        for rom in chain {
            if rom.has_class_code() && rom.class_code_be() != boot_cfg_class_be {
                return Err(format!(
                    "{text}; PCIR class {} does not match boot_cfg {}",
                    summary::format_pci_class_pcir(rom.class_code),
                    summary::format_pci_class_be(boot_cfg_class_be)
                ));
            }
        }
    }
    Ok(text)
}

/// Checks that the component starts as it should and, for a program of the FFR mode, that the ILA would load it through
/// the buffer of `boot_cfg`.
fn check_contents(name: &str, data: &[u8], boot_cfg: &BootCfg<'_>) -> Result<String, String> {
    let signature = COMPONENTS.iter().find(|component| component.0 == name).map_or(b"".as_slice(), |found| found.1);
    if !data.starts_with(signature) {
        return Err(format!("data does not start with \"{}\"", signature.escape_ascii()));
    }
    if let Some(core) = [IlaCore::Aap1, IlaCore::Aap2, IlaCore::Iop].into_iter().find(|core| core.container() == name) {
        validate_ila_elf_with_unpack(data, core, boot_cfg.unpack_buffer(core))
            .map_err(|error| format!("cannot be loaded by ILA: {error}"))?;
    }
    Ok(format!("{} B", data.len()))
}

/// Returns the version among the strings of the ILA: printable ASCII up to the end of the line or of the string.
fn ila_version(strings: &[u8]) -> Result<String, String> {
    let prefix = ILA_VERSION.escape_ascii();
    let start = strings.windows(ILA_VERSION.len()).position(|window| window == ILA_VERSION);
    let start = start.ok_or_else(|| format!("missing string \"{prefix}\""))? + ILA_VERSION.len();
    let version = strings[start..].split(|byte| matches!(byte, b'\0' | b'\r' | b'\n')).next().unwrap_or_default();
    let is_printable = version.iter().all(|byte| matches!(byte, b' '..=b'~'));
    if !is_printable || version.trim_ascii().is_empty() {
        return Err(format!("no version after \"{prefix}\""));
    }
    Ok(version.escape_ascii().to_string())
}

#[cfg(test)]
mod tests {
    use pm8011_image::{CodeType, OptionRomImage, PciClass};

    use super::{check_option_rom, ila_version};

    #[test]
    fn option_rom_check_fails_when_any_legacy_checksum_is_bad_or_class_mismatches() {
        let rom = |code_type, class_code, checksum_ok| OptionRomImage {
            offset: 0x34_0000,
            length: 1024,
            vendor_id: 0x103c,
            device_id: 0x323a,
            class_code,
            code_type,
            efi_machine: None,
            efi_subsystem: None,
            efi_compression: None,
            checksum_ok,
            pnp_bcv: None,
        };
        let raid = PciClass::Raid.class_code_pcir();
        let sas = PciClass::Sas.class_code_pcir();
        // Stock 6.64 pattern: Legacy RAID + EFI 00:00:00 against boot_cfg RAID.
        assert!(
            check_option_rom(
                &[rom(CodeType::X86, raid, Some(true)), rom(CodeType::Efi, [0, 0, 0], None)],
                PciClass::Raid.class_code_be()
            )
            .is_ok()
        );
        // HBA SAS pattern: Legacy SAS + EFI SAS against boot_cfg SAS.
        assert!(
            check_option_rom(
                &[rom(CodeType::X86, sas, Some(true)), rom(CodeType::Efi, sas, None)],
                PciClass::Sas.class_code_be()
            )
            .is_ok()
        );
        // Bad checksum fails.
        let err = check_option_rom(
            &[rom(CodeType::X86, sas, Some(false)), rom(CodeType::Efi, sas, None)],
            PciClass::Sas.class_code_be(),
        )
        .unwrap_err();
        assert!(err.contains("checksum != 0x00"), "{err}");
        // Mismatched PCIR vs boot_cfg class fails.
        let err = check_option_rom(
            &[rom(CodeType::X86, sas, Some(true)), rom(CodeType::Efi, sas, None)],
            PciClass::Raid.class_code_be(),
        )
        .unwrap_err();
        assert!(err.contains("PCIR class 01:07:00 SAS does not match boot_cfg 01:04:00 RAID"), "{err}");
    }

    #[test]
    fn the_ila_version_is_printable_and_ends_with_its_line() {
        let absent = "missing string \"PMC ILA: ILA version: \"";
        let empty = "no version after \"PMC ILA: ILA version: \"";
        let cases: [(&[u8], Result<&str, &str>); 9] = [
            (b"\0PMC ILA: ILA version: 02.31\r\nmore", Ok("02.31")),
            (b"PMC ILA: ILA version: 03.00-rc1\nmore", Ok("03.00-rc1")),
            (b"PMC ILA: ILA version: 7\0more", Ok("7")),
            (b"PMC ILA: ILA version: 02.31", Ok("02.31")),
            (b"PMC ILA: ILA version:", Err(absent)),
            (b"PMC ILA: ILA version: ", Err(empty)),
            (b"PMC ILA: ILA version: \r\n02.31", Err(empty)),
            (b"PMC ILA: ILA version:  \n", Err(empty)),
            (b"PMC ILA: ILA version: 02\x1b[31\n", Err(empty)),
        ];
        for (strings, expected) in cases {
            let expected = expected.map(str::to_owned).map_err(str::to_owned);
            assert_eq!(ila_version(strings), expected, "{}", strings.escape_ascii());
        }
    }
}
