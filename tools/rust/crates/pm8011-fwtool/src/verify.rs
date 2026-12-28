//! The checks of an image whose headers are valid: checksums, unpacking and the contents of the components.

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{FIRMWARE_SLOTS, FirmwareImage, SlotCrcReport, verify_boot_cfg_slots, verify_slot_crc};

const ELF: &[u8] = b"\x7fELF";
/// What the version of the ILA follows in its strings.
const ILA_VERSION: &[u8] = b"PMC ILA: ILA version: ";

/// The containers the boot chain needs and what their data starts with; `orca.tmp` has no signature.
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
    for slot in &FIRMWARE_SLOTS {
        let result = verify_slot_crc(bytes, slot).map_err(|error| error.to_string());
        report.add(&format!("slot {} CRC-32", slot.name), result.and_then(check_crc));
    }
    let slots = verify_boot_cfg_slots(&image.boot_cfg().slots);
    let slots = slots.map(|()| "aap1.mem, aap2.mem, firmware.stp".to_owned());
    report.add("boot_cfg slot table", slots.map_err(|error| error.to_string()));

    for container in image.containers() {
        let name = container.name().as_str();
        let result = container.decompress().map_err(|error| error.to_string());
        report.add(name, result.and_then(|(data, _)| check_signature(name, &data)));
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

fn check_signature(name: &str, data: &[u8]) -> Result<String, String> {
    let signature = COMPONENTS.iter().find(|component| component.0 == name).map_or(b"".as_slice(), |found| found.1);
    if data.starts_with(signature) {
        Ok(format!("{} B", data.len()))
    } else {
        Err(format!("data does not start with \"{}\"", signature.escape_ascii()))
    }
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
    use super::ila_version;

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
