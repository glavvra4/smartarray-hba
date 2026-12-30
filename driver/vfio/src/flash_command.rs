//! The commands `bmic-dump` and `bmic-flash`: the files and the text for the human around [`crate::bmic`].

use std::fs::{self, File};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::{error, fmt};

use pm8011_image::checksum::ila_image_checksum8;
use pm8011_image::{BankSelector, BankState, FirmwareImage, FlashDump, sha256, verify_checksums};

use crate::bmic::{self, BmicError, BmicTransport, EmbeddedPolicy, IlaPolicy, SgBmicDevice};

/// Why a command fails. The cause is part of the text, so [`error::Error::source`] does not repeat it.
#[derive(Debug)]
pub(crate) enum FlashCommandError {
    /// The file of the device cannot be opened.
    Device { path: PathBuf, source: io::Error },
    /// The image cannot be read.
    Read { path: PathBuf, source: io::Error },
    /// The dump cannot be created or written; most often the file already exists.
    Write { path: PathBuf, source: io::Error },
    /// The text cannot be printed.
    Output(io::Error),
    /// The controller refuses, or the flash or the image is not as it must be.
    Bmic(BmicError),
    /// The dump cannot be described.
    Dump(pm8011_image::Error),
}

impl fmt::Display for FlashCommandError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Device { path, source } => write!(f, "failed to open device {path:?}: {source}"),
            Self::Read { path, source } => write!(f, "failed to read {path:?}: {source}"),
            Self::Write { path, source } => write!(f, "failed to write {path:?}: {source}"),
            Self::Output(source) => write!(f, "output error: {source}"),
            Self::Bmic(error) => write!(f, "{error}"),
            Self::Dump(error) => write!(f, "{error}"),
        }
    }
}

impl error::Error for FlashCommandError {}

impl From<BmicError> for FlashCommandError {
    fn from(error: BmicError) -> Self {
        Self::Bmic(error)
    }
}

/// Opens the controller.
pub(crate) fn open(path: &Path) -> Result<SgBmicDevice, FlashCommandError> {
    SgBmicDevice::open(path).map_err(|source| FlashCommandError::Device { path: path.to_owned(), source })
}

/// Writes the whole flash to a new file and describes it.
///
/// The file is created before the flash is read, so an existing one costs no time. After a failure there is no file. A
/// device that is no PM8011 gets no vendor command.
pub(crate) fn dump<T: BmicTransport>(
    transport: &mut T,
    output: &Path,
    out: &mut impl Write,
) -> Result<(), FlashCommandError> {
    let failed = |source| FlashCommandError::Write { path: output.to_owned(), source };
    let mut file = File::options().write(true).create_new(true).open(output).map_err(failed)?;
    let read =
        bmic::verify_controller(transport, EmbeddedPolicy::Allow).and_then(|()| bmic::dump_flash_8mib(transport));
    let dumped = read.map_err(FlashCommandError::from).and_then(|(running, bytes)| {
        file.write_all(&bytes).and_then(|()| file.sync_all()).map_err(failed)?;
        Ok((running, bytes))
    });
    let (running, bytes) = dumped.inspect_err(|_| {
        // The failure to report is the first one.
        let _ = fs::remove_file(output);
    })?;

    let summary = describe_dump(&bytes).map_err(FlashCommandError::Dump)?;
    let digest = hex(&sha256(&bytes));
    let lines = [
        format!("Dump:          {output:?}, {} B", bytes.len()),
        format!("SHA-256:       {digest}"),
        format!("Running bank:  {running}"),
        summary,
    ];
    print(out, &lines.join("\n"))
}

/// Validates the image file first, opens `/dev/sg*` only afterwards, and writes to the inactive bank.
pub(crate) fn flash_path(
    device_path: &Path,
    image: &Path,
    ila: IlaPolicy,
    embedded: EmbeddedPolicy,
    out: &mut impl Write,
) -> Result<(), FlashCommandError> {
    let bytes = read_and_validate_image(image)?;
    let mut device = open(device_path)?;
    flash_bytes(&mut device, image, &bytes, ila, embedded, out)
}

fn read_and_validate_image(image: &Path) -> Result<Vec<u8>, FlashCommandError> {
    let bytes = fs::read(image).map_err(|source| FlashCommandError::Read { path: image.to_owned(), source })?;
    FirmwareImage::parse(&bytes)
        .and_then(|_| verify_checksums(&bytes))
        .map_err(|err| FlashCommandError::Bmic(BmicError::Image(err)))?;
    Ok(bytes)
}

/// Writes the image to the bank the firmware does not run from. The image is validated before touching the device.
#[cfg_attr(not(test), allow(dead_code))]
pub(crate) fn flash<T: BmicTransport>(
    transport: &mut T,
    image: &Path,
    ila: IlaPolicy,
    embedded: EmbeddedPolicy,
    out: &mut impl Write,
) -> Result<(), FlashCommandError> {
    let bytes = read_and_validate_image(image)?;
    flash_bytes(transport, image, &bytes, ila, embedded, out)
}

fn flash_bytes<T: BmicTransport>(
    transport: &mut T,
    image: &Path,
    bytes: &[u8],
    ila: IlaPolicy,
    embedded: EmbeddedPolicy,
    out: &mut impl Write,
) -> Result<(), FlashCommandError> {
    bmic::verify_controller(transport, embedded)?;
    let running = bmic::detect_active_bank(transport)?;
    let (target, range) = (running.other(), running.other().written_range());
    let last = range.end - 1;
    let boot_block = match ila {
        IlaPolicy::Keep => "preserved, mismatching bootblock will be rejected",
        IlaPolicy::AllowChange => "MAY BE OVERWRITTEN, no backup copy exists",
    };
    let digest = hex(&sha256(bytes));
    let plan = [
        format!("Image:         {image:?}, {} B, SHA-256 {digest}", bytes.len()),
        format!("Running bank:  {running}"),
        format!("Writing:       bank {target}, {:#08x}..{last:#08x}", range.start),
        format!("ILA bootblock: {boot_block}"),
        "Do not interrupt or power off until complete (up to 3 minutes)".to_owned(),
    ];
    print(out, &plan.join("\n"))?;

    let report = bmic::flash_inactive_bank(transport, bytes, ila)?;
    let (before, after) = (report.active_bank_before, report.active_bank_after);
    print(
        out,
        &format!("Wrote bank {}, selected bank: {before} -> {after} (effective on next start)", report.target_bank),
    )
}

/// Returns the lines about the selector and both banks.
fn describe_dump(bytes: &[u8]) -> Result<String, pm8011_image::Error> {
    let dump = FlashDump::parse(bytes)?;
    let (first, second) = FlashDump::split_banks(bytes)?;
    let selector = match dump.selector() {
        BankSelector::First => "0x01 (bank 1)".to_owned(),
        BankSelector::Second => "0x02 (bank 2)".to_owned(),
        BankSelector::Other(byte) => format!("{byte:#04x} (neither 1 nor 2)"),
    };
    let [first_state, second_state] = dump.banks();
    let (first, second) = (describe_bank(first, first_state), describe_bank(second, second_state));
    Ok(format!("Bank selector: {selector}\nBank 1:        {first}\nBank 2:        {second}"))
}

fn describe_bank(bytes: &[u8], state: &BankState<'_>) -> String {
    match state {
        BankState::Valid(image) => {
            let [header, _] = image.sandman();
            let sum = ila_image_checksum8(bytes);
            format!("image BB={} FW={}, ILA checksum {sum:#04x}", header.boot_block, header.firmware)
        }
        // The second bank never has a boot block after a write of the stock firmware: the selector is in its place.
        BankState::SecondBank(bank) => {
            let header = bank.header();
            let sum = ila_image_checksum8(bytes);
            format!("image without ILA BB={} FW={}, ILA checksum {sum:#04x}", header.boot_block, header.firmware)
        }
        BankState::Erased => "erased".to_owned(),
        BankState::Invalid(error) => {
            format!("not a full image: {error}; ILA checksum {:#04x}", ila_image_checksum8(bytes))
        }
    }
}

fn hex(bytes: &[u8]) -> String {
    bytes.iter().map(|byte| format!("{byte:02x}")).collect()
}

fn print(out: &mut impl Write, text: &str) -> Result<(), FlashCommandError> {
    writeln!(out, "{text}").and_then(|()| out.flush()).map_err(FlashCommandError::Output)
}

#[cfg(test)]
mod tests {
    use std::path::{Path, PathBuf};
    use std::{env, fs, process};

    use super::{FlashCommandError, dump, flash};
    use crate::bmic::mock::{MockBmicDevice, image};
    use crate::bmic::{Bank, BmicError, ControllerInquiry, EmbeddedPolicy, IlaPolicy, PciIds};

    /// A directory of one test, removed with it.
    struct Workdir(PathBuf);

    impl Workdir {
        fn new(test: &str) -> Self {
            let path = env::temp_dir().join(format!("pm8011-vfio-{test}-{}", process::id()));
            fs::create_dir(&path).unwrap();
            Self(path)
        }
    }

    impl Drop for Workdir {
        fn drop(&mut self) {
            // A leftover in the temporary directory is no reason to fail.
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn text(out: Vec<u8>) -> String {
        String::from_utf8(out).unwrap()
    }

    #[test]
    fn a_dump_is_written_to_a_new_file_and_described() {
        let dir = Workdir::new("dump");
        let path = dir.0.join("dump.bin");
        let mut device = MockBmicDevice::new(Bank::First);
        let mut out = Vec::new();
        dump(&mut device, &path, &mut out).unwrap();
        assert!(fs::read(&path).unwrap() == device.flash);
        let digest = super::hex(&pm8011_image::sha256(&device.flash));
        let expected = format!(
            "Dump:          {path:?}, 8388608 B\nSHA-256:       {digest}\nRunning bank:  1\n\
             Bank selector: 0x01 (bank 1)\nBank 1:        image BB=2.00 FW=6.63, ILA checksum 0x00\n\
             Bank 2:        not a full image: missing SANDMAN header with BB and FW versions @ 0x010000; \
             ILA checksum 0x00\n"
        );
        assert_eq!(text(out), expected);

        let commands = device.commands.len();
        fs::write(&path, b"mine").unwrap();
        let error = dump(&mut device, &path, &mut Vec::new()).unwrap_err();
        assert!(matches!(error, FlashCommandError::Write { .. }), "{error}");
        assert_eq!((fs::read(&path).unwrap().as_slice(), device.commands.len()), (&b"mine"[..], commands));
    }

    #[test]
    fn a_second_bank_with_the_selector_in_place_of_the_ila_is_an_image() {
        let mut flash = image().repeat(2);
        flash[0x40_0000..0x41_0000].fill(0xff);
        flash[0x40_0000] = 2;
        let expected = "Bank selector: 0x02 (bank 2)\nBank 1:        image BB=2.00 FW=6.63, ILA checksum 0x00\n\
                        Bank 2:        image without ILA BB=2.00 FW=6.63, ILA checksum 0x00";
        assert_eq!(super::describe_dump(&flash), Ok(expected.to_owned()));
    }

    #[test]
    fn a_failed_dump_leaves_no_file() {
        let dir = Workdir::new("failed-dump");
        let path = dir.0.join("dump.bin");
        let mut device = MockBmicDevice::new(Bank::First);
        device.failing = vec![100];
        let error = dump(&mut device, &path, &mut Vec::new()).unwrap_err();
        assert!(matches!(error, FlashCommandError::Bmic(BmicError::Command { .. })), "{error}");
        assert!(!path.exists());
    }

    #[test]
    fn a_dump_takes_an_embedded_controller_but_no_foreign_device() {
        let dir = Workdir::new("dump-check");
        let path = dir.0.join("dump.bin");
        let mut foreign = MockBmicDevice::new(Bank::First);
        foreign.pci_ids = Some(PciIds { vendor: 0x1000, device: 0x0072, subsys_vendor: 0x1000, subsys_device: 0x3020 });
        let error = dump(&mut foreign, &path, &mut Vec::new()).unwrap_err();
        assert!(matches!(error, FlashCommandError::Bmic(BmicError::WrongPciDevice { .. })), "{error}");
        assert!(foreign.commands.is_empty() && !path.exists());

        let mut embedded = MockBmicDevice::new(Bank::First);
        embedded.pci_ids =
            Some(PciIds { vendor: 0x103c, device: 0x323a, subsys_vendor: 0x103c, subsys_device: 0x3245 });
        embedded.inquiry = Some(ControllerInquiry { vendor: "HP".to_owned(), product: "P410i".to_owned() });
        dump(&mut embedded, &path, &mut Vec::new()).unwrap();
        assert!(fs::read(&path).unwrap() == embedded.flash);
    }

    #[test]
    fn the_plan_comes_before_the_result() {
        let dir = Workdir::new("flash");
        let path = dir.0.join("image.bin");
        fs::write(&path, image()).unwrap();
        let mut device = MockBmicDevice::new(Bank::Second);
        let mut out = Vec::new();
        flash(&mut device, &path, IlaPolicy::Keep, EmbeddedPolicy::Refuse, &mut out).unwrap();
        let digest = super::hex(&pm8011_image::sha256(&image()));
        let expected = format!(
            "Image:         {path:?}, 4194304 B, SHA-256 {digest}\n\
             Running bank:  2\nWriting:       bank 1, 0x010000..0x38ffff\n\
             ILA bootblock: preserved, mismatching bootblock will be rejected\n\
             Do not interrupt or power off until complete (up to 3 minutes)\n\
             Wrote bank 1, selected bank: 2 -> 1 (effective on next start)\n"
        );
        assert_eq!(text(out), expected);
    }

    #[test]
    fn an_absent_or_invalid_image_gets_no_command() {
        let mut device = MockBmicDevice::new(Bank::First);
        let error =
            flash(&mut device, Path::new("/nonexistent"), IlaPolicy::Keep, EmbeddedPolicy::Refuse, &mut Vec::new())
                .unwrap_err();
        assert!(matches!(error, FlashCommandError::Read { .. }), "{error}");
        assert!(device.commands.is_empty());

        let dir = Workdir::new("invalid-image");
        let bad = dir.0.join("bad.bin");
        fs::write(&bad, b"not a firmware image").unwrap();
        let mut out = Vec::new();
        let error = flash(&mut device, &bad, IlaPolicy::Keep, EmbeddedPolicy::Refuse, &mut out).unwrap_err();
        assert!(matches!(error, FlashCommandError::Bmic(BmicError::Image(_))), "{error}");
        assert!(device.commands.is_empty() && out.is_empty());
    }

    #[test]
    fn embedded_p410i_and_foreign_sg_devices_are_refused_before_writes() {
        let dir = Workdir::new("embedded");
        let path = dir.0.join("image.bin");
        fs::write(&path, image()).unwrap();

        let mut foreign = MockBmicDevice::new(Bank::First);
        foreign.inquiry = Some(ControllerInquiry { vendor: "DELL".to_owned(), product: "PERC H710".to_owned() });
        let err = flash(&mut foreign, &path, IlaPolicy::Keep, EmbeddedPolicy::Refuse, &mut Vec::new()).unwrap_err();
        assert!(matches!(err, FlashCommandError::Bmic(BmicError::NotSmartArray { .. })), "{err}");
        assert!(foreign.commands.is_empty());

        let mut p410i = MockBmicDevice::new(Bank::First);
        p410i.inquiry = Some(ControllerInquiry { vendor: "HP".to_owned(), product: "P410i".to_owned() });
        let err = flash(&mut p410i, &path, IlaPolicy::Keep, EmbeddedPolicy::Refuse, &mut Vec::new()).unwrap_err();
        assert!(matches!(err, FlashCommandError::Bmic(BmicError::EmbeddedController { .. })), "{err}");
        assert!(p410i.commands.is_empty());

        flash(&mut p410i, &path, IlaPolicy::Keep, EmbeddedPolicy::Allow, &mut Vec::new()).unwrap();
    }

    #[test]
    fn bmic_dump_accepts_factory_unset_selector_ff_or_00() {
        for sel in [0x00_u8, 0xff_u8] {
            let dir = Workdir::new(&format!("dump-unset-{sel}"));
            let path = dir.0.join("dump.bin");
            let mut device = MockBmicDevice::new(Bank::First);
            device.flash[0x40_0000] = sel;
            dump(&mut device, &path, &mut Vec::new()).unwrap();
            assert_eq!(fs::read(&path).unwrap().len(), 8 * 1024 * 1024);
        }
    }
}
