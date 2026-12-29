//! The flash of a card with the stock firmware, read and written with the vendor commands BMIC over SCSI generic.
//!
//! The commands and the behavior of the firmware come from the static analysis of `ccissflash` and of the IOP 6.64
//! (`re/firmware-layout/stock-6.64-layout.md`, 3.7). Read (`0xF6`), `0xD3` without a buffer, and inactive-bank write
//! (`0xD2`/`0xF7`) are all confirmed on a live P212.
//!
//! The firmware writes the bank it does not run from and leaves the boot block of the ILA alone only when the new
//! image has the same one. The ILA has no spare copy, so [`flash_inactive_bank`] compares the boot blocks before the
//! first command that writes.

#[cfg(test)]
pub(crate) mod mock;
#[cfg(test)]
mod tests;

use std::fmt;
use std::fs::{self, File, OpenOptions};
use std::io;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::time::Duration;

use pm8011_image::{BOOTBLOCK_SIZE, BoardModel, FLASH_DUMP_SIZE, FirmwareImage, IMAGE_SIZE, sha256, verify_checksums};
use pm8011_proto::board::{PCI_DEVICE, PCI_VENDOR};

use crate::sys::{self, SgDirection};

/// `cdb[0]` of a command that returns data.
const BMIC_READ: u8 = 0x26;
/// `cdb[0]` of a command that takes data or has none.
const BMIC_WRITE: u8 = 0x27;
/// The most data `ccissflash` sends with a command; the reads take as much.
const CHUNK_SIZE: usize = 0x4000;
/// The address of the second bank in the flash.
const SECOND_BANK: u32 = IMAGE_SIZE as u32;
/// How much of the sector with the selector tells it from anything else.
const HEADER: usize = 16;

const TIMEOUT: Duration = Duration::from_secs(60);
/// The firmware erases, writes and compares 3.5 MiB of the flash during one command.
const FLASH_TIMEOUT: Duration = Duration::from_secs(180);

/// The bytes of a command.
pub(crate) type Cdb = [u8; 10];

/// The commands the bench sends, with the values of `cdb[6]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Opcode {
    /// Stops the background activity of the controller.
    PauseBackground = 0x98,
    /// Starts the background activity again.
    ResumeBackground = 0x99,
    /// Adds a part of the image to the buffer of the controller.
    CollectBuffer = 0xd2,
    /// Drops what the buffer has.
    FreeBuffer = 0xd3,
    /// Returns bytes of the flash.
    ReadFlash = 0xf6,
    /// Writes the image of the buffer to the flash.
    FlashFirmware = 0xf7,
}

impl Opcode {
    /// Returns the bytes of the command with the parameter and the length of the data.
    fn cdb(self, param: [u8; 4], transfer_len: u16) -> Cdb {
        let direction = match self {
            Self::ReadFlash => BMIC_READ,
            Self::PauseBackground
            | Self::ResumeBackground
            | Self::CollectBuffer
            | Self::FreeBuffer
            | Self::FlashFirmware => BMIC_WRITE,
        };
        let [p0, p1, p2, p3] = param;
        let [len_high, len_low] = transfer_len.to_be_bytes();
        [direction, 0, p0, p1, p2, p3, self as u8, len_high, len_low, 0]
    }
}

/// A bank of the flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum Bank {
    /// The first 4 MiB; its boot block is the ILA the chip starts with.
    First = 1,
    /// The second 4 MiB; its first sector holds the selector of the bank.
    Second = 2,
}

impl Bank {
    /// Returns the bank the firmware writes when it runs from this one.
    pub(crate) fn other(self) -> Self {
        match self {
            Self::First => Self::Second,
            Self::Second => Self::First,
        }
    }

    /// Returns the addresses of the flash the firmware writes in this bank, the sector of the selector aside.
    pub(crate) fn written_range(self) -> Range<u32> {
        match self {
            Self::First => 0x01_0000..0x39_0000,
            Self::Second => 0x41_0000..0x79_0000,
        }
    }

    /// Returns the bank of the selector.
    fn from_selector(byte: u8) -> Option<Self> {
        match byte {
            1 => Some(Self::First),
            2 => Some(Self::Second),
            _ => None,
        }
    }

    /// Returns the parameter that makes the firmware running from this bank read the address of the flash.
    ///
    /// The firmware adds the start of its own bank and does not check the sum.
    fn read_param(self, address: u32) -> u32 {
        match self {
            Self::First => address,
            Self::Second => address.wrapping_sub(SECOND_BANK),
        }
    }
}

impl fmt::Display for Bank {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        (*self as u8).fmt(f)
    }
}

/// Whether an embedded controller soldered onto the motherboard (e.g. P410i) may be flashed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum EmbeddedPolicy {
    /// Refuse flashing an embedded controller unless explicitly confirmed.
    Refuse,
    /// The operator explicitly confirmed flashing an embedded controller (`--allow-embedded`).
    Allow,
}

/// Whether the image may have another boot block than the flash.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum IlaPolicy {
    /// It may not: nothing is written then.
    Keep,
    /// It may, and the firmware then writes the only copy of the ILA.
    AllowChange,
}

/// Why a command has failed.
#[derive(Debug)]
pub(crate) enum CommandFailure {
    /// The kernel has not passed the command on.
    Io(io::Error),
    /// The device, the adapter or the driver has returned an error.
    Status { status: u8, host: u16, driver: u16, sense: Vec<u8> },
    /// The device has transferred less data than asked for.
    Short { missing: i32 },
}

impl fmt::Display for CommandFailure {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Io(error) => write!(f, "{error}"),
            Self::Status { status, host, driver, sense } => {
                write!(f, "SCSI status {status:#04x}, host {host:#06x}, driver {driver:#06x}, sense {sense:02x?}")
            }
            Self::Short { missing } => write!(f, "{missing} bytes not transferred"),
        }
    }
}

/// Why the flash is not read or written.
#[derive(Debug)]
pub(crate) enum BmicError {
    /// A command has failed.
    Command { opcode: Opcode, failure: CommandFailure },
    /// Neither place has the sector with the selector: the bank the firmware runs from is unknown.
    UnknownBank { at_start: [u8; HEADER], at_second: [u8; HEADER] },
    /// The flash is written already, and the controller has not started from the new bank yet.
    RestartPending { running: Bank, selected: Bank },
    /// The image is not one the ILA would start.
    Image(pm8011_image::Error),
    /// The boot block of the image is another one, first at the offset.
    IlaChanged { offset: usize },
    /// The firmware has not selected the bank it had to write.
    NotSelected { target: Bank, selected: Bank },
    /// The background activity stays stopped; `cause` is the failure before that, if any.
    NotResumed { cause: Option<Box<BmicError>>, failure: Box<BmicError> },
    /// The target `/dev/sg*` does not identify itself as an HPE Smart Array controller.
    NotSmartArray { vendor: String, product: String },
    /// Standard SCSI INQUIRY failed when verifying the controller before writing.
    Inquiry(CommandFailure),
    /// The PCI parent of `/dev/sg*` could not be verified as a PM8011 controller.
    PciLookup(io::Error),
    /// The PCI parent of `/dev/sg*` is not a PM8011 (`103c:323a`) controller.
    WrongPciDevice { vendor: u16, device: u16 },
    /// Refused to flash an embedded controller (such as P410i) without `--allow-embedded`.
    EmbeddedController { product: String },
}

impl fmt::Display for BmicError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Command { opcode, failure } => write!(f, "BMIC {:#04x} ({opcode:?}): {failure}", *opcode as u8),
            Self::UnknownBank { at_start, at_second } => {
                f.write_str("could not determine active bank: ")?;
                write!(f, "offset 0x000000 has {at_start:02x?}, offset 0x400000 has {at_second:02x?}")
            }
            Self::RestartPending { running, selected } => {
                write!(f, "running from bank {running}, but bank {selected} is selected: restart the controller first")
            }
            Self::Image(error) => write!(f, "invalid image, nothing written to flash: {error}"),
            Self::IlaChanged { offset } => {
                f.write_str("ILA bootblock in image differs from flash, ")?;
                write!(f, "first difference at {offset:#08x}; nothing written to flash")
            }
            Self::NotSelected { target, selected } => {
                write!(f, "firmware accepted image, but selected bank {selected} instead of {target}")
            }
            Self::NotResumed { cause, failure } => {
                if let Some(cause) = cause {
                    write!(f, "{cause}; ")?;
                }
                write!(f, "controller background activity remains paused until restart: {failure}")
            }
            Self::NotSmartArray { vendor, product } => {
                write!(f, "device ({vendor} {product}) is not an HPE Smart Array controller; write aborted")
            }
            Self::Inquiry(failure) => {
                write!(f, "failed to verify controller with SCSI INQUIRY: {failure}; write aborted")
            }
            Self::PciLookup(error) => {
                write!(f, "failed to verify sg device PCI IDs in sysfs: {error}; write aborted")
            }
            Self::WrongPciDevice { vendor, device } => write!(
                f,
                "PCI device {vendor:04x}:{device:04x} is not a PM8011 controller ({PCI_VENDOR:04x}:{PCI_DEVICE:04x}); write aborted"
            ),
            Self::EmbeddedController { product } => write!(
                f,
                "detected embedded controller {product}: write refused without --allow-embedded (dump flash first)"
            ),
        }
    }
}

impl std::error::Error for BmicError {}

/// Vendor and product strings from a standard 36-byte SCSI INQUIRY.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ControllerInquiry {
    pub(crate) vendor: String,
    pub(crate) product: String,
}

/// PCI vendor/device and subsystem vendor/device IDs of a controller read from sysfs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct PciIds {
    pub(crate) vendor: u16,
    pub(crate) device: u16,
    pub(crate) subsys_vendor: u16,
    pub(crate) subsys_device: u16,
}

/// Returns whether a board model requires `--allow-embedded` before flashing or switching banks.
///
/// Covers motherboard-soldered controllers (`P410i`) and blade mezzanine controllers (`P711m`, `P712m`).
pub(crate) fn is_guarded_embedded_board(model: BoardModel) -> bool {
    model.is_embedded() || matches!(model, BoardModel::P711m | BoardModel::P712m)
}

/// The way of the commands to a controller.
pub(crate) trait BmicTransport {
    /// Sends a command and waits for its end. Success means that all the data has been transferred.
    fn send(&mut self, cdb: &Cdb, data: SgDirection<'_>, timeout: Duration) -> Result<(), CommandFailure>;

    /// Optionally queries standard SCSI INQUIRY (36 bytes) to identify the controller before writing.
    fn inquiry(&mut self) -> Result<Option<ControllerInquiry>, CommandFailure> {
        Ok(None)
    }

    /// Optionally queries PCI vendor/device and subsystem IDs of the backing controller from sysfs.
    fn pci_ids(&mut self) -> io::Result<Option<PciIds>> {
        Ok(None)
    }
}

/// A controller behind a file of SCSI generic, `/dev/sg0`.
#[derive(Debug)]
pub(crate) struct SgBmicDevice {
    file: File,
    path: PathBuf,
}

impl SgBmicDevice {
    /// Opens the file. No command is sent.
    pub(crate) fn open(path: &Path) -> io::Result<Self> {
        let file = OpenOptions::new().read(true).write(true).open(path)?;
        Ok(Self { file, path: path.to_owned() })
    }
}

/// Resolves the canonical sysfs PCI parent directory of an sg device path (e.g. `/dev/sg0`) and reads its PCI IDs.
fn read_sg_pci_ids_in(sysfs: &Path, dev_path: &Path) -> io::Result<PciIds> {
    let canonical_dev = fs::canonicalize(dev_path).unwrap_or_else(|_| dev_path.to_owned());
    let sg_name = canonical_dev
        .file_name()
        .and_then(|name| name.to_str())
        .filter(|name| name.starts_with("sg") && name.len() > 2 && name[2..].bytes().all(|b| b.is_ascii_digit()))
        .ok_or_else(|| io::Error::other(format!("path {} does not look like a /dev/sgN device", dev_path.display())))?;
    let scsi_dev = fs::canonicalize(sysfs.join("class/scsi_generic").join(sg_name).join("device"))?;
    let pci_dir = find_pci_parent(&scsi_dev).ok_or_else(|| {
        io::Error::other(format!("no parent PCI device directory found in sysfs for {}", scsi_dev.display()))
    })?;
    Ok(PciIds {
        vendor: read_hex_u16(&pci_dir.join("vendor"))?,
        device: read_hex_u16(&pci_dir.join("device"))?,
        subsys_vendor: read_hex_u16(&pci_dir.join("subsystem_vendor"))?,
        subsys_device: read_hex_u16(&pci_dir.join("subsystem_device"))?,
    })
}

/// Walks ancestor directories in sysfs until the enclosing PCI device directory (containing `vendor`, `device`,
/// `subsystem_vendor` and `subsystem_device`) is found.
fn find_pci_parent(start: &Path) -> Option<PathBuf> {
    let mut current = Some(start);
    while let Some(dir) = current {
        if dir.join("vendor").is_file()
            && dir.join("device").is_file()
            && dir.join("subsystem_vendor").is_file()
            && dir.join("subsystem_device").is_file()
        {
            return Some(dir.to_owned());
        }
        current = dir.parent();
    }
    None
}

fn read_hex_u16(path: &Path) -> io::Result<u16> {
    let text = fs::read_to_string(path)?;
    let trimmed = text.trim();
    let digits = trimmed.strip_prefix("0x").or_else(|| trimmed.strip_prefix("0X")).unwrap_or(trimmed);
    u16::from_str_radix(digits, 16)
        .map_err(|_| io::Error::other(format!("invalid hex u16 {trimmed:?} in {}", path.display())))
}

impl BmicTransport for SgBmicDevice {
    fn send(&mut self, cdb: &Cdb, data: SgDirection<'_>, timeout: Duration) -> Result<(), CommandFailure> {
        let mut sense = [0; 64];
        let timeout_ms = u32::try_from(timeout.as_millis()).unwrap_or(u32::MAX);
        let outcome = sys::sg_io(&self.file, cdb, data, &mut sense, timeout_ms).map_err(CommandFailure::Io)?;
        if (outcome.status, outcome.host_status, outcome.driver_status) != (0, 0, 0) {
            return Err(CommandFailure::Status {
                status: outcome.status,
                host: outcome.host_status,
                driver: outcome.driver_status,
                sense: sense[..outcome.sense_len].to_vec(),
            });
        }
        if outcome.residual == 0 { Ok(()) } else { Err(CommandFailure::Short { missing: outcome.residual }) }
    }

    fn inquiry(&mut self) -> Result<Option<ControllerInquiry>, CommandFailure> {
        let cdb: [u8; 6] = [0x12, 0, 0, 0, 36, 0];
        let mut buf = [0_u8; 36];
        let mut sense = [0; 64];
        let timeout_ms = u32::try_from(TIMEOUT.as_millis()).unwrap_or(u32::MAX);
        let outcome = sys::sg_io(&self.file, &cdb, SgDirection::FromDev(&mut buf), &mut sense, timeout_ms)
            .map_err(CommandFailure::Io)?;
        if (outcome.status, outcome.host_status, outcome.driver_status) != (0, 0, 0) {
            return Err(CommandFailure::Status {
                status: outcome.status,
                host: outcome.host_status,
                driver: outcome.driver_status,
                sense: sense[..outcome.sense_len].to_vec(),
            });
        }
        let clean = |bytes: &[u8]| String::from_utf8_lossy(bytes).trim().to_owned();
        Ok(Some(ControllerInquiry { vendor: clean(&buf[8..16]), product: clean(&buf[16..32]) }))
    }

    fn pci_ids(&mut self) -> io::Result<Option<PciIds>> {
        read_sg_pci_ids_in(Path::new("/sys"), &self.path).map(Some)
    }
}

/// Checks via PCI sysfs IDs and SCSI INQUIRY (when supported by the transport) that the device is an HPE Smart Array
/// PM8011 controller and guards embedded controllers (such as P410i) unless `embedded == EmbeddedPolicy::Allow`.
pub(crate) fn verify_controller<T: BmicTransport>(
    transport: &mut T,
    embedded: EmbeddedPolicy,
) -> Result<(), BmicError> {
    if let Some(pci) = transport.pci_ids().map_err(BmicError::PciLookup)? {
        if (pci.vendor, pci.device) != (PCI_VENDOR, PCI_DEVICE) {
            return Err(BmicError::WrongPciDevice { vendor: pci.vendor, device: pci.device });
        }
        let model = BoardModel::from_subsys(pci.subsys_vendor, pci.subsys_device);
        if embedded == EmbeddedPolicy::Refuse && is_guarded_embedded_board(model) {
            let name = model.name().unwrap_or("embedded");
            return Err(BmicError::EmbeddedController {
                product: format!("{name} ({:04x}:{:04x})", pci.subsys_vendor, pci.subsys_device),
            });
        }
    }

    let Some(inq) = transport.inquiry().map_err(BmicError::Inquiry)? else {
        return Ok(());
    };
    let vendor_upper = inq.vendor.to_ascii_uppercase();
    let product_upper = inq.product.to_ascii_uppercase();
    let is_hp = matches!(vendor_upper.as_str(), "HP" | "HPE" | "COMPAQ");
    let is_sa = product_upper.contains("P212")
        || product_upper.contains("P410")
        || product_upper.contains("P411")
        || product_upper.contains("P711")
        || product_upper.contains("P712")
        || product_upper.contains("P812")
        || product_upper.contains("SMART ARRAY");
    if !is_hp || !is_sa {
        return Err(BmicError::NotSmartArray { vendor: inq.vendor, product: inq.product });
    }
    if embedded == EmbeddedPolicy::Refuse
        && (product_upper.contains("P410I") || product_upper.contains("P711M") || product_upper.contains("P712M"))
    {
        return Err(BmicError::EmbeddedController { product: inq.product });
    }
    Ok(())
}

/// Sends a command without a parameter and data.
fn command<T: BmicTransport>(transport: &mut T, opcode: Opcode, timeout: Duration) -> Result<(), BmicError> {
    let sent = transport.send(&opcode.cdb([0; 4], 0), SgDirection::None, timeout);
    sent.map_err(|failure| BmicError::Command { opcode, failure })
}

/// Reads the flash from the address, as the firmware running from the bank sees it.
fn read_flash<T: BmicTransport>(
    transport: &mut T,
    running: Bank,
    address: u32,
    out: &mut [u8],
) -> Result<(), BmicError> {
    let opcode = Opcode::ReadFlash;
    for (chunk, address) in out.chunks_mut(CHUNK_SIZE).zip((address..).step_by(CHUNK_SIZE)) {
        // A chunk is not longer than `CHUNK_SIZE`, which fits.
        let cdb = opcode.cdb(running.read_param(address).to_be_bytes(), chunk.len() as u16);
        let sent = transport.send(&cdb, SgDirection::FromDev(chunk), TIMEOUT);
        sent.map_err(|failure| BmicError::Command { opcode, failure })?;
    }
    Ok(())
}

/// Which bank the firmware runs from, and which one the ILA takes at the next start.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct BankState {
    running: Bank,
    selected: Bank,
}

/// Finds the sector with the selector, whose place in the reads tells the bank the firmware runs from.
///
/// The start is read first: with the second bank running the other place is past the end of the flash, and what such a
/// read does to the controller is not known.
fn bank_state<T: BmicTransport>(transport: &mut T) -> Result<BankState, BmicError> {
    // Both parameters are raw here: only with them does the running bank become known.
    let mut at_start = [0; HEADER];
    read_flash(transport, Bank::First, 0, &mut at_start)?;
    if let Some(selected) = selector(&at_start) {
        return Ok(BankState { running: Bank::Second, selected });
    }
    let mut at_second = [0; HEADER];
    read_flash(transport, Bank::First, SECOND_BANK, &mut at_second)?;
    match selector(&at_second) {
        Some(selected) => Ok(BankState { running: Bank::First, selected }),
        None => Err(BmicError::UnknownBank { at_start, at_second }),
    }
}

/// Returns the bank the sector selects; `None` when the header is not of the sector with the selector.
fn selector(header: &[u8; HEADER]) -> Option<Bank> {
    let [selector, rest @ ..] = header;
    if rest.iter().all(|byte| *byte == 0xff) { Bank::from_selector(*selector) } else { None }
}

/// Returns whether the header looks like a factory/unset selector sector (`0x00` or `0xff` followed by `0xff`).
/// ILA treats any selector other than `0x02` as Bank 1, so `dump_flash_8mib` can safely read from Bank 1.
fn is_unset_selector(header: &[u8; HEADER]) -> bool {
    let [byte, rest @ ..] = header;
    matches!(*byte, 0x00 | 0xff) && rest.iter().all(|b| *b == 0xff)
}

/// Finds the running bank for a read-only dump, tolerating a factory/unset selector (`0x00` or `0xff`) at `0x400000`.
fn detect_dump_bank<T: BmicTransport>(transport: &mut T) -> Result<Bank, BmicError> {
    let mut at_start = [0; HEADER];
    read_flash(transport, Bank::First, 0, &mut at_start)?;
    if selector(&at_start).is_some() {
        return Ok(Bank::Second);
    }
    let mut at_second = [0; HEADER];
    read_flash(transport, Bank::First, SECOND_BANK, &mut at_second)?;
    if selector(&at_second).is_some() || is_unset_selector(&at_second) {
        return Ok(Bank::First);
    }
    Err(BmicError::UnknownBank { at_start, at_second })
}

/// Returns the bank the firmware runs from, when the ILA takes the same one at the next start.
///
/// # Errors
///
/// - [`BmicError::Command`] when the flash cannot be read;
/// - [`BmicError::UnknownBank`] when the selector is not found;
/// - [`BmicError::RestartPending`] when the selector has been changed since the start of the controller.
pub(crate) fn detect_active_bank<T: BmicTransport>(transport: &mut T) -> Result<Bank, BmicError> {
    let BankState { running, selected } = bank_state(transport)?;
    if running == selected { Ok(running) } else { Err(BmicError::RestartPending { running, selected }) }
}

/// Reads the whole flash, the first bank first. Returns the bank the firmware runs from and the 8 MiB.
///
/// A flash that waits for the restart of the controller is read as well: so the written bank can be compared with the
/// image before the start from it.
///
/// # Errors
///
/// [`BmicError::Command`] and [`BmicError::UnknownBank`], as for [`detect_active_bank`].
pub(crate) fn dump_flash_8mib<T: BmicTransport>(transport: &mut T) -> Result<(Bank, Vec<u8>), BmicError> {
    let running = detect_dump_bank(transport)?;
    let mut dump = vec![0; FLASH_DUMP_SIZE];
    read_flash(transport, running, 0, &mut dump)?;
    Ok((running, dump))
}

/// What has been written to the flash.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct FlashReport {
    /// The bank the firmware has run from, and runs from until the restart.
    pub(crate) active_bank_before: Bank,
    /// The bank the ILA takes at the next start.
    pub(crate) active_bank_after: Bank,
    /// The bank that has been written.
    pub(crate) target_bank: Bank,
    /// The SHA-256 of the image.
    pub(crate) sha256: [u8; 32],
}

/// Has the firmware write the image to the bank it does not run from and select that bank.
///
/// Nothing is written until the image, the running bank and the boot block of the ILA have been checked.
///
/// # Errors
///
/// - [`BmicError::Image`] when the image has a wrong structure or checksum;
/// - those of [`detect_active_bank`];
/// - [`BmicError::IlaChanged`] with [`IlaPolicy::Keep`] when the boot blocks differ;
/// - [`BmicError::Command`] when the controller fails a command;
/// - [`BmicError::NotSelected`] when the selector does not name the written bank afterwards;
/// - [`BmicError::NotResumed`] when the background activity cannot be started again.
pub(crate) fn flash_inactive_bank<T: BmicTransport>(
    transport: &mut T,
    image: &[u8],
    ila: IlaPolicy,
) -> Result<FlashReport, BmicError> {
    FirmwareImage::parse(image).map_err(BmicError::Image)?;
    verify_checksums(image).map_err(BmicError::Image)?;

    let active_bank_before = detect_active_bank(transport)?;
    let mut current_ila = vec![0; BOOTBLOCK_SIZE];
    read_flash(transport, active_bank_before, 0, &mut current_ila)?;
    let difference = current_ila.iter().zip(image).position(|(current, new)| current != new);
    if let (IlaPolicy::Keep, Some(offset)) = (ila, difference) {
        return Err(BmicError::IlaChanged { offset });
    }

    let paused = PausedBackground::start(transport)?;
    let written = send_image(paused.transport, image);
    match (written, paused.resume()) {
        (Ok(()), Ok(())) => {}
        (Err(error), Ok(())) => return Err(error),
        (written, Err(failure)) => {
            return Err(BmicError::NotResumed { cause: written.err().map(Box::new), failure: Box::new(failure) });
        }
    }

    let target_bank = active_bank_before.other();
    let active_bank_after = bank_state(transport)?.selected;
    if active_bank_after != target_bank {
        return Err(BmicError::NotSelected { target: target_bank, selected: active_bank_after });
    }
    Ok(FlashReport { active_bank_before, active_bank_after, target_bank, sha256: sha256(image) })
}

/// Collects the image in the controller and has it written.
fn send_image<T: BmicTransport>(transport: &mut T, image: &[u8]) -> Result<(), BmicError> {
    match command(transport, Opcode::FreeBuffer, TIMEOUT) {
        // Without a buffer the IOP 6.64 (`0xe00b16a0`) fails the command with the status 0x10, which `hpsa` turns into
        // `DID_NO_CONNECT`. `ccissflash` (`0x736c5c`) does not look at the result either.
        Ok(()) | Err(BmicError::Command { failure: CommandFailure::Status { .. }, .. }) => {}
        Err(error) => return Err(error),
    }
    let opcode = Opcode::CollectBuffer;
    let chunks = image.chunks(CHUNK_SIZE);
    // An image of 4 MiB has 256 chunks of 16 KiB.
    let total = chunks.len() as u16;
    for (current, chunk) in (1..=total).zip(chunks) {
        let cdb = opcode.cdb(chunk_param(total, current), chunk.len() as u16);
        // On the last chunk the IOP writes and compares the flash (`0xe00b1630` calls `0xe00b19cc`).
        let timeout = if current == total { FLASH_TIMEOUT } else { TIMEOUT };
        let sent = transport.send(&cdb, SgDirection::ToDev(chunk), timeout);
        sent.map_err(|failure| BmicError::Command { opcode, failure })?;
    }
    command(transport, Opcode::FlashFirmware, FLASH_TIMEOUT)
}

/// Returns the parameter of a chunk: both high bytes, then both low ones, the number of chunks before the current one.
fn chunk_param(total: u16, current: u16) -> [u8; 4] {
    let ([total_high, total_low], [current_high, current_low]) = (total.to_be_bytes(), current.to_be_bytes());
    [total_high, current_high, total_low, current_low]
}

/// The time while the background activity of the controller is stopped. It is started again even after a panic.
struct PausedBackground<'a, T: BmicTransport> {
    transport: &'a mut T,
    is_resumed: bool,
}

impl<'a, T: BmicTransport> PausedBackground<'a, T> {
    fn start(transport: &'a mut T) -> Result<Self, BmicError> {
        command(transport, Opcode::PauseBackground, TIMEOUT)?;
        Ok(Self { transport, is_resumed: false })
    }

    fn resume(mut self) -> Result<(), BmicError> {
        self.is_resumed = true;
        command(self.transport, Opcode::ResumeBackground, TIMEOUT)
    }
}

impl<T: BmicTransport> Drop for PausedBackground<'_, T> {
    fn drop(&mut self) {
        if !self.is_resumed {
            // Only a panic leads here, and it is what the human has to see.
            let _ = command(self.transport, Opcode::ResumeBackground, TIMEOUT);
        }
    }
}
