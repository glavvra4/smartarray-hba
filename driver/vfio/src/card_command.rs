//! The commands of a card with the firmware PM8011-HBA that need a file, and the text for the human about its flash.
//!
//! A file is checked before the first write to the card. The functions `*_with` take the way to the flash as a function
//! that opens it, so that the file comes first.

use std::fs::{self, File};
use std::io::{self, Write};
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::{error, fmt};

use pm8011_image::{BOOTBLOCK_SIZE, FirmwareImage, verify_checksums};
use pm8011_proto::flash::{
    BANK_DATA, FlashBank, FlashInfoData, MX29LV640EB_DEVICE, MX29LV640EB_MANUFACTURER, SECTOR_SIZE,
};
use pm8011_proto::sas::{LinkRate, MAX_PHYS, NO_PORT, PhyProtocol, TargetEntry, TargetListHeader, WCS_SIZE};

use crate::bmic::EmbeddedPolicy;
use crate::client::{
    Client, ClientError, FlashBackend, FlashRange, Session, TargetList, printable, read_flash_range,
    switch_bank_checked,
};
use crate::transport::{BarTransport, TransportError};

/// Why a command fails. The cause is part of the text, so [`error::Error::source`] does not repeat it.
#[derive(Debug)]
pub(crate) enum CardError {
    /// The card or the access to it has failed.
    Client(ClientError),
    /// The file cannot be read.
    Read { path: PathBuf, source: io::Error },
    /// The file cannot be created or written; most often it already exists.
    Write { path: PathBuf, source: io::Error },
    /// The text cannot be printed.
    Output(io::Error),
    /// The file has another length than the microcode.
    WcsLength(usize),
    /// The image is not a firmware, or one of its checksums is wrong.
    Image(pm8011_image::Error),
    /// The ILA of the image is not the one of the flash.
    ForeignIla,
    /// The firmware does not run from the bank of the next start, so neither bank is free.
    NoFreeBank { booted: u8, active: u8 },
    /// A sector write failed during an update; reports which sector failed.
    SectorWrite { index: usize, total: usize, offset: u32, cause: Box<ClientError> },
    /// Flash geometry reported by the controller cannot accommodate the image.
    UnsupportedGeometry { total_size: u32, sector_size: u32, bank_size: u32 },
}

impl fmt::Display for CardError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Client(error) => fmt::Display::fmt(error, f),
            Self::Read { path, source } => write!(f, "failed to read {path:?}: {source}"),
            Self::Write { path, source } => write!(f, "failed to write {path:?}: {source}"),
            Self::Output(source) => write!(f, "output error: {source}"),
            Self::WcsLength(len) => write!(f, "microcode file is {len} B, expected {WCS_SIZE} B"),
            Self::Image(error) => write!(f, "invalid image: {error}"),
            Self::ForeignIla => f.write_str("ILA bootblock in image differs from flash; nothing written to flash"),
            Self::NoFreeBank { booted, active } => {
                write!(f, "firmware booted from bank {booted}, but bank {active} is selected: ")?;
                f.write_str("restart the card and retry; nothing written to flash")
            }
            Self::SectorWrite { index, total, offset, cause } => {
                write!(f, "sector {index}/{total} ({offset:#08x}): {cause}")
            }
            Self::UnsupportedGeometry { total_size, sector_size, bank_size } => write!(
                f,
                "flash geometry (size {total_size} B, sector {sector_size} B, bank {bank_size} B) is not supported"
            ),
        }
    }
}

impl error::Error for CardError {}

impl From<ClientError> for CardError {
    fn from(error: ClientError) -> Self {
        Self::Client(error)
    }
}

impl From<TransportError> for CardError {
    fn from(error: TransportError) -> Self {
        Self::Client(error.into())
    }
}

/// Starts a queue and checks that it works.
pub(crate) fn start<T: BarTransport>(client: Client<T>) -> Result<Session<T>, ClientError> {
    let mut session = client.init_polled_queue()?;
    session.nop()?;
    Ok(session)
}

/// Prints the text at once, so that a plan is seen before the work.
pub(crate) fn print(out: &mut impl Write, text: &str) -> Result<(), CardError> {
    out.write_all(text.as_bytes()).and_then(|()| out.flush()).map_err(CardError::Output)
}

/// Reads the microcode of the SAS block from the file.
pub(crate) fn read_microcode(path: &Path) -> Result<[u8; WCS_SIZE], CardError> {
    let bytes = read_file(path)?;
    <[u8; WCS_SIZE]>::try_from(bytes.as_slice()).map_err(|_| CardError::WcsLength(bytes.len()))
}

fn read_file(path: &Path) -> Result<Vec<u8>, CardError> {
    fs::read(path).map_err(|source| CardError::Read { path: path.to_owned(), source })
}

/// Reads the bytes of the flash to a new file through a queue, [`read_flash_with`].
pub(crate) fn read_flash<T: BarTransport>(
    client: Client<T>,
    range: FlashRange,
    output: &Path,
    out: &mut impl Write,
) -> Result<(), CardError> {
    read_flash_with(|| Ok(start(client)?), range, output, out)
}

/// Reads the bytes of the flash to a new file.
///
/// The file is created before `open` is called. After a failure there is no file.
pub(crate) fn read_flash_with<B: FlashBackend>(
    open: impl FnOnce() -> Result<B, CardError>,
    range: FlashRange,
    output: &Path,
    out: &mut impl Write,
) -> Result<(), CardError> {
    let failed = |source| CardError::Write { path: output.to_owned(), source };
    let mut file = File::options().write(true).create_new(true).open(output).map_err(failed)?;
    let read = open().and_then(|mut backend| Ok(read_flash_range(&mut backend, range)?));
    let written = read.and_then(|bytes| {
        file.write_all(&bytes).and_then(|()| file.sync_all()).map_err(failed)?;
        Ok(bytes.len())
    });
    let len = written.inspect_err(|_| {
        // The failure to report is the first one.
        let _ = fs::remove_file(output);
    })?;
    print(out, &format!("Flash from {:#08x}, {len} B: {output:?}\n", range.offset()))
}

/// Writes the image to the bank that does not run and selects it, through a queue, [`update_inactive_with`].
pub(crate) fn update_inactive<T: BarTransport>(
    client: Client<T>,
    image: &Path,
    embedded: EmbeddedPolicy,
    out: &mut impl Write,
) -> Result<(), CardError> {
    update_inactive_with(|| Ok(start(client)?), image, embedded, out)
}

/// Writes the image to the bank that does not run and selects it. The plan is printed before the first write.
///
/// The image is checked before `open` is called.
pub(crate) fn update_inactive_with<B: FlashBackend>(
    open: impl FnOnce() -> Result<B, CardError>,
    image: &Path,
    embedded: EmbeddedPolicy,
    out: &mut impl Write,
) -> Result<(), CardError> {
    let bytes = read_file(image)?;
    FirmwareImage::parse(&bytes).and_then(|_| verify_checksums(&bytes)).map_err(CardError::Image)?;

    let mut backend = open()?;
    let board = backend.board_identity()?;
    board.check_embedded(embedded)?;
    let info = backend.flash_info()?;
    let no_free_bank = CardError::NoFreeBank { booted: info.booted_bank, active: info.active_bank };
    let running = FlashBank::from_raw(info.booted_bank).filter(|_| info.booted_bank == info.active_bank);
    let target = running.ok_or(no_free_bank)?.other();
    let ila_range = FlashRange::new(0, BOOTBLOCK_SIZE as u32);
    let ila = ila_range.map(|range| read_flash_range(&mut backend, range)).transpose()?;
    if ila.as_deref() != bytes.get(..BOOTBLOCK_SIZE) {
        return Err(CardError::ForeignIla);
    }

    let Range { start: first, end } = BANK_DATA;
    let sector_size = if info.sector_size == 0 { SECTOR_SIZE } else { info.sector_size };
    let bank_size = if info.bank_size == 0 { target.base().max(0x40_0000) } else { info.bank_size };
    let total_size = info.total_size;
    let min_total = bank_size.checked_mul(2);
    let total_fits = total_size == 0 || min_total.is_some_and(|needed| total_size >= needed);
    if sector_size != SECTOR_SIZE || bank_size < end || min_total.is_none() || !total_fits {
        return Err(CardError::UnsupportedGeometry { total_size, sector_size, bank_size });
    }
    let bank_base = match target {
        FlashBank::First => 0,
        FlashBank::Second => bank_size,
    };
    let (number, from, last) = (target as u8, bank_base + first, bank_base + end - 1);
    let sectors = bytes[first as usize..end as usize].as_chunks::<{ SECTOR_SIZE as usize }>().0;
    let total = sectors.len();
    let plan = [
        format!("Board:        {}\n", board.describe()),
        format!("Image:        {image:?}, {} B, checksums valid, ILA bootblock matches\n", bytes.len()),
        format!(
            "Writing:      bank {number}, {from:#08x}..{last:#08x} ({total} sectors of {sector_size} B), may take several minutes\n"
        ),
        "Interrupting the write does not affect boot: previous bank remains selected until completion\n".to_owned(),
    ];
    print(out, &plan.concat())?;

    for (idx, (sector, offset)) in sectors.iter().zip((from..).step_by(SECTOR_SIZE as usize)).enumerate() {
        let number_1 = idx + 1;
        if number_1 == 1 || number_1 % 8 == 0 || number_1 == total {
            print(out, &format!("  sector {number_1}/{total} ({offset:#08x})...\n"))?;
        }
        backend.write_flash_sector(offset, sector).map_err(|cause| CardError::SectorWrite {
            index: number_1,
            total,
            offset,
            cause: Box::new(cause),
        })?;
    }
    switch_bank_checked(&mut backend, target, embedded)?;
    print(out, &format!("Sectors written: {total}. Bank {number} selected for next start\n"))
}

/// Formats the response of `TARGET_LIST`: header metadata and a table of all direct-attach and expander targets.
pub(crate) fn describe_target_list(list: &TargetList) -> String {
    let discovery = if list.header.flags & TargetListHeader::DISCOVERY_IN_PROGRESS != 0 { "yes" } else { "no" };
    let mut text = format!(
        "generation: {}, total_targets: {}, discovery_in_progress: {discovery}\n\
         handle proto    rate port phy_mask exp_phy flags        sas_addr         parent_sas_addr\n",
        list.header.generation, list.header.total_targets
    );
    for entry in &list.entries {
        let proto = match PhyProtocol::from_raw(entry.protocol) {
            Some(PhyProtocol::None) => "-",
            Some(PhyProtocol::Sata) => "sata",
            Some(PhyProtocol::SasSsp) => "sas",
            Some(PhyProtocol::SasExpander) => "expander",
            None => "?",
        };
        let rate = match LinkRate::from_raw(entry.link_rate) {
            Some(LinkRate::Unknown) => "-",
            Some(LinkRate::Gen1) => "1.5G",
            Some(LinkRate::Gen2) => "3.0G",
            Some(LinkRate::Gen3) => "6.0G",
            None => "?",
        };
        let port = if entry.port_id != NO_PORT && usize::from(entry.port_id) < MAX_PHYS {
            entry.port_id.to_string()
        } else {
            "-".to_owned()
        };
        let phy_mask = format!("0x{:02x}", entry.parent_phy_mask);
        let flags = format_target_flags(entry.flags);
        text += &format!(
            "{:<6} {:<8} {:<4} {:<4} {:<8} {:<7} {:<12} {:016x} {:016x}\n",
            entry.itct_handle,
            proto,
            rate,
            port,
            phy_mask,
            entry.expander_phy_id,
            flags,
            entry.sas_addr,
            entry.parent_sas_addr
        );
    }
    text
}

fn format_target_flags(raw: u8) -> String {
    let mut parts = Vec::new();
    if raw & TargetEntry::DIRECT_ATTACH != 0 {
        parts.push("direct");
    }
    if raw & TargetEntry::BEHIND_EXPANDER != 0 {
        parts.push("exp");
    }
    if raw & TargetEntry::NCQ_CAPABLE != 0 {
        parts.push("ncq");
    }
    if parts.is_empty() { "-".to_owned() } else { parts.join(",") }
}

/// Returns the lines about the chip and both banks.
pub(crate) fn describe_flash(info: &FlashInfoData) -> String {
    let chip = match (info.manuf_id, info.device_id) {
        (MX29LV640EB_MANUFACTURER, MX29LV640EB_DEVICE) => "MX29LV640EB",
        _ if info.total_size > 0 && info.sector_size > 0 => "CFI NOR (generic driver)",
        _ => "unknown, firmware will refuse writes",
    };
    [
        format!("Chip:         {chip} ({:04x}:{:04x})\n", info.manuf_id, info.device_id),
        format!("Size:         {} B, {} B sectors\n", info.total_size, info.sector_size),
        format!("Running:      {}\n", describe_bank_number(info.booted_bank)),
        format!("Selected:     {}\n", describe_bank_number(info.active_bank)),
        format!("Bank 1:       {}\n", describe_bank(info.bank1_valid, &info.bank1_header)),
        format!("Bank 2:       {}\n", describe_bank(info.bank2_valid, &info.bank2_header)),
    ]
    .concat()
}

fn describe_bank_number(raw: u8) -> String {
    FlashBank::from_raw(raw).map_or_else(|| "unknown".to_owned(), |bank| format!("bank {}", bank as u8))
}

fn describe_bank(is_valid: u8, header: &[u8]) -> String {
    let state = if is_valid == 1 { "valid" } else { "invalid" };
    if header.iter().all(|byte| *byte == 0xff) {
        return format!("{state}, start erased");
    }
    let line: Vec<u8> = header.iter().map(|byte| if matches!(byte, b'\n' | b'\r') { b' ' } else { *byte }).collect();
    format!("{state}, header: {}", printable(&line))
}

#[cfg(test)]
mod tests {
    use std::path::{Path, PathBuf};
    use std::{env, fs, process};

    use super::{CardError, read_flash, read_flash_with, read_microcode, update_inactive, update_inactive_with};
    use crate::bmic::EmbeddedPolicy;
    use crate::bmic::mock::image;
    use crate::client::{Client, ClientError, FlashBackend, FlashBoardIdentity, FlashRange};
    use crate::kernel_flash::KernelFlashDevice;
    use crate::transport::mock::{Fault, MockDevice};
    use pm8011_proto::flash::{FlashBank, FlashInfoData, SECTOR_SIZE};

    /// A file of one test, removed with it.
    struct TestFile(PathBuf);

    impl TestFile {
        fn absent(test: &str) -> Self {
            Self(env::temp_dir().join(format!("pm8011-vfio-{test}-{}", process::id())))
        }

        fn with(test: &str, bytes: &[u8]) -> Self {
            let file = Self::absent(test);
            fs::write(&file.0, bytes).unwrap();
            file
        }
    }

    impl Drop for TestFile {
        fn drop(&mut self) {
            // A test may have left no file.
            let _ = fs::remove_file(&self.0);
        }
    }

    fn update(device: &MockDevice, path: &Path) -> Result<String, CardError> {
        update_with_policy(device, path, EmbeddedPolicy::Refuse)
    }

    fn update_with_policy(device: &MockDevice, path: &Path, embedded: EmbeddedPolicy) -> Result<String, CardError> {
        let mut out = Vec::new();
        let client = Client::probe(device.clone()).unwrap().with_pci_bdf("0000:01:00.0");
        update_inactive(client, path, embedded, &mut out)?;
        Ok(String::from_utf8(out).unwrap())
    }

    /// Returns the codes of the commands that change the flash.
    fn flash_writes(device: &MockDevice) -> Vec<u16> {
        device.card().commands.iter().map(|sqe| sqe.opcode).filter(|code| matches!(code, 0x32 | 0x33)).collect()
    }

    #[test]
    fn a_microcode_has_its_exact_length() {
        for len in [0, 2047, 2049] {
            let file = TestFile::with(&format!("wcs-{len}"), &vec![1; len]);
            assert!(matches!(read_microcode(&file.0), Err(CardError::WcsLength(actual)) if actual == len));
        }
        let file = TestFile::with("wcs", &[1; 2048]);
        assert_eq!(read_microcode(&file.0).unwrap(), [1; 2048]);
    }

    #[test]
    fn a_long_read_goes_to_a_new_file_in_order() {
        let device = MockDevice::autonomous(2);
        let file = TestFile::absent("flash-read");
        let range = FlashRange::new(0x3f_fff0, 0x1_0020).unwrap();
        let read =
            |device: &MockDevice| read_flash(Client::probe(device.clone()).unwrap(), range, &file.0, &mut Vec::new());
        read(&device).unwrap();
        assert!(fs::read(&file.0).unwrap() == device.card().flash[0x3f_fff0..0x41_0010]);
        let lengths: Vec<u32> =
            device.card().commands.iter().filter(|sqe| sqe.opcode == 0x31).map(|sqe| sqe.data_len).collect();
        assert_eq!(lengths, [0x1_0000, 0x20]);

        // The second read finds the file and leaves it and the card alone.
        let commands = device.card().commands.len();
        assert!(matches!(read(&device), Err(CardError::Write { .. })));
        assert!(file.0.exists() && device.card().commands.len() == commands);
    }

    #[test]
    fn a_failed_read_leaves_no_file() {
        let file = TestFile::absent("flash-read-failed");
        // This firmware has no commands of the flash.
        let client = Client::probe(MockDevice::new()).unwrap();
        let error = read_flash(client, FlashRange::new(0, 1).unwrap(), &file.0, &mut Vec::new()).unwrap_err();
        assert!(matches!(error, CardError::Client(ClientError::Unsupported(_))), "{error}");
        assert!(!file.0.exists());
    }

    #[test]
    fn a_device_is_opened_only_after_its_file() {
        fn open() -> Result<KernelFlashDevice, CardError> {
            panic!("the device is opened")
        }

        let file = TestFile::with("open-order", b"no image");
        let range = FlashRange::new(0, 1).unwrap();
        let read = read_flash_with(open, range, &file.0, &mut Vec::new());
        assert!(matches!(read, Err(CardError::Write { .. })));
        let updated = update_inactive_with(open, &file.0, EmbeddedPolicy::Refuse, &mut Vec::new());
        assert!(matches!(updated, Err(CardError::Image(_))));
        assert_eq!(fs::read(&file.0).unwrap(), b"no image");
    }

    #[test]
    fn an_update_writes_the_bank_that_does_not_run_and_selects_it() {
        for (running, target, base) in [(1, 2, 0x40_0000), (2, 1, 0)] {
            let device = MockDevice::autonomous(running);
            device.card_mut().flash[base + 0x1_0000..base + 0x39_0000].fill(0xff);
            let before = device.card().flash.clone();
            let file = TestFile::with(&format!("update-{running}"), &image());
            let text = update(&device, &file.0).unwrap();
            assert!(text.contains("Board:        P212 (103c:3241), PCI 0000:01:00.0\n"), "{text}");
            assert!(text.contains(&format!("Bank {target} selected")), "{text}");

            let card = device.card();
            assert!(card.flash[base + 0x1_0000..base + 0x39_0000] == image()[0x1_0000..0x39_0000]);
            assert_eq!(card.flash[0x40_0000], target);
            assert!(card.flash[..0x1_0000] == before[..0x1_0000]);
            assert!(card.flash[base + 0x39_0000..base + 0x40_0000] == before[base + 0x39_0000..base + 0x40_0000]);
            drop(card);
            let writes = flash_writes(&device);
            assert_eq!((writes.len(), writes[..56] == [0x32; 56], writes[56]), (57, true, 0x33));
        }
    }

    #[test]
    fn an_image_that_does_not_fit_changes_nothing() {
        let device = MockDevice::autonomous(2);
        let mut damaged = image();
        damaged[0x2_0000] ^= 1;
        let file = TestFile::with("update-damaged", &damaged);
        assert!(matches!(update(&device, &file.0), Err(CardError::Image(_))));
        let file = TestFile::with("update-short", &image()[..0x1_0000]);
        assert!(matches!(update(&device, &file.0), Err(CardError::Image(_))));
        assert!(device.card().writes.is_empty());

        device.card_mut().flash[0x100] ^= 1;
        let file = TestFile::with("update-ila", &image());
        assert!(matches!(update(&device, &file.0), Err(CardError::ForeignIla)));
        assert!(flash_writes(&device).is_empty());
    }

    #[test]
    fn an_update_needs_a_firmware_that_runs_from_the_selected_bank() {
        let file = TestFile::with("update-selector", &image());
        for selector in [1, 0xff] {
            let device = MockDevice::autonomous(2);
            device.card_mut().flash[0x40_0000] = selector;
            assert!(matches!(update(&device, &file.0), Err(CardError::NoFreeBank { booted: 2, .. })), "{selector}");
            assert!(flash_writes(&device).is_empty());
        }
    }

    #[test]
    fn a_failed_sector_leaves_the_selector_alone() {
        let device = MockDevice::autonomous(2);
        device.card_mut().fault = Fault::FlashWrite;
        let file = TestFile::with("update-failed", &image());
        let error = update(&device, &file.0).unwrap_err();
        assert_eq!(
            error.to_string(),
            "sector 1/56 (0x010000): flash offset 0x010000: sector readback does not match written data"
        );
        assert_eq!(flash_writes(&device), [0x32]);
    }

    #[test]
    fn describe_flash_recognizes_universal_cfi_chips() {
        let mut info = pm8011_proto::flash::FlashInfoData::zeroed();
        info.manuf_id = 0x0001;
        info.device_id = 0x227e;
        info.total_size = 8 * 1024 * 1024;
        info.sector_size = 65536;
        let text = super::describe_flash(&info);
        assert!(text.contains("CFI NOR (generic driver) (0001:227e)"), "{text}");
    }

    #[test]
    fn embedded_controllers_are_refused_without_allow_embedded_before_erasing() {
        let file = TestFile::with("update-embedded", &image());
        for (subsys_device, expected_name) in [(0x3245_u16, "P410i"), (0x324a_u16, "P712m"), (0x324b_u16, "P711m")] {
            let device = MockDevice::autonomous(2);
            device.card_mut().table.subsys_device = subsys_device;
            let error = update_with_policy(&device, &file.0, EmbeddedPolicy::Refuse).unwrap_err();
            assert!(
                matches!(&error, CardError::Client(ClientError::EmbeddedController { board }) if board.contains(expected_name)),
                "{subsys_device:#06x}: {error}"
            );
            assert!(flash_writes(&device).is_empty(), "{subsys_device:#06x}");

            let text = update_with_policy(&device, &file.0, EmbeddedPolicy::Allow).unwrap();
            assert!(text.contains(expected_name), "{text}");
        }
    }

    #[test]
    fn overflowing_bank_size_is_rejected_without_panic() {
        struct OverflowGeometryBackend {
            ila: Vec<u8>,
        }

        impl FlashBackend for OverflowGeometryBackend {
            fn board_identity(&mut self) -> Result<FlashBoardIdentity, ClientError> {
                Ok(FlashBoardIdentity { subsys_vendor: 0x103c, subsys_device: 0x3241, pci_bdf: None })
            }

            fn flash_info(&mut self) -> Result<FlashInfoData, ClientError> {
                let mut info = FlashInfoData::zeroed();
                info.total_size = 0x80_0000;
                info.sector_size = SECTOR_SIZE;
                info.bank_size = 0x8000_0000; // bank_size * 2 overflows u32
                info.booted_bank = 2;
                info.active_bank = 2;
                info.bank1_valid = 1;
                info.bank2_valid = 1;
                Ok(info)
            }

            fn read_flash_chunk(&mut self, offset: u32, out: &mut [u8]) -> Result<(), ClientError> {
                out.copy_from_slice(&self.ila[offset as usize..offset as usize + out.len()]);
                Ok(())
            }

            fn write_flash_sector(
                &mut self,
                _offset: u32,
                _data: &[u8; SECTOR_SIZE as usize],
            ) -> Result<(), ClientError> {
                panic!("must not write on unsupported geometry");
            }

            fn switch_bank_raw(&mut self, _target: FlashBank) -> Result<(), ClientError> {
                panic!("must not switch bank on unsupported geometry");
            }
        }

        let img = image();
        let file = TestFile::with("update-overflow", &img);
        let backend = OverflowGeometryBackend { ila: img[..0x1_0000].to_vec() };
        let error = update_inactive_with(|| Ok(backend), &file.0, EmbeddedPolicy::Refuse, &mut Vec::new()).unwrap_err();
        assert!(matches!(error, CardError::UnsupportedGeometry { bank_size: 0x8000_0000, .. }), "{error}");
    }

    #[test]
    fn describe_target_list_formats_header_and_direct_and_expander_rows() {
        use pm8011_proto::sas::{LinkRate, NO_HANDLE, NO_PORT, PhyProtocol, TargetEntry, TargetListHeader};

        use super::describe_target_list;
        use crate::client::TargetList;

        let list = TargetList {
            header: TargetListHeader {
                count: 3,
                total_targets: 4,
                generation: 7,
                flags: TargetListHeader::DISCOVERY_IN_PROGRESS,
                reserved: 0,
            },
            entries: vec![
                TargetEntry {
                    itct_handle: 8,
                    protocol: PhyProtocol::SasExpander as u8,
                    link_rate: LinkRate::Gen3 as u8,
                    port_id: 0,
                    parent_phy_mask: 0x0f,
                    expander_phy_id: 0,
                    flags: TargetEntry::DIRECT_ATTACH,
                    sas_addr: 0x5001_4380_aaaa_bbbb,
                    parent_sas_addr: 0,
                    parent_handle: NO_HANDLE,
                    reserved: [0; 6],
                },
                TargetEntry {
                    itct_handle: 11,
                    protocol: PhyProtocol::SasSsp as u8,
                    link_rate: LinkRate::Gen2 as u8,
                    port_id: 0,
                    parent_phy_mask: 0x0f,
                    expander_phy_id: 7,
                    flags: TargetEntry::BEHIND_EXPANDER,
                    sas_addr: 0x5000_c500_1234_5678,
                    parent_sas_addr: 0x5001_4380_aaaa_bbbb,
                    parent_handle: 8,
                    reserved: [0; 6],
                },
                TargetEntry {
                    itct_handle: 12,
                    protocol: PhyProtocol::Sata as u8,
                    link_rate: LinkRate::Gen3 as u8,
                    port_id: NO_PORT,
                    parent_phy_mask: 0x0f,
                    expander_phy_id: 8,
                    flags: TargetEntry::BEHIND_EXPANDER | TargetEntry::NCQ_CAPABLE,
                    sas_addr: 0x5001_4380_aaaa_bb08,
                    parent_sas_addr: 0x5001_4380_aaaa_bbbb,
                    parent_handle: 8,
                    reserved: [0; 6],
                },
            ],
        };
        let text = describe_target_list(&list);
        let lines: Vec<&str> = text.lines().collect();
        assert_eq!(lines.len(), 5);
        assert_eq!(lines[0], "generation: 7, total_targets: 4, discovery_in_progress: yes");
        assert_eq!(
            lines[1],
            "handle proto    rate port phy_mask exp_phy flags        sas_addr         parent_sas_addr"
        );
        assert_eq!(
            lines[2],
            "8      expander 6.0G 0    0x0f     0       direct       50014380aaaabbbb 0000000000000000"
        );
        assert_eq!(
            lines[3],
            "11     sas      3.0G 0    0x0f     7       exp          5000c50012345678 50014380aaaabbbb"
        );
        assert_eq!(
            lines[4],
            "12     sata     6.0G -    0x0f     8       exp,ncq      50014380aaaabb08 50014380aaaabbbb"
        );
    }
}
