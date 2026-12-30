//! SATA (STP) and SAS (SSP) disk discovery and synchronous block I/O over [`Pm8011Controller`].
//!
//! All device commands address targets by `itct_handle` (never bare PHY numbers), matching both the PM8011 firmware
//! and the Linux `pm8011_hba` driver so direct-attach and expander-attached drives work uniformly and stale handles
//! after a drive swap are rejected cleanly.

use core::fmt;

use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Direction, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::{
    DataPresent, FIS_REG_H2D, FIS_SIZE, LinkState, MAX_PHYS, MAX_SENSE_SIZE, NO_HANDLE, PhyInfoEntry, PhyInfoTable,
    PhyProtocol, SspDetail, SspExecCmd, StpDetail, StpExecCmd, StpProtocol, TargetEntry, TargetListHeader,
    TaskAttribute,
};

use crate::controller::{BOUNCE_SIZE, ControllerBus, ControllerError, DEFAULT_CMD_TIMEOUT_MS, Pm8011Controller};

/// Maximum number of direct-attach and expander-attached disks supported per controller.
pub const MAX_DISKS: usize = 64;

const CMD_TIMEOUT_MS: u32 = 15_000;
const _: () = assert!(DEFAULT_CMD_TIMEOUT_MS < CMD_TIMEOUT_MS);

const PHY_SCAN_MAX_WAIT_MS: u32 = 15_000;
const PHY_SCAN_POLL_MS: u32 = 100;
const PHY_SCAN_SETTLE_MS: u32 = 2_000;
const PHY_SCAN_EMPTY_WAIT_MS: u32 = 3_000;

const EXP_SCAN_MAX_WAIT_MS: u32 = 20_000;
const EXP_SCAN_POLL_MS: u32 = 100;
const EXP_SCAN_SETTLE_MS: u32 = 3_000;
const EXP_SCAN_EMPTY_WAIT_MS: u32 = 8_000;

const TARGET_LIST_BUF_SIZE: usize = 8192;
const TARGET_LIST_MAX_ENTRIES: usize = (TARGET_LIST_BUF_SIZE - TargetListHeader::SIZE) / TargetEntry::SIZE;
// TARGET_LIST has no paging, so one buffer must hold every target of the firmware.
const _: () = assert!(TARGET_LIST_MAX_ENTRIES >= pm8011_proto::sas::MAX_TARGETS);

const ATA_CMD_READ_DMA: u8 = 0xc8;
const ATA_CMD_WRITE_DMA: u8 = 0xca;
const ATA_CMD_READ_DMA_EXT: u8 = 0x25;
const ATA_CMD_WRITE_DMA_EXT: u8 = 0x35;
const ATA_CMD_FLUSH_CACHE: u8 = 0xe7;
const ATA_CMD_FLUSH_CACHE_EXT: u8 = 0xea;
const ATA_CMD_IDENTIFY_DEVICE: u8 = 0xec;

const ATA_FIS_FLAG_COMMAND: u8 = 0x80;
const ATA_DEVICE_LBA: u8 = 0x40;
const ATA_STATUS_ERR: u8 = 0x01;
const ATA_STATUS_DF: u8 = 0x20;

const SCSI_OP_TEST_UNIT_READY: u8 = 0x00;
const SCSI_OP_INQUIRY: u8 = 0x12;
const SCSI_OP_START_STOP_UNIT: u8 = 0x1b;
const SCSI_OP_READ_CAPACITY_10: u8 = 0x25;
const SCSI_OP_READ_10: u8 = 0x28;
const SCSI_OP_WRITE_10: u8 = 0x2a;
const SCSI_OP_SYNCHRONIZE_CACHE_10: u8 = 0x35;
const SCSI_OP_READ_16: u8 = 0x88;
const SCSI_OP_WRITE_16: u8 = 0x8a;
const SCSI_OP_SERVICE_ACTION_IN_16: u8 = 0x9e;
const SCSI_SA_READ_CAPACITY_16: u8 = 0x10;

/// SAM-4 SCSI `CHECK CONDITION` status byte.
pub const SCSI_STATUS_CHECK_CONDITION: u8 = 0x02;
const SCSI_STATUS_BUSY: u8 = 0x08;
const SCSI_STATUS_TASK_SET_FULL: u8 = 0x28;
const SCSI_SENSE_NOT_READY: u8 = 0x02;
/// SCSI Sense Key `ILLEGAL REQUEST` (`0x05`).
pub const SCSI_SENSE_ILLEGAL_REQUEST: u8 = 0x05;
const SCSI_SENSE_UNIT_ATTENTION: u8 = 0x06;
const SCSI_ASC_LUN_NOT_READY: u8 = 0x04;
const SCSI_ASCQ_CAUSE_NOT_REPORTABLE: u8 = 0x00;
const SCSI_ASCQ_BECOMING_READY: u8 = 0x01;
const SCSI_ASCQ_INIT_CMD_REQUIRED: u8 = 0x02;
const SCSI_ASCQ_SELF_TEST_IN_PROGRESS: u8 = 0x09;
const SCSI_ASCQ_STANDBY: u8 = 0x0b;
const SCSI_ASCQ_NOTIFY_REQUIRED: u8 = 0x0f;
const SCSI_ASCQ_ENABLE_SPINUP_REQUIRED: u8 = 0x11;

const SCSI_PDT_DIRECT_ACCESS: u8 = 0x00;
const SCSI_PDT_RBC: u8 = 0x0e;
const SCSI_INQUIRY_LEN: usize = 36;
/// Shortest SCSI response that carries its own length (bytes 0 to 4 of standard INQUIRY data).
const SCSI_MIN_RESPONSE_LEN: u32 = 5;

/// As long as the stock firmware waits: enough for several disks with staggered spin-up.
const TUR_MAX_WAIT_MS: u32 = 45_000;
const TUR_POLL_INTERVAL_MS: u32 = 500;
/// Repetitions of one device command after its first attempt.
const IO_RETRIES: usize = 3;
const IO_RETRY_UNIT_ATTENTION_US: u64 = 10_000;
const IO_RETRY_BUSY_US: u64 = 50_000;

/// Every timeout costs [`DEFAULT_CMD_TIMEOUT_MS`], so a dead transport must not cost one per target.
const PROBE_MAX_CONSECUTIVE_TIMEOUTS: usize = 3;

/// Decoded SCSI Sense Key, Additional Sense Code (ASC), and Additional Sense Code Qualifier (ASCQ).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScsiSense {
    /// 4-bit SCSI Sense Key.
    pub key: u8,
    /// Additional Sense Code (ASC), or `0` when absent from a short sense buffer.
    pub asc: u8,
    /// Additional Sense Code Qualifier (ASCQ), or `0` when absent from a short sense buffer.
    pub ascq: u8,
}

/// Errors returned by disk discovery and block I/O operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiskError {
    /// Underlying controller transport failed.
    Controller(ControllerError),
    /// Buffer length is not a multiple of the logical block size.
    UnalignedBuffer,
    /// Requested LBA range lies outside the capacity of the disk.
    OutOfRange,
    /// PHY link went down or device handle became stale.
    LinkDown,
    /// Firmware returned a non-OK command completion status.
    FirmwareStatus(StatusCode),
    /// Command completed with `StatusCode::Ok` but a non-zero residual byte count where exact transfer is required.
    ShortTransfer {
        /// Number of requested bytes not transferred by the controller/device.
        residual: u32,
    },
    /// SATA device returned an ATA error (`status`, `error`).
    AtaError {
        /// ATA status register byte.
        status: u8,
        /// ATA error register byte.
        error: u8,
    },
    /// SAS device returned a non-GOOD SCSI status and optional decoded sense triplet.
    ScsiError {
        /// SAM-4 SCSI status byte.
        status: u8,
        /// Decoded SCSI sense key/ASC/ASCQ if sense data was returned.
        sense: Option<ScsiSense>,
    },
    /// Device returned malformed or unsupported geometry metadata.
    InvalidGeometry,
}

impl From<ControllerError> for DiskError {
    fn from(value: ControllerError) -> Self {
        Self::Controller(value)
    }
}

impl fmt::Display for DiskError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Controller(err) => write!(f, "controller error: {err}"),
            Self::UnalignedBuffer => f.write_str("buffer size is not a multiple of block size"),
            Self::OutOfRange => f.write_str("LBA range exceeds disk capacity"),
            Self::LinkDown => f.write_str("disk link is down or handle is stale"),
            Self::FirmwareStatus(code) => write!(f, "firmware returned status {code:?}"),
            Self::ShortTransfer { residual } => write!(f, "short DMA transfer with {residual} residual bytes"),
            Self::AtaError { status, error } => write!(f, "ATA device error status={status:#04x} error={error:#04x}"),
            Self::ScsiError { status, sense } => {
                write!(f, "SCSI device error status={status:#04x} sense={sense:?}")
            }
            Self::InvalidGeometry => f.write_str("device reported unsupported block geometry"),
        }
    }
}

impl core::error::Error for DiskError {}

/// Transport protocol used to address a discovered disk.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiskTransport {
    /// SATA disk addressed over STP (`STP_EXEC`).
    Sata {
        /// Whether the disk supports 48-bit LBA extended commands.
        lba48: bool,
        /// Whether the disk supports `FLUSH CACHE EXT`.
        flush_ext: bool,
    },
    /// SAS disk addressed over SSP (`SSP_EXEC`).
    Sas,
}

/// Geometry and identification metadata of a discovered SATA or SAS disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiskInfo {
    /// Controller PHY index (`0..8`) for direct-attach, or parent expander PHY index (`0..254`) behind an expander.
    pub phy_id: u8,
    /// Root HBA hardware port ID (`0..7`), or `0` on protocol 1.0–1.2.
    pub port_id: u8,
    /// Whether the target is attached behind one or more SAS expanders.
    pub behind_expander: bool,
    /// Controller ITCT handle (`>= 8`), passed in `Sqe::target_id`.
    pub itct_handle: u16,
    /// Disk transport protocol.
    pub transport: DiskTransport,
    /// Logical block size in bytes (typically 512 or 4096).
    pub block_size: u32,
    /// Total number of logical blocks on the disk.
    pub block_count: u64,
    /// ASCII model name, trimmed and padded with NUL bytes.
    pub model: [u8; 40],
    /// Byte length of the trimmed ASCII model name in [`DiskInfo::model`].
    pub model_len: usize,
    /// SAS address of the target port, or `0` when the firmware reports none. Behind an expander the address of a SATA
    /// disk belongs to the expander PHY and not to the disk.
    pub sas_addr: u64,
    /// ATA serial number, padded with spaces; blank for a SAS disk.
    pub serial: [u8; 20],
}

impl DiskInfo {
    /// Returns whether `other`, found by a later scan, is certainly this disk; [`DiskInfo::itct_handle`] may differ.
    ///
    /// A SAS address is unique to its disk. A SATA disk has none, so both its serial number and its place must match. A
    /// disk without such an identity never matches: a wrong match would send writes to a foreign disk.
    pub fn is_same_disk(&self, other: &Self) -> bool {
        if self.transport != other.transport
            || self.block_size != other.block_size
            || self.block_count != other.block_count
            || self.model != other.model
            || self.sas_addr != other.sas_addr
        {
            return false;
        }
        match self.transport {
            DiskTransport::Sas => self.sas_addr != 0,
            DiskTransport::Sata { .. } => {
                self.serial.iter().any(|&byte| byte != b' ')
                    && self.serial == other.serial
                    && self.behind_expander == other.behind_expander
                    && self.phy_id == other.phy_id
            }
        }
    }

    /// Returns the trimmed ASCII model string.
    pub fn model_str(&self) -> &str {
        core::str::from_utf8(&self.model[..self.model_len]).unwrap_or("Unknown")
    }

    /// Returns the last valid logical block address (`block_count - 1`).
    pub const fn last_block(&self) -> u64 {
        self.block_count.saturating_sub(1)
    }
}

/// Fixed-capacity collection of discovered disks (no heap allocation required).
#[derive(Debug, Clone)]
pub struct DiskList {
    entries: [Option<DiskInfo>; MAX_DISKS],
    len: usize,
}

impl Default for DiskList {
    fn default() -> Self {
        Self::new()
    }
}

impl DiskList {
    /// Creates an empty disk list.
    pub const fn new() -> Self {
        Self { entries: [const { None }; MAX_DISKS], len: 0 }
    }

    /// Appends a disk if capacity remains.
    pub fn push(&mut self, disk: DiskInfo) -> bool {
        if self.len >= MAX_DISKS {
            return false;
        }
        self.entries[self.len] = Some(disk);
        self.len += 1;
        true
    }

    /// Returns the number of discovered disks.
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Returns whether no disks were discovered.
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Returns the disk at `index`, if present.
    pub fn get(&self, index: usize) -> Option<&DiskInfo> {
        self.entries.get(index).and_then(Option::as_ref)
    }

    /// Iterates over all discovered disks.
    pub fn iter(&self) -> impl Iterator<Item = &DiskInfo> {
        self.entries[..self.len].iter().filter_map(Option::as_ref)
    }
}

/// Discovers all SATA and SAS direct-access disks attached directly or behind SAS expanders.
///
/// When [`Capabilities::EXPANDER`] is advertised (protocol 1.3+), polls `PHY_INFO` (to track transitional PHYs) and
/// `TARGET_LIST` while `DISCOVERY_IN_PROGRESS` is set plus a 3 s settle window after topology `generation` or target
/// count changes (up to 20 s max; fast exit at 8 s when empty with no expanders or transitional PHYs). On protocol
/// 1.0–1.2 firmware, falls back to polling `PHY_INFO` up to 15 s. `INQUIRY` then drops enclosures and other non-disk SAS
/// targets, and the remaining SAS drives are spun up in parallel using non-blocking `START STOP UNIT` (`IMMED=1`) and a
/// shared 45 s readiness budget. Three targets in a row that time out stop the current probing phase; targets that it
/// has already accepted are still tried, up to the first timeout.
///
/// # Errors
///
/// Returns [`DiskError`] only if `TARGET_LIST` or `PHY_INFO` itself fails at the controller level. Individual
/// unresponsive or non-block devices are skipped so remaining healthy disks remain bootable.
pub fn scan_disks<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>) -> Result<DiskList, DiskError> {
    if ctrl.capabilities().contains(Capabilities::EXPANDER) {
        scan_disks_with_poll(ctrl, EXP_SCAN_MAX_WAIT_MS, EXP_SCAN_POLL_MS, EXP_SCAN_SETTLE_MS, EXP_SCAN_EMPTY_WAIT_MS)
    } else {
        scan_disks_with_poll(ctrl, PHY_SCAN_MAX_WAIT_MS, PHY_SCAN_POLL_MS, PHY_SCAN_SETTLE_MS, PHY_SCAN_EMPTY_WAIT_MS)
    }
}

/// Variant of [`scan_disks`] with configurable polling parameters (in milliseconds) for deterministic testing.
///
/// # Errors
///
/// Returns [`DiskError`] if `TARGET_LIST` or `PHY_INFO` fails.
pub fn scan_disks_with_poll<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    max_wait_ms: u32,
    poll_interval_ms: u32,
    settle_ms: u32,
    empty_wait_ms: u32,
) -> Result<DiskList, DiskError> {
    let caps = ctrl.capabilities();
    let has_stp = caps.contains(Capabilities::SAS_STP);
    let has_ssp = caps.contains(Capabilities::SAS_SSP);
    if !has_stp && !has_ssp {
        return Ok(DiskList::new());
    }

    let targets = if caps.contains(Capabilities::EXPANDER) {
        poll_target_list(ctrl, max_wait_ms, poll_interval_ms, settle_ms, empty_wait_ms)?
    } else {
        let table = poll_phy_table(ctrl, max_wait_ms, poll_interval_ms, settle_ms, empty_wait_ms)?;
        candidates_from_phy_table(&table)
    };

    let mut guard = ProbeTimeoutGuard::new();
    let candidates = select_disk_candidates(ctrl, &targets, has_stp, has_ssp, &mut guard);
    guard.rearm();
    let sas_ready = spin_up_sas_targets_parallel(ctrl, &candidates, &mut guard);
    guard.rearm();
    let mut disks = DiskList::new();

    for (idx, candidate) in candidates.slice().iter().enumerate() {
        if ctrl.is_faulted() || guard.tripped() {
            break;
        }
        let probed = match candidate.protocol {
            PhyProtocol::Sata => probe_sata_disk(ctrl, candidate),
            PhyProtocol::SasSsp if sas_ready[idx] => probe_sas_disk(ctrl, candidate),
            PhyProtocol::None | PhyProtocol::SasSsp | PhyProtocol::SasExpander => continue,
        };
        guard.record_result(&probed);
        // A target that fails is skipped so that the others stay bootable.
        if let Ok(Some(disk)) = probed {
            disks.push(disk);
        }
    }

    Ok(disks)
}

/// Reads `buf.len() / disk.block_size` logical blocks starting at `lba` into `buf`.
///
/// Large transfers are automatically split into chunks that fit within the 64 KiB bounce buffer and controller limits.
///
/// # Errors
///
/// Returns [`DiskError`] on unaligned buffer, out-of-range LBA, link down, or device/controller error.
pub fn read_blocks<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    disk: &DiskInfo,
    lba: u64,
    buf: &mut [u8],
) -> Result<(), DiskError> {
    let total_blocks = validate_io_range(disk, lba, buf.len())?;
    if total_blocks == 0 {
        return Ok(());
    }

    let block_size = disk.block_size as usize;
    let max_blocks = max_blocks_per_io(ctrl, disk);
    let mut cur_lba = lba;
    let mut offset = 0usize;

    while offset < buf.len() {
        let remaining_blocks = (buf.len() - offset) / block_size;
        let chunk_blocks = remaining_blocks.min(max_blocks) as u32;
        let chunk_bytes = chunk_blocks as usize * block_size;
        let chunk = &mut buf[offset..offset + chunk_bytes];

        match disk.transport {
            DiskTransport::Sata { lba48, .. } => {
                sata_rw_chunk(ctrl, disk, lba48, cur_lba, chunk_blocks, None, Some(chunk))?
            }
            DiskTransport::Sas => sas_rw_chunk(ctrl, disk, cur_lba, chunk_blocks, None, Some(chunk))?,
        }

        cur_lba = cur_lba.checked_add(u64::from(chunk_blocks)).ok_or(DiskError::OutOfRange)?;
        offset += chunk_bytes;
    }

    Ok(())
}

/// Writes `buf.len() / disk.block_size` logical blocks starting at `lba` from `buf`.
///
/// # Errors
///
/// Returns [`DiskError`] on unaligned buffer, out-of-range LBA, link down, or device/controller error.
pub fn write_blocks<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    disk: &DiskInfo,
    lba: u64,
    buf: &[u8],
) -> Result<(), DiskError> {
    let total_blocks = validate_io_range(disk, lba, buf.len())?;
    if total_blocks == 0 {
        return Ok(());
    }

    let block_size = disk.block_size as usize;
    let max_blocks = max_blocks_per_io(ctrl, disk);
    let mut cur_lba = lba;
    let mut offset = 0usize;

    while offset < buf.len() {
        let remaining_blocks = (buf.len() - offset) / block_size;
        let chunk_blocks = remaining_blocks.min(max_blocks) as u32;
        let chunk_bytes = chunk_blocks as usize * block_size;
        let chunk = &buf[offset..offset + chunk_bytes];

        match disk.transport {
            DiskTransport::Sata { lba48, .. } => {
                sata_rw_chunk(ctrl, disk, lba48, cur_lba, chunk_blocks, Some(chunk), None)?
            }
            DiskTransport::Sas => sas_rw_chunk(ctrl, disk, cur_lba, chunk_blocks, Some(chunk), None)?,
        }

        cur_lba = cur_lba.checked_add(u64::from(chunk_blocks)).ok_or(DiskError::OutOfRange)?;
        offset += chunk_bytes;
    }

    Ok(())
}

/// Flushes volatile write caches on `disk`.
///
/// # Errors
///
/// Returns [`DiskError`] if the flush command fails.
pub fn flush<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>, disk: &DiskInfo) -> Result<(), DiskError> {
    match disk.transport {
        DiskTransport::Sata { flush_ext, .. } => {
            let mut fis = [0u8; FIS_SIZE];
            fis[0] = FIS_REG_H2D;
            fis[1] = ATA_FIS_FLAG_COMMAND;
            fis[2] = if flush_ext { ATA_CMD_FLUSH_CACHE_EXT } else { ATA_CMD_FLUSH_CACHE };
            fis[7] = ATA_DEVICE_LBA;
            exec_stp(ctrl, disk.itct_handle, fis, StpProtocol::NonData, Direction::None, None, None)
        }
        DiskTransport::Sas => {
            let mut cdb = [0u8; 16];
            cdb[0] = SCSI_OP_SYNCHRONIZE_CACHE_10;
            exec_ssp_with_ua_retry(ctrl, disk.itct_handle, cdb, 10, Direction::None, None, None, false)
        }
    }
}

/// Parsed subset of the 512-byte ATA `IDENTIFY DEVICE` response.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AtaIdentity {
    /// Whether 48-bit LBA commands are supported.
    pub lba48: bool,
    /// Whether `FLUSH CACHE EXT` is supported (word 83 bit 13).
    pub flush_ext: bool,
    /// Logical sector size in bytes.
    pub block_size: u32,
    /// Total logical sectors on the drive.
    pub block_count: u64,
    /// Trimmed ASCII model string buffer.
    pub model: [u8; 40],
    /// Length of trimmed ASCII model string.
    pub model_len: usize,
    /// ASCII serial number as the drive pads it; bytes that are not printable are spaces.
    pub serial: [u8; 20],
}

/// Parses a 512-byte ATA `IDENTIFY DEVICE` data block.
///
/// Returns `None` for ATAPI devices, drives lacking LBA/DMA support, or invalid geometry.
pub fn parse_ata_identify(data: &[u8; 512]) -> Option<AtaIdentity> {
    let word = |idx: usize| -> u16 { u16::from_le_bytes([data[idx * 2], data[idx * 2 + 1]]) };
    let feature_word = |idx: usize| -> u16 {
        let v = word(idx);
        if (v & 0xc000) == 0x4000 { v } else { 0 }
    };

    // Reject ATAPI (word 0 bit 15) and require both DMA (bit 8) and LBA (bit 9) in word 49.
    if (word(0) & 0x8000) != 0 || (word(49) & 0x0300) != 0x0300 {
        return None;
    }

    let lba48 = (feature_word(83) & (1 << 10)) != 0;
    let flush_ext = (feature_word(83) & (1 << 13)) != 0;
    let block_count = if lba48 {
        let count = u64::from(word(100))
            | (u64::from(word(101)) << 16)
            | (u64::from(word(102)) << 32)
            | (u64::from(word(103)) << 48);
        if count == 0 || (count >> 48) != 0 {
            return None;
        }
        count
    } else {
        let count = u64::from(word(60)) | (u64::from(word(61)) << 16);
        if count == 0 {
            return None;
        }
        count
    };

    let layout = feature_word(106);
    let block_size = if (layout & (1 << 12)) != 0 {
        let words_per_sector = u32::from(word(117)) | (u32::from(word(118)) << 16);
        words_per_sector.checked_mul(2)?
    } else {
        512
    };
    if !(512..=4096).contains(&block_size) || !block_size.is_power_of_two() {
        return None;
    }

    let (model, model_len) = trim_ascii_40(&ata_string::<40>(data, 27));
    let serial = ata_string(data, 10);

    Some(AtaIdentity { lba48, flush_ext, block_size, block_count, model, model_len, serial })
}

/// Returns the ATA string at word `first_word`: each word holds two characters, the first one in its high byte.
fn ata_string<const N: usize>(data: &[u8; 512], first_word: usize) -> [u8; N] {
    core::array::from_fn(|i| {
        let b = data[first_word * 2 + (i ^ 1)];
        if (0x20..0x7f).contains(&b) { b } else { b' ' }
    })
}

fn trim_ascii_40(src: &[u8]) -> ([u8; 40], usize) {
    let mut start = 0usize;
    while start < src.len() && src[start] == b' ' {
        start += 1;
    }
    let mut end = src.len();
    while end > start && src[end - 1] == b' ' {
        end -= 1;
    }
    let mut out = [0u8; 40];
    let len = (end - start).min(out.len());
    out[..len].copy_from_slice(&src[start..start + len]);
    (out, len)
}

fn format_scsi_model(inquiry: &[u8; 36]) -> ([u8; 40], usize) {
    let mut vendor = [0u8; 8];
    for (dst, &src) in vendor.iter_mut().zip(&inquiry[8..16]) {
        *dst = if (0x20..0x7f).contains(&src) { src } else { b' ' };
    }
    let mut product = [0u8; 16];
    for (dst, &src) in product.iter_mut().zip(&inquiry[16..32]) {
        *dst = if (0x20..0x7f).contains(&src) { src } else { b' ' };
    }

    let (v_buf, v_len) = trim_ascii_40(&vendor);
    let (p_buf, p_len) = trim_ascii_40(&product);

    let mut out = [0u8; 40];
    let mut pos = 0usize;
    out[..v_len].copy_from_slice(&v_buf[..v_len]);
    pos += v_len;
    if v_len > 0 && p_len > 0 && pos < out.len() {
        out[pos] = b' ';
        pos += 1;
    }
    let p_copy = p_len.min(out.len() - pos);
    out[pos..pos + p_copy].copy_from_slice(&p_buf[..p_copy]);
    pos += p_copy;
    (out, pos)
}

fn phy_entry_is_ready(entry: &PhyInfoEntry) -> bool {
    LinkState::from_raw(entry.link_state) == Some(LinkState::Up)
        && entry.itct_handle != NO_HANDLE
        && usize::from(entry.itct_handle) >= MAX_PHYS
}

/// Returns whether a device may still appear on the PHY: its link is up without a handle, or its receiver is being
/// adapted, which also happens while the link is not up yet.
fn phy_entry_is_transitional(entry: &PhyInfoEntry) -> bool {
    (entry.flags & PhyInfoEntry::DFE_ACTIVE) != 0
        || (LinkState::from_raw(entry.link_state) == Some(LinkState::Up) && entry.itct_handle == NO_HANDLE)
}

fn ready_phy_signature(table: &PhyInfoTable) -> [(u8, u16); MAX_PHYS] {
    core::array::from_fn(|i| {
        let e = &table.entries[i];
        if phy_entry_is_ready(e) { (e.protocol, e.itct_handle) } else { (0, NO_HANDLE) }
    })
}

fn poll_phy_table<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    max_wait_ms: u32,
    poll_interval_ms: u32,
    settle_ms: u32,
    empty_wait_ms: u32,
) -> Result<PhyInfoTable, DiskError> {
    let step_ms = poll_interval_ms.max(1);
    let mut elapsed_ms = 0u32;
    let mut prev_ready_sig: Option<[(u8, u16); MAX_PHYS]> = None;
    let mut last_discovery_ms: Option<u32> = None;

    loop {
        let table = query_phy_info(ctrl)?;
        let enabled_phys = table
            .entries
            .iter()
            .filter(|e| {
                (e.flags & (PhyInfoEntry::PRESENT | PhyInfoEntry::ENABLED))
                    == (PhyInfoEntry::PRESENT | PhyInfoEntry::ENABLED)
            })
            .count();
        if enabled_phys == 0 {
            return Ok(table);
        }

        let ready_phys = table.entries.iter().filter(|e| phy_entry_is_ready(e)).count();
        let transitional_phys = table.entries.iter().filter(|e| phy_entry_is_transitional(e)).count();

        if ready_phys > 0 {
            let ready_sig = ready_phy_signature(&table);
            if prev_ready_sig != Some(ready_sig) {
                prev_ready_sig = Some(ready_sig);
                last_discovery_ms = Some(elapsed_ms);
            }
            if transitional_phys == 0 {
                if ready_phys >= enabled_phys {
                    return Ok(table);
                }
                if let Some(disc_ms) = last_discovery_ms
                    && elapsed_ms.saturating_sub(disc_ms) >= settle_ms
                {
                    return Ok(table);
                }
            }
        } else if transitional_phys == 0 && elapsed_ms >= empty_wait_ms {
            // No PHY showed any link activity after the empty-HBA grace period: exit promptly on diskless boots.
            return Ok(table);
        }

        if elapsed_ms >= max_wait_ms {
            return Ok(table);
        }
        let sleep_ms = step_ms.min(max_wait_ms - elapsed_ms);
        ctrl.stall_us(u64::from(sleep_ms) * 1000);
        elapsed_ms = elapsed_ms.saturating_add(sleep_ms);
    }
}

fn query_phy_info<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>) -> Result<PhyInfoTable, DiskError> {
    let mut raw = [0u8; PhyInfoTable::SIZE];
    let sqe =
        Sqe { opcode: Opcode::PhyInfo as u16, flags: SqeFlags::new(Direction::FromDevice).raw(), ..Sqe::zeroed() };
    let cqe = ctrl.exec(sqe, None, Some(&mut raw), None, CMD_TIMEOUT_MS)?;
    match cqe.code() {
        Some(StatusCode::Ok) if cqe.residual == 0 => Ok(PhyInfoTable::from_bytes(&raw)),
        Some(StatusCode::Ok) => Err(DiskError::ShortTransfer { residual: cqe.residual }),
        Some(other) => Err(DiskError::FirmwareStatus(other)),
        None => Err(DiskError::Controller(ControllerError::ProtocolViolation)),
    }
}

#[derive(Debug, Clone, Copy)]
struct TargetCandidate {
    itct_handle: u16,
    protocol: PhyProtocol,
    port_id: u8,
    phy_id: u8,
    behind_expander: bool,
    sas_addr: u64,
}

impl TargetCandidate {
    const EMPTY: Self = Self {
        itct_handle: NO_HANDLE,
        protocol: PhyProtocol::None,
        port_id: 0,
        phy_id: 0,
        behind_expander: false,
        sas_addr: 0,
    };
}

struct TargetCandidateList {
    entries: [TargetCandidate; TARGET_LIST_MAX_ENTRIES],
    len: usize,
    expander_count: usize,
    generation: u32,
    discovery_in_progress: bool,
}

impl TargetCandidateList {
    const fn new() -> Self {
        Self {
            entries: [TargetCandidate::EMPTY; TARGET_LIST_MAX_ENTRIES],
            len: 0,
            expander_count: 0,
            generation: 0,
            discovery_in_progress: false,
        }
    }

    fn push(&mut self, item: TargetCandidate) {
        if self.len < TARGET_LIST_MAX_ENTRIES {
            self.entries[self.len] = item;
            self.len += 1;
        }
    }

    fn slice(&self) -> &[TargetCandidate] {
        &self.entries[..self.len]
    }
}

fn candidates_from_phy_table(table: &PhyInfoTable) -> TargetCandidateList {
    let mut out = TargetCandidateList::new();
    for entry in &table.entries {
        if !phy_entry_is_ready(entry) {
            continue;
        }
        match PhyProtocol::from_raw(entry.protocol) {
            Some(proto @ (PhyProtocol::Sata | PhyProtocol::SasSsp)) => out.push(TargetCandidate {
                itct_handle: entry.itct_handle,
                protocol: proto,
                port_id: 0,
                phy_id: entry.phy_id,
                behind_expander: false,
                sas_addr: entry.attached_sas_addr,
            }),
            Some(PhyProtocol::None | PhyProtocol::SasExpander) | None => {}
        }
    }
    out
}

fn query_target_list<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>) -> Result<TargetCandidateList, DiskError> {
    let mut buf = [0u8; TARGET_LIST_BUF_SIZE];
    // The protocol lets firmware limit one transfer to less than the whole buffer.
    let buf_len = TARGET_LIST_BUF_SIZE.min(ctrl.max_transfer_bytes());
    let raw = &mut buf[..buf_len];
    let sqe =
        Sqe { opcode: Opcode::TargetList as u16, flags: SqeFlags::new(Direction::FromDevice).raw(), ..Sqe::zeroed() };
    let cqe = ctrl.exec(sqe, None, Some(&mut *raw), None, CMD_TIMEOUT_MS)?;
    match cqe.code() {
        Some(StatusCode::Ok) => {
            let residual = cqe.residual as usize;
            if residual > buf_len {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }
            let transferred = buf_len - residual;
            if transferred < TargetListHeader::SIZE {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }
            let mut hdr_bytes = [0u8; TargetListHeader::SIZE];
            hdr_bytes.copy_from_slice(&raw[..TargetListHeader::SIZE]);
            let hdr = TargetListHeader::from_bytes(&hdr_bytes);
            let count = usize::from(hdr.count);
            if count > TARGET_LIST_MAX_ENTRIES {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }
            let needed = TargetListHeader::SIZE + count * TargetEntry::SIZE;
            if transferred < needed {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }

            let mut out = TargetCandidateList::new();
            out.generation = hdr.generation;
            out.discovery_in_progress = (hdr.flags & TargetListHeader::DISCOVERY_IN_PROGRESS) != 0;

            for i in 0..count {
                let off = TargetListHeader::SIZE + i * TargetEntry::SIZE;
                let mut ent_bytes = [0u8; TargetEntry::SIZE];
                ent_bytes.copy_from_slice(&raw[off..off + TargetEntry::SIZE]);
                let entry = TargetEntry::from_bytes(&ent_bytes);

                match PhyProtocol::from_raw(entry.protocol) {
                    Some(PhyProtocol::SasExpander) => {
                        out.expander_count += 1;
                    }
                    Some(proto @ (PhyProtocol::Sata | PhyProtocol::SasSsp))
                        if entry.itct_handle != NO_HANDLE && usize::from(entry.itct_handle) >= MAX_PHYS =>
                    {
                        out.push(TargetCandidate {
                            itct_handle: entry.itct_handle,
                            protocol: proto,
                            port_id: entry.port_id,
                            phy_id: entry.expander_phy_id,
                            behind_expander: (entry.flags & TargetEntry::BEHIND_EXPANDER) != 0,
                            sas_addr: entry.sas_addr,
                        });
                    }
                    Some(PhyProtocol::None | PhyProtocol::Sata | PhyProtocol::SasSsp) | None => {}
                }
            }
            Ok(out)
        }
        Some(other) => Err(DiskError::FirmwareStatus(other)),
        None => Err(DiskError::Controller(ControllerError::ProtocolViolation)),
    }
}

fn poll_target_list<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    max_wait_ms: u32,
    poll_interval_ms: u32,
    settle_ms: u32,
    empty_wait_ms: u32,
) -> Result<TargetCandidateList, DiskError> {
    let step_ms = poll_interval_ms.max(1);
    let mut elapsed_ms = 0u32;
    let mut prev_state: Option<(u32, usize, usize)> = None;
    let mut last_change_ms = 0u32;

    loop {
        let transitional_phys = match query_phy_info(ctrl) {
            Ok(table) => table.entries.iter().filter(|e| phy_entry_is_transitional(e)).count(),
            Err(err) if ctrl.is_faulted() => return Err(err),
            Err(_) => 0,
        };

        let snap = query_target_list(ctrl)?;
        let cur_state = (snap.generation, snap.len, snap.expander_count);
        if prev_state != Some(cur_state) {
            prev_state = Some(cur_state);
            last_change_ms = elapsed_ms;
        }

        if !snap.discovery_in_progress && transitional_phys == 0 {
            if snap.len > 0 {
                if elapsed_ms.saturating_sub(last_change_ms) >= settle_ms {
                    return Ok(snap);
                }
            } else if snap.expander_count == 0 && elapsed_ms >= empty_wait_ms {
                // Empty HBA with no expanders, transitional PHYs, or discovery activity: exit promptly.
                return Ok(snap);
            }
        }

        if elapsed_ms >= max_wait_ms {
            return Ok(snap);
        }
        let sleep_ms = step_ms.min(max_wait_ms - elapsed_ms);
        ctrl.stall_us(u64::from(sleep_ms) * 1000);
        elapsed_ms = elapsed_ms.saturating_add(sleep_ms);
    }
}

fn probe_sata_disk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    candidate: &TargetCandidate,
) -> Result<Option<DiskInfo>, DiskError> {
    let mut fis = [0u8; FIS_SIZE];
    fis[0] = FIS_REG_H2D;
    fis[1] = ATA_FIS_FLAG_COMMAND;
    fis[2] = ATA_CMD_IDENTIFY_DEVICE;

    let mut identify = [0u8; 512];
    exec_stp(ctrl, candidate.itct_handle, fis, StpProtocol::Pio, Direction::FromDevice, None, Some(&mut identify))?;

    let Some(ident) = parse_ata_identify(&identify) else {
        return Ok(None);
    };

    Ok(Some(DiskInfo {
        phy_id: candidate.phy_id,
        port_id: candidate.port_id,
        behind_expander: candidate.behind_expander,
        itct_handle: candidate.itct_handle,
        transport: DiskTransport::Sata { lba48: ident.lba48, flush_ext: ident.flush_ext },
        block_size: ident.block_size,
        block_count: ident.block_count,
        model: ident.model,
        model_len: ident.model_len,
        sas_addr: candidate.sas_addr,
        serial: ident.serial,
    }))
}

/// Reads the standard `INQUIRY` data, zero-filled after a short transfer.
fn sas_inquiry<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    itct_handle: u16,
) -> Result<[u8; SCSI_INQUIRY_LEN], DiskError> {
    let mut cdb = [0u8; 16];
    cdb[0] = SCSI_OP_INQUIRY;
    cdb[4] = SCSI_INQUIRY_LEN as u8;
    let mut inquiry = [0u8; SCSI_INQUIRY_LEN];
    exec_ssp_with_ua_retry(ctrl, itct_handle, cdb, 6, Direction::FromDevice, None, Some(&mut inquiry), true)?;
    Ok(inquiry)
}

/// Returns whether a block device is connected: peripheral qualifier 0 and a direct-access or reduced block type.
const fn inquiry_is_disk(inquiry: &[u8; SCSI_INQUIRY_LEN]) -> bool {
    // Byte 0 is the qualifier (bits 7:5) and the type (bits 4:0), so qualifier 0 leaves the type alone.
    matches!(inquiry[0], SCSI_PDT_DIRECT_ACCESS | SCSI_PDT_RBC)
}

/// Returns whether the device answered that it cannot run the command yet.
fn is_transient(err: &DiskError) -> bool {
    match err {
        DiskError::ScsiError { status, sense } => {
            matches!(*status, SCSI_STATUS_BUSY | SCSI_STATUS_TASK_SET_FULL)
                || sense.is_some_and(|sense| matches!(sense.key, SCSI_SENSE_NOT_READY | SCSI_SENSE_UNIT_ATTENTION))
        }
        DiskError::FirmwareStatus(code) => matches!(*code, StatusCode::Busy | StatusCode::Aborted),
        DiskError::Controller(_)
        | DiskError::UnalignedBuffer
        | DiskError::OutOfRange
        | DiskError::LinkDown
        | DiskError::ShortTransfer { .. }
        | DiskError::AtaError { .. }
        | DiskError::InvalidGeometry => false,
    }
}

/// Counts the targets in a row whose probing timed out, across all phases of a scan.
struct ProbeTimeoutGuard {
    consecutive: usize,
}

impl ProbeTimeoutGuard {
    const fn new() -> Self {
        Self { consecutive: 0 }
    }

    /// Records the outcome for one target: any answer other than a timeout shows that the transport works.
    fn record_result<T>(&mut self, res: &Result<T, DiskError>) {
        self.consecutive = match res {
            Err(DiskError::FirmwareStatus(StatusCode::Timeout) | DiskError::Controller(ControllerError::Timeout)) => {
                self.consecutive + 1
            }
            Ok(_) | Err(_) => 0,
        };
    }

    const fn tripped(&self) -> bool {
        self.consecutive >= PROBE_MAX_CONSECUTIVE_TIMEOUTS
    }

    /// Lets the next phase try the targets that a stopped one kept, up to the first timeout.
    fn rearm(&mut self) {
        self.consecutive = self.consecutive.min(PROBE_MAX_CONSECUTIVE_TIMEOUTS - 1);
    }
}

/// Selects up to [`MAX_DISKS`] targets that can be disks.
///
/// A stopped disk answers `INQUIRY`, so enclosures are dropped before any `TEST UNIT READY` or `START STOP UNIT`. A SAS
/// target that is not ready to answer stays: [`probe_sas_disk`] asks again after the spin-up. SATA targets get no
/// command here and leave `guard` alone.
fn select_disk_candidates<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    targets: &TargetCandidateList,
    has_stp: bool,
    has_ssp: bool,
    guard: &mut ProbeTimeoutGuard,
) -> TargetCandidateList {
    let mut out = TargetCandidateList::new();
    for target in targets.slice() {
        if out.len >= MAX_DISKS || ctrl.is_faulted() || guard.tripped() {
            break;
        }
        let may_be_disk = match target.protocol {
            PhyProtocol::Sata => has_stp,
            PhyProtocol::SasSsp if has_ssp => {
                let inquiry = sas_inquiry(ctrl, target.itct_handle);
                guard.record_result(&inquiry);
                match inquiry {
                    Ok(inquiry) => inquiry_is_disk(&inquiry),
                    Err(err) => is_transient(&err),
                }
            }
            PhyProtocol::None | PhyProtocol::SasSsp | PhyProtocol::SasExpander => false,
        };
        if may_be_disk {
            out.push(*target);
        }
    }
    out
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SasSpinState {
    Skip,
    Ready,
    Wait { start_sent: bool },
}

/// Sends one `TEST UNIT READY` and, on demand, `START STOP UNIT`. An error means that the target is not usable.
fn step_sas_tur<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    itct_handle: u16,
    start_sent: bool,
) -> Result<SasSpinState, DiskError> {
    let tur_cdb = [SCSI_OP_TEST_UNIT_READY; 16];
    match exec_ssp_once(ctrl, itct_handle, tur_cdb, 6, Direction::None, None, None, false) {
        Ok(()) => Ok(SasSpinState::Ready),
        Err(DiskError::ScsiError {
            status: SCSI_STATUS_CHECK_CONDITION,
            sense:
                Some(ScsiSense {
                    key: SCSI_SENSE_NOT_READY,
                    asc: SCSI_ASC_LUN_NOT_READY,
                    ascq:
                        SCSI_ASCQ_INIT_CMD_REQUIRED
                        | SCSI_ASCQ_STANDBY
                        | SCSI_ASCQ_NOTIFY_REQUIRED
                        | SCSI_ASCQ_ENABLE_SPINUP_REQUIRED,
                }),
        }) => {
            if !start_sent {
                // Non-blocking spin-up: START STOP UNIT with IMMED=1, START=1 (1B 01 00 00 01 00).
                let mut start_cdb = [0u8; 16];
                start_cdb[0] = SCSI_OP_START_STOP_UNIT;
                start_cdb[1] = 0x01; // IMMED=1
                start_cdb[4] = 0x01; // START=1
                match exec_ssp_once(ctrl, itct_handle, start_cdb, 6, Direction::None, None, None, false) {
                    Ok(()) | Err(DiskError::ScsiError { .. }) => {}
                    Err(err) if is_transient(&err) => {}
                    Err(err) => return Err(err),
                }
            }
            Ok(SasSpinState::Wait { start_sent: true })
        }
        Err(DiskError::ScsiError {
            status: SCSI_STATUS_CHECK_CONDITION,
            sense:
                Some(ScsiSense {
                    key: SCSI_SENSE_NOT_READY,
                    asc: SCSI_ASC_LUN_NOT_READY,
                    ascq: SCSI_ASCQ_CAUSE_NOT_REPORTABLE | SCSI_ASCQ_BECOMING_READY | SCSI_ASCQ_SELF_TEST_IN_PROGRESS,
                }),
        })
        | Err(
            DiskError::ScsiError {
                status: SCSI_STATUS_CHECK_CONDITION,
                sense: Some(ScsiSense { key: SCSI_SENSE_UNIT_ATTENTION, .. }),
            }
            | DiskError::ScsiError { status: SCSI_STATUS_BUSY | SCSI_STATUS_TASK_SET_FULL, .. }
            | DiskError::FirmwareStatus(StatusCode::Busy | StatusCode::Aborted),
        ) => Ok(SasSpinState::Wait { start_sent }),
        Err(err) => Err(err),
    }
}

/// Returns which candidates are SAS targets that became ready, including when `guard` or a fault ends the wait early.
fn spin_up_sas_targets_parallel<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    candidates: &TargetCandidateList,
    guard: &mut ProbeTimeoutGuard,
) -> [bool; TARGET_LIST_MAX_ENTRIES] {
    let mut states = [SasSpinState::Skip; TARGET_LIST_MAX_ENTRIES];
    let mut ready = [false; TARGET_LIST_MAX_ENTRIES];

    // Pass 1: send one quick TUR to every SAS target and immediately trigger IMMED=1 START STOP UNIT on PUIS.
    let mut pending = 0usize;
    for (idx, candidate) in candidates.slice().iter().enumerate() {
        if candidate.protocol != PhyProtocol::SasSsp {
            continue;
        }
        if ctrl.is_faulted() || guard.tripped() {
            return ready;
        }
        let stepped = step_sas_tur(ctrl, candidate.itct_handle, false);
        guard.record_result(&stepped);
        let next = stepped.unwrap_or(SasSpinState::Skip);
        states[idx] = next;
        match next {
            SasSpinState::Ready => ready[idx] = true,
            SasSpinState::Wait { .. } => pending += 1,
            SasSpinState::Skip => {}
        }
    }

    // Pass 2: round-robin poll remaining unready SAS targets under one shared 45 s readiness budget.
    let mut waited_ms = 0u32;
    while pending > 0 && waited_ms < TUR_MAX_WAIT_MS && !ctrl.is_faulted() && !guard.tripped() {
        let step = TUR_POLL_INTERVAL_MS.min(TUR_MAX_WAIT_MS - waited_ms);
        ctrl.stall_us(u64::from(step) * 1000);
        waited_ms = waited_ms.saturating_add(step);
        pending = 0;

        for (idx, candidate) in candidates.slice().iter().enumerate() {
            let SasSpinState::Wait { start_sent } = states[idx] else {
                continue;
            };
            if ctrl.is_faulted() || guard.tripped() {
                return ready;
            }
            let stepped = step_sas_tur(ctrl, candidate.itct_handle, start_sent);
            guard.record_result(&stepped);
            let next = stepped.unwrap_or(SasSpinState::Skip);
            states[idx] = next;
            match next {
                SasSpinState::Ready => ready[idx] = true,
                SasSpinState::Wait { .. } => pending += 1,
                SasSpinState::Skip => {}
            }
        }
    }

    ready
}

fn probe_sas_disk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    candidate: &TargetCandidate,
) -> Result<Option<DiskInfo>, DiskError> {
    // 1. INQUIRY: a disk that was not ready before the spin-up is identified only now.
    let inq = sas_inquiry(ctrl, candidate.itct_handle)?;
    if !inquiry_is_disk(&inq) {
        return Ok(None);
    }
    let (model, model_len) = format_scsi_model(&inq);

    // 2. READ CAPACITY(10), falling back to READ CAPACITY(16) when last_lba == 0xffff_ffff.
    let mut cap10_cdb = [0u8; 16];
    cap10_cdb[0] = SCSI_OP_READ_CAPACITY_10;
    let mut cap10 = [0u8; 8];
    exec_ssp_with_ua_retry(
        ctrl,
        candidate.itct_handle,
        cap10_cdb,
        10,
        Direction::FromDevice,
        None,
        Some(&mut cap10),
        false,
    )?;

    let last_lba_10 = u32::from_be_bytes([cap10[0], cap10[1], cap10[2], cap10[3]]);
    let block_size_10 = u32::from_be_bytes([cap10[4], cap10[5], cap10[6], cap10[7]]);

    let (last_lba, block_size) = if last_lba_10 == u32::MAX {
        let mut cap16_cdb = [0u8; 16];
        cap16_cdb[0] = SCSI_OP_SERVICE_ACTION_IN_16;
        cap16_cdb[1] = SCSI_SA_READ_CAPACITY_16;
        cap16_cdb[10..14].copy_from_slice(&32u32.to_be_bytes());
        let mut cap16 = [0u8; 32];
        exec_ssp_with_ua_retry(
            ctrl,
            candidate.itct_handle,
            cap16_cdb,
            16,
            Direction::FromDevice,
            None,
            Some(&mut cap16),
            false,
        )?;
        let lba = u64::from_be_bytes([cap16[0], cap16[1], cap16[2], cap16[3], cap16[4], cap16[5], cap16[6], cap16[7]]);
        let bsz = u32::from_be_bytes([cap16[8], cap16[9], cap16[10], cap16[11]]);
        (lba, bsz)
    } else {
        (u64::from(last_lba_10), block_size_10)
    };

    if block_size < 512 || !block_size.is_power_of_two() || (block_size as usize) > BOUNCE_SIZE {
        return Err(DiskError::InvalidGeometry);
    }
    let block_count = last_lba.checked_add(1).ok_or(DiskError::InvalidGeometry)?;

    Ok(Some(DiskInfo {
        phy_id: candidate.phy_id,
        port_id: candidate.port_id,
        behind_expander: candidate.behind_expander,
        itct_handle: candidate.itct_handle,
        transport: DiskTransport::Sas,
        block_size,
        block_count,
        model,
        model_len,
        sas_addr: candidate.sas_addr,
        serial: [b' '; 20],
    }))
}

fn validate_io_range(disk: &DiskInfo, lba: u64, byte_len: usize) -> Result<u64, DiskError> {
    if disk.block_size == 0 || disk.block_count == 0 {
        return Err(DiskError::InvalidGeometry);
    }
    let bsz = disk.block_size as usize;
    if !byte_len.is_multiple_of(bsz) {
        return Err(DiskError::UnalignedBuffer);
    }
    let blocks = (byte_len / bsz) as u64;
    let end = lba.checked_add(blocks).ok_or(DiskError::OutOfRange)?;
    if end > disk.block_count {
        return Err(DiskError::OutOfRange);
    }
    Ok(blocks)
}

fn max_blocks_per_io<B: ControllerBus>(ctrl: &Pm8011Controller<B>, disk: &DiskInfo) -> usize {
    let max_by_bounce = (ctrl.max_transfer_bytes() / disk.block_size as usize).max(1);
    match disk.transport {
        DiskTransport::Sata { lba48: true, .. } => max_by_bounce.min(65_536),
        DiskTransport::Sata { lba48: false, .. } => max_by_bounce.min(256),
        DiskTransport::Sas => max_by_bounce.min(usize::from(u16::MAX)),
    }
}

fn sata_rw_chunk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    disk: &DiskInfo,
    lba48: bool,
    lba: u64,
    count: u32,
    data_out: Option<&[u8]>,
    data_in: Option<&mut [u8]>,
) -> Result<(), DiskError> {
    let is_write = data_out.is_some();
    let dir = if is_write { Direction::ToDevice } else { Direction::FromDevice };
    let mut fis = [0u8; FIS_SIZE];
    fis[0] = FIS_REG_H2D;
    fis[1] = ATA_FIS_FLAG_COMMAND;

    if lba48 {
        if count == 0 || count > 65_536 || (lba >> 48) != 0 {
            return Err(DiskError::OutOfRange);
        }
        fis[2] = if is_write { ATA_CMD_WRITE_DMA_EXT } else { ATA_CMD_READ_DMA_EXT };
        fis[4] = lba as u8;
        fis[5] = (lba >> 8) as u8;
        fis[6] = (lba >> 16) as u8;
        fis[7] = ATA_DEVICE_LBA;
        fis[8] = (lba >> 24) as u8;
        fis[9] = (lba >> 32) as u8;
        fis[10] = (lba >> 40) as u8;
        fis[12] = (count & 0xff) as u8;
        fis[13] = ((count >> 8) & 0xff) as u8;
    } else {
        if count == 0 || count > 256 || lba.checked_add(u64::from(count)).is_none_or(|end| end > (1u64 << 28)) {
            return Err(DiskError::OutOfRange);
        }
        fis[2] = if is_write { ATA_CMD_WRITE_DMA } else { ATA_CMD_READ_DMA };
        fis[4] = lba as u8;
        fis[5] = (lba >> 8) as u8;
        fis[6] = (lba >> 16) as u8;
        fis[7] = ATA_DEVICE_LBA | (((lba >> 24) & 0x0f) as u8);
        fis[12] = (count & 0xff) as u8;
    }

    exec_stp(ctrl, disk.itct_handle, fis, StpProtocol::Dma, dir, data_out, data_in)
}

fn sas_rw_chunk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    disk: &DiskInfo,
    lba: u64,
    count: u32,
    data_out: Option<&[u8]>,
    data_in: Option<&mut [u8]>,
) -> Result<(), DiskError> {
    let is_write = data_out.is_some();
    let dir = if is_write { Direction::ToDevice } else { Direction::FromDevice };
    let mut cdb = [0u8; 16];
    let last_lba = lba.saturating_add(u64::from(count.saturating_sub(1)));
    let cdb_len = if last_lba <= u64::from(u32::MAX) && count <= u32::from(u16::MAX) {
        cdb[0] = if is_write { SCSI_OP_WRITE_10 } else { SCSI_OP_READ_10 };
        cdb[2..6].copy_from_slice(&(lba as u32).to_be_bytes());
        cdb[7..9].copy_from_slice(&(count as u16).to_be_bytes());
        10
    } else {
        cdb[0] = if is_write { SCSI_OP_WRITE_16 } else { SCSI_OP_READ_16 };
        cdb[2..10].copy_from_slice(&lba.to_be_bytes());
        cdb[10..14].copy_from_slice(&count.to_be_bytes());
        16
    };

    exec_ssp_with_ua_retry(ctrl, disk.itct_handle, cdb, cdb_len, dir, data_out, data_in, false)
}

fn exec_stp<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    itct_handle: u16,
    fis: [u8; FIS_SIZE],
    protocol: StpProtocol,
    dir: Direction,
    data_out: Option<&[u8]>,
    mut data_in: Option<&mut [u8]>,
) -> Result<(), DiskError> {
    let cmd = StpExecCmd {
        fis,
        protocol: protocol as u8,
        ncq_tag: 0,
        aux_len: FIS_SIZE as u16,
        stp_flags: 0,
        reserved: [0; 4],
    };
    let sqe = Sqe {
        opcode: Opcode::StpExec as u16,
        flags: SqeFlags::new(dir).raw(),
        target_id: itct_handle,
        cmd: cmd.to_bytes(),
        ..Sqe::zeroed()
    };
    let mut d2h = [0u8; FIS_SIZE];
    let mut retries_left = IO_RETRIES;
    let cqe = loop {
        let cqe = ctrl.exec(sqe.clone(), data_out, data_in.as_deref_mut(), Some(&mut d2h), CMD_TIMEOUT_MS)?;
        // `LinkDown` is not repeated: the handle is stale, and a returned device gets another one.
        if retries_left == 0 || !matches!(cqe.code(), Some(StatusCode::Busy | StatusCode::Aborted)) {
            break cqe;
        }
        retries_left -= 1;
        ctrl.stall_us(IO_RETRY_BUSY_US);
    };
    let detail = StpDetail::from_raw(cqe.detail);

    match cqe.code() {
        Some(StatusCode::Ok) => {
            if (detail.status & (ATA_STATUS_ERR | ATA_STATUS_DF)) != 0 {
                return Err(DiskError::AtaError { status: detail.status, error: detail.error });
            }
            if usize::from(detail.fis_len) >= FIS_SIZE && (d2h[2] & (ATA_STATUS_ERR | ATA_STATUS_DF)) != 0 {
                return Err(DiskError::AtaError { status: d2h[2], error: d2h[3] });
            }
            if cqe.residual != 0 {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }
            Ok(())
        }
        Some(StatusCode::DeviceError) => Err(DiskError::AtaError { status: detail.status, error: detail.error }),
        Some(StatusCode::LinkDown) => Err(DiskError::LinkDown),
        Some(other) => Err(DiskError::FirmwareStatus(other)),
        None => Err(DiskError::Controller(ControllerError::ProtocolViolation)),
    }
}

/// Returns how long to wait before the same SSP command may succeed, or `None` when repeating it does not help.
fn ssp_retry_delay_us(err: &DiskError) -> Option<u64> {
    match err {
        DiskError::ScsiError {
            status: SCSI_STATUS_CHECK_CONDITION,
            sense: Some(ScsiSense { key: SCSI_SENSE_UNIT_ATTENTION, .. }),
        } => Some(IO_RETRY_UNIT_ATTENTION_US),
        DiskError::ScsiError {
            status: SCSI_STATUS_CHECK_CONDITION,
            sense:
                Some(ScsiSense { key: SCSI_SENSE_NOT_READY, asc: SCSI_ASC_LUN_NOT_READY, ascq: SCSI_ASCQ_BECOMING_READY }),
        }
        | DiskError::ScsiError { status: SCSI_STATUS_BUSY | SCSI_STATUS_TASK_SET_FULL, .. }
        | DiskError::FirmwareStatus(StatusCode::Busy | StatusCode::Aborted) => Some(IO_RETRY_BUSY_US),
        _ => None,
    }
}

#[allow(clippy::too_many_arguments)]
fn exec_ssp_with_ua_retry<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    itct_handle: u16,
    cdb: [u8; 16],
    cdb_len: u8,
    dir: Direction,
    data_out: Option<&[u8]>,
    mut data_in: Option<&mut [u8]>,
    allow_residual: bool,
) -> Result<(), DiskError> {
    let mut retries_left = IO_RETRIES;
    loop {
        let res = exec_ssp_once(ctrl, itct_handle, cdb, cdb_len, dir, data_out, data_in.as_deref_mut(), allow_residual);
        let Err(err) = res else {
            return Ok(());
        };
        match ssp_retry_delay_us(&err) {
            Some(delay_us) if retries_left > 0 => {
                retries_left -= 1;
                ctrl.stall_us(delay_us);
            }
            Some(_) | None => return Err(err),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn exec_ssp_once<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    itct_handle: u16,
    cdb: [u8; 16],
    cdb_len: u8,
    dir: Direction,
    data_out: Option<&[u8]>,
    data_in: Option<&mut [u8]>,
    allow_residual: bool,
) -> Result<(), DiskError> {
    let cmd = SspExecCmd {
        lun: [0; 8],
        cdb,
        task_attr: TaskAttribute::Simple as u8,
        task_prio: 0,
        aux_len: MAX_SENSE_SIZE,
        cdb_len,
        reserved: [0; 3],
    };
    let sqe = Sqe {
        opcode: Opcode::SspExec as u16,
        flags: SqeFlags::new(dir).raw(),
        target_id: itct_handle,
        cmd: cmd.to_bytes(),
        ..Sqe::zeroed()
    };
    let mut sense = [0u8; MAX_SENSE_SIZE as usize];
    let data_len = data_in.as_ref().map_or(0, |buf| buf.len() as u32);
    let cqe = ctrl.exec(sqe, data_out, data_in, Some(&mut sense), CMD_TIMEOUT_MS)?;

    match cqe.code() {
        Some(StatusCode::Ok) => {
            let max_residual = if allow_residual { data_len.saturating_sub(SCSI_MIN_RESPONSE_LEN) } else { 0 };
            if cqe.residual > max_residual {
                return Err(DiskError::ShortTransfer { residual: cqe.residual });
            }
            Ok(())
        }
        Some(StatusCode::DeviceError) => {
            let detail = SspDetail::from_raw(cqe.detail);
            let parsed_sense = if DataPresent::from_raw(detail.data_present) == Some(DataPresent::Sense) {
                parse_sense(&sense[..usize::from(detail.sense_len)])
            } else {
                None
            };
            Err(DiskError::ScsiError { status: detail.status, sense: parsed_sense })
        }
        Some(StatusCode::LinkDown) => Err(DiskError::LinkDown),
        Some(other) => Err(DiskError::FirmwareStatus(other)),
        None => Err(DiskError::Controller(ControllerError::ProtocolViolation)),
    }
}

/// Decodes SCSI Sense Key, ASC, and ASCQ from fixed (`0x70`/`0x71`) or descriptor (`0x72`/`0x73`) sense data.
pub fn parse_sense(sense: &[u8]) -> Option<ScsiSense> {
    let code = *sense.first()? & 0x7f;
    match code {
        0x70 | 0x71 => {
            let key = *sense.get(2)? & 0x0f;
            let asc = sense.get(12).copied().unwrap_or(0);
            let ascq = sense.get(13).copied().unwrap_or(0);
            Some(ScsiSense { key, asc, ascq })
        }
        0x72 | 0x73 => {
            let key = *sense.get(1)? & 0x0f;
            let asc = sense.get(2).copied().unwrap_or(0);
            let ascq = sense.get(3).copied().unwrap_or(0);
            Some(ScsiSense { key, asc, ascq })
        }
        _ => None,
    }
}

/// Extracts the 4-bit SCSI Sense Key from fixed-format (`0x70`/`0x71`) or descriptor-format (`0x72`/`0x73`) sense data.
pub fn parse_sense_key(sense: &[u8]) -> Option<u8> {
    parse_sense(sense).map(|s| s.key)
}

#[cfg(test)]
mod tests {
    extern crate alloc;
    use alloc::vec;
    use alloc::vec::Vec;
    use core::cell::RefCell;

    use pm8011_proto::cfg::Capabilities;
    use pm8011_proto::queue::{Opcode, StatusCode};
    use pm8011_proto::sas::{
        DataPresent, FIS_REG_D2H, LinkRate, LinkState, NO_HANDLE, PhyInfoEntry, PhyInfoTable, PhyProtocol, SspDetail,
        SspExecCmd, StpDetail, StpExecCmd,
    };

    use super::*;
    use crate::controller::test_support::{MockBus, MockCommandResult};

    fn make_ata_identify(model: &str, lba48: bool, sectors: u64, sector_size: u32) -> [u8; 512] {
        let mut buf = [0u8; 512];
        let mut put_word = |idx: usize, val: u16| {
            buf[idx * 2..idx * 2 + 2].copy_from_slice(&val.to_le_bytes());
        };
        put_word(49, 0x0300); // LBA + DMA
        if lba48 {
            put_word(83, 0x4000 | (1 << 10) | (1 << 13));
            put_word(100, sectors as u16);
            put_word(101, (sectors >> 16) as u16);
            put_word(102, (sectors >> 32) as u16);
            put_word(103, (sectors >> 48) as u16);
        } else {
            put_word(83, 0x4000);
            put_word(60, sectors as u16);
            put_word(61, (sectors >> 16) as u16);
        }
        if sector_size != 512 {
            put_word(106, 0x4000 | (1 << 12));
            let words = sector_size / 2;
            put_word(117, words as u16);
            put_word(118, (words >> 16) as u16);
        }
        let mut padded = [b' '; 40];
        let src = model.as_bytes();
        padded[..src.len().min(40)].copy_from_slice(&src[..src.len().min(40)]);
        for i in 0..40 {
            buf[27 * 2 + (i ^ 1)] = padded[i];
        }
        buf
    }

    fn make_phy_table(entries: &[(u8, PhyProtocol, u16)]) -> PhyInfoTable {
        let mut table = PhyInfoTable::zeroed();
        for (i, slot) in table.entries.iter_mut().enumerate() {
            slot.phy_id = i as u8;
            slot.flags = PhyInfoEntry::PRESENT | PhyInfoEntry::ENABLED;
            slot.link_state = LinkState::Down as u8;
            slot.itct_handle = NO_HANDLE;
        }
        for &(phy_id, proto, handle) in entries {
            let slot = &mut table.entries[usize::from(phy_id)];
            slot.link_state = LinkState::Up as u8;
            slot.link_rate = LinkRate::Gen3 as u8;
            slot.protocol = proto as u8;
            slot.itct_handle = handle;
        }
        table
    }

    fn d2h_ok_fis() -> Vec<u8> {
        let mut fis = vec![0u8; FIS_SIZE];
        fis[0] = FIS_REG_D2H;
        fis[2] = 0x50; // DRDY | DSC
        fis
    }

    #[test]
    fn ata_identify_parses_lba48_lba28_and_4kn_geometries() {
        let raw48 = make_ata_identify("Samsung SSD 870 EVO", true, 1_953_525_168, 512);
        let id48 = parse_ata_identify(&raw48).unwrap();
        assert_eq!((id48.lba48, id48.block_size, id48.block_count), (true, 512, 1_953_525_168));
        assert_eq!(&id48.model[..id48.model_len], b"Samsung SSD 870 EVO");

        let raw28 = make_ata_identify("Legacy Disk 28", false, 200_000, 512);
        let id28 = parse_ata_identify(&raw28).unwrap();
        assert_eq!((id28.lba48, id28.block_size, id28.block_count), (false, 512, 200_000));
        assert_eq!(&id28.model[..id28.model_len], b"Legacy Disk 28");

        let raw4k = make_ata_identify("HGST 4Kn Drive", true, 500_000_000, 4096);
        let id4k = parse_ata_identify(&raw4k).unwrap();
        assert_eq!((id4k.lba48, id4k.block_size, id4k.block_count), (true, 4096, 500_000_000));

        // ATAPI device (word 0 bit 15) must be skipped.
        let mut atapi = raw48;
        atapi[1] = 0x80;
        assert_eq!(parse_ata_identify(&atapi), None);
    }

    #[test]
    fn sata_lba48_and_lba28_scan_chunked_rw_and_flush_use_itct_handle() {
        let table = make_phy_table(&[(1, PhyProtocol::Sata, 11), (2, PhyProtocol::Sata, 12)]);
        let id48 = make_ata_identify("SATA 48", true, 1024, 512);
        let id28 = make_ata_identify("SATA 28", false, 512, 512);
        let storage48 = RefCell::new(vec![0u8; 1024 * 512]);
        let storage28 = RefCell::new(vec![0u8; 512 * 512]);
        let flushes = RefCell::new(Vec::<(u16, u8)>::new());

        let bus = MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP)).with_handler(
            move |sqe, data_out| match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                }
                Some(Opcode::StpExec) => {
                    let cmd = StpExecCmd::from_bytes(&sqe.cmd);
                    assert!(cmd.is_valid());
                    // The driver does not ask for the D2H FIS of a successful command.
                    assert_eq!(cmd.stp_flags, 0);
                    let detail = StpDetail { status: 0x50, error: 0, fis_len: FIS_SIZE as u8 }.to_raw();
                    match (sqe.target_id, cmd.fis[2]) {
                        (11, ATA_CMD_IDENTIFY_DEVICE) => MockCommandResult {
                            detail,
                            data_in: id48.to_vec(),
                            aux_in: d2h_ok_fis(),
                            ..MockCommandResult::ok()
                        },
                        (12, ATA_CMD_IDENTIFY_DEVICE) => MockCommandResult {
                            detail,
                            data_in: id28.to_vec(),
                            aux_in: d2h_ok_fis(),
                            ..MockCommandResult::ok()
                        },
                        (11, ATA_CMD_WRITE_DMA_EXT) => {
                            let lba = u64::from(cmd.fis[4])
                                | (u64::from(cmd.fis[5]) << 8)
                                | (u64::from(cmd.fis[6]) << 16)
                                | (u64::from(cmd.fis[8]) << 24);
                            let off = (lba * 512) as usize;
                            storage48.borrow_mut()[off..off + data_out.len()].copy_from_slice(data_out);
                            MockCommandResult { detail, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                        }
                        (11, ATA_CMD_READ_DMA_EXT) => {
                            let lba = u64::from(cmd.fis[4])
                                | (u64::from(cmd.fis[5]) << 8)
                                | (u64::from(cmd.fis[6]) << 16)
                                | (u64::from(cmd.fis[8]) << 24);
                            let off = (lba * 512) as usize;
                            let data_in = storage48.borrow()[off..off + sqe.data_len as usize].to_vec();
                            MockCommandResult { detail, data_in, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                        }
                        (12, ATA_CMD_WRITE_DMA) => {
                            let lba = u64::from(cmd.fis[4])
                                | (u64::from(cmd.fis[5]) << 8)
                                | (u64::from(cmd.fis[6]) << 16)
                                | (u64::from(cmd.fis[7] & 0x0f) << 24);
                            let off = (lba * 512) as usize;
                            storage28.borrow_mut()[off..off + data_out.len()].copy_from_slice(data_out);
                            MockCommandResult { detail, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                        }
                        (12, ATA_CMD_READ_DMA) => {
                            let lba = u64::from(cmd.fis[4])
                                | (u64::from(cmd.fis[5]) << 8)
                                | (u64::from(cmd.fis[6]) << 16)
                                | (u64::from(cmd.fis[7] & 0x0f) << 24);
                            let off = (lba * 512) as usize;
                            let data_in = storage28.borrow()[off..off + sqe.data_len as usize].to_vec();
                            MockCommandResult { detail, data_in, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                        }
                        (handle, op @ (ATA_CMD_FLUSH_CACHE | ATA_CMD_FLUSH_CACHE_EXT)) => {
                            assert_eq!(sqe.data_len, 0);
                            assert_eq!(sqe.sgl_addr, 0);
                            flushes.borrow_mut().push((handle, op));
                            MockCommandResult { detail, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                        }
                        other => panic!("unexpected STP command: {other:?}"),
                    }
                }
                other => panic!("unexpected opcode: {other:?}"),
            },
        );

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        assert_eq!(disks.len(), 2);

        let d48 = disks.get(0).unwrap();
        let sata48 = DiskTransport::Sata { lba48: true, flush_ext: true };
        assert_eq!((d48.phy_id, d48.itct_handle, d48.transport), (1, 11, sata48));
        assert_eq!(d48.model_str(), "SATA 48");

        // Write and read back 130 sectors (66,560 B > 64 KiB bounce buffer => 2 chunks).
        let write_buf: Vec<u8> = (0..(130 * 512)).map(|i| (i % 251) as u8).collect();
        write_blocks(&mut ctrl, d48, 10, &write_buf).unwrap();
        let mut read_buf = vec![0u8; write_buf.len()];
        read_blocks(&mut ctrl, d48, 10, &mut read_buf).unwrap();
        assert_eq!(read_buf, write_buf);
        flush(&mut ctrl, d48).unwrap();

        let d28 = disks.get(1).unwrap();
        let sata28 = DiskTransport::Sata { lba48: false, flush_ext: false };
        assert_eq!((d28.phy_id, d28.itct_handle, d28.transport), (2, 12, sata28));
        let write28 = vec![0x7c; 2 * 512];
        write_blocks(&mut ctrl, d28, 3, &write28).unwrap();
        let mut read28 = vec![0u8; 2 * 512];
        read_blocks(&mut ctrl, d28, 3, &mut read28).unwrap();
        assert_eq!(read28, write28);
        flush(&mut ctrl, d28).unwrap();

        // Out-of-range and unaligned buffers are refused cleanly.
        assert_eq!(read_blocks(&mut ctrl, d28, 0, &mut [0u8; 511]), Err(DiskError::UnalignedBuffer));
        assert_eq!(read_blocks(&mut ctrl, d28, 512, &mut [0u8; 512]), Err(DiskError::OutOfRange));
    }

    #[test]
    fn sata_flush_command_follows_identify_word_83_bit_13_and_not_lba48() {
        use alloc::rc::Rc;

        // (handle, IDENTIFY word 83, expected flush command)
        const DISKS: [(u16, u16, u8); 3] = [
            (11, 0x4000 | (1 << 10) | (1 << 13), 0xea),
            (12, 0x4000 | (1 << 10), 0xe7),
            // Bits 15:14 are not 01, so the word is not valid.
            (13, (1 << 10) | (1 << 13), 0xe7),
        ];
        let table = make_phy_table(&[0u8, 1, 2].map(|phy| (phy, PhyProtocol::Sata, 11 + u16::from(phy))));
        let flushes = Rc::new(RefCell::new(Vec::<(u16, u8)>::new()));
        let seen = Rc::clone(&flushes);

        let bus = MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP)).with_handler(
            move |sqe, _data_out| match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                }
                Some(Opcode::StpExec) => {
                    let cmd = StpExecCmd::from_bytes(&sqe.cmd);
                    let detail = StpDetail { status: 0x50, error: 0, fis_len: FIS_SIZE as u8 }.to_raw();
                    let mut data_in = Vec::new();
                    if cmd.fis[2] == ATA_CMD_IDENTIFY_DEVICE {
                        let (_, word83, _) = DISKS[usize::from(sqe.target_id - 11)];
                        let mut id = make_ata_identify("SATA", false, 512, 512);
                        id[83 * 2..83 * 2 + 2].copy_from_slice(&word83.to_le_bytes());
                        id[100 * 2..100 * 2 + 2].copy_from_slice(&512u16.to_le_bytes());
                        data_in = id.to_vec();
                    } else {
                        seen.borrow_mut().push((sqe.target_id, cmd.fis[2]));
                    }
                    MockCommandResult { detail, data_in, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                }
                other => panic!("unexpected opcode: {other:?}"),
            },
        );

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        for disk in disks.iter() {
            flush(&mut ctrl, disk).unwrap();
        }
        assert_eq!(*flushes.borrow(), DISKS.map(|(handle, _, command)| (handle, command)));
    }

    #[test]
    fn sas_tur_retry_inquiry_read_capacity_10_and_16_rw_10_and_16_and_flush() {
        let table = make_phy_table(&[
            (0, PhyProtocol::SasSsp, 20), // >2 TiB disk exercising READ CAPACITY(16) + READ/WRITE(16)
            (3, PhyProtocol::SasSsp, 21), // SES enclosure (PDT 0x0d) -> must be skipped
        ]);
        let tur_calls = RefCell::new(0u32);
        let ops_seen = RefCell::new(Vec::<u8>::new());

        let bus = MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP)).with_handler(
            move |sqe, data_out| match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                }
                Some(Opcode::SspExec) => {
                    let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                    assert!(cmd.is_valid());
                    let op = cmd.cdb[0];
                    if sqe.target_id == 20 {
                        ops_seen.borrow_mut().push(op);
                    }
                    match (sqe.target_id, op) {
                        (20, SCSI_OP_TEST_UNIT_READY) => {
                            let mut n = tur_calls.borrow_mut();
                            *n += 1;
                            if *n == 1 {
                                // First TUR returns Unit Attention (fixed sense format).
                                let mut sense = vec![0u8; 18];
                                sense[0] = 0x70;
                                sense[2] = SCSI_SENSE_UNIT_ATTENTION;
                                return MockCommandResult {
                                    status: StatusCode::DeviceError,
                                    residual: 0,
                                    detail: SspDetail {
                                        status: SCSI_STATUS_CHECK_CONDITION,
                                        sense_len: 18,
                                        data_present: DataPresent::Sense as u8,
                                    }
                                    .to_raw(),
                                    data_in: Vec::new(),
                                    aux_in: sense,
                                };
                            }
                            MockCommandResult::ok()
                        }
                        (20, SCSI_OP_INQUIRY) => {
                            let mut inq = vec![0u8; 36];
                            inq[0] = SCSI_PDT_DIRECT_ACCESS;
                            inq[8..16].copy_from_slice(b"SEAGATE ");
                            inq[16..32].copy_from_slice(b"ST4000NM0023    ");
                            MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                        }
                        (21, SCSI_OP_INQUIRY) => {
                            let mut inq = vec![0u8; 36];
                            inq[0] = 0x0d; // Enclosure Services Device -> skip!
                            MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                        }
                        (20, SCSI_OP_READ_CAPACITY_10) => {
                            let mut cap = vec![0u8; 8];
                            cap[0..4].copy_from_slice(&u32::MAX.to_be_bytes());
                            cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                            MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                        }
                        (20, SCSI_OP_SERVICE_ACTION_IN_16) => {
                            assert_eq!(cmd.cdb[1], SCSI_SA_READ_CAPACITY_16);
                            let mut cap = vec![0u8; 32];
                            let last_lba: u64 = 0x1_0000_0100; // > u32::MAX
                            cap[0..8].copy_from_slice(&last_lba.to_be_bytes());
                            cap[8..12].copy_from_slice(&512u32.to_be_bytes());
                            MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                        }
                        (20, SCSI_OP_READ_10) => {
                            let lba = u32::from_be_bytes([cmd.cdb[2], cmd.cdb[3], cmd.cdb[4], cmd.cdb[5]]);
                            assert_eq!(lba, 42);
                            MockCommandResult { data_in: vec![0x33; sqe.data_len as usize], ..MockCommandResult::ok() }
                        }
                        (20, SCSI_OP_WRITE_16) => {
                            let lba = u64::from_be_bytes([
                                cmd.cdb[2], cmd.cdb[3], cmd.cdb[4], cmd.cdb[5], cmd.cdb[6], cmd.cdb[7], cmd.cdb[8],
                                cmd.cdb[9],
                            ]);
                            assert_eq!(lba, 0x1_0000_0005);
                            assert_eq!(data_out, &[0x99; 512]);
                            MockCommandResult::ok()
                        }
                        (20, SCSI_OP_READ_16) => {
                            let lba = u64::from_be_bytes([
                                cmd.cdb[2], cmd.cdb[3], cmd.cdb[4], cmd.cdb[5], cmd.cdb[6], cmd.cdb[7], cmd.cdb[8],
                                cmd.cdb[9],
                            ]);
                            assert_eq!(lba, 0x1_0000_0005);
                            MockCommandResult { data_in: vec![0x99; 512], ..MockCommandResult::ok() }
                        }
                        (20, SCSI_OP_SYNCHRONIZE_CACHE_10) => {
                            assert_eq!(sqe.data_len, 0);
                            assert_eq!(sqe.sgl_addr, 0);
                            MockCommandResult::ok()
                        }
                        other => panic!("unexpected SSP command: {other:?}"),
                    }
                }
                other => panic!("unexpected opcode: {other:?}"),
            },
        );

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        assert_eq!(disks.len(), 1);
        let disk = disks.get(0).unwrap();
        assert_eq!((disk.phy_id, disk.itct_handle, disk.transport), (0, 20, DiskTransport::Sas));
        assert_eq!(disk.model_str(), "SEAGATE ST4000NM0023");
        assert_eq!(disk.block_size, 512);
        assert_eq!(disk.block_count, 0x1_0000_0101);

        // Low LBA uses READ(10).
        let mut low = [0u8; 512];
        read_blocks(&mut ctrl, disk, 42, &mut low).unwrap();
        assert_eq!(low, [0x33; 512]);

        // High LBA > u32::MAX uses WRITE(16) and READ(16).
        write_blocks(&mut ctrl, disk, 0x1_0000_0005, &[0x99; 512]).unwrap();
        let mut high = [0u8; 512];
        read_blocks(&mut ctrl, disk, 0x1_0000_0005, &mut high).unwrap();
        assert_eq!(high, [0x99; 512]);

        flush(&mut ctrl, disk).unwrap();
    }

    #[test]
    fn sense_key_parser_handles_fixed_and_descriptor_formats() {
        assert_eq!(parse_sense_key(&[0x70, 0x00, 0x06, 0x00]), Some(0x06));
        assert_eq!(parse_sense_key(&[0xf1, 0x00, 0x22]), Some(0x02));
        assert_eq!(parse_sense_key(&[0x72, 0x05]), Some(0x05));
        assert_eq!(parse_sense_key(&[0x73, 0x0b]), Some(0x0b));
        assert_eq!(parse_sense_key(&[0x00, 0x01, 0x02]), None);
        assert_eq!(parse_sense_key(&[]), None);
    }

    #[test]
    fn sata_4kn_chunked_io_and_ata_error_propagation() {
        let table = make_phy_table(&[(4, PhyProtocol::Sata, 14)]);
        let id4k = make_ata_identify("WDC 4Kn Enterprise", true, 64, 4096);
        let chunks = RefCell::new(Vec::<(u64, u32)>::new());

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::StpExec) => {
                        let cmd = StpExecCmd::from_bytes(&sqe.cmd);
                        let detail = StpDetail { status: 0x50, error: 0, fis_len: FIS_SIZE as u8 }.to_raw();
                        match cmd.fis[2] {
                            ATA_CMD_IDENTIFY_DEVICE => MockCommandResult {
                                detail,
                                data_in: id4k.to_vec(),
                                aux_in: d2h_ok_fis(),
                                ..MockCommandResult::ok()
                            },
                            ATA_CMD_READ_DMA_EXT => {
                                let lba = u64::from(cmd.fis[4]) | (u64::from(cmd.fis[5]) << 8);
                                let count = u32::from(cmd.fis[12]) | (u32::from(cmd.fis[13]) << 8);
                                chunks.borrow_mut().push((lba, count));
                                if lba == 50 {
                                    // Simulate media error in ATA status/error registers.
                                    let err_detail =
                                        StpDetail { status: 0x51, error: 0x40, fis_len: FIS_SIZE as u8 }.to_raw();
                                    return MockCommandResult {
                                        status: StatusCode::DeviceError,
                                        residual: 0,
                                        detail: err_detail,
                                        data_in: Vec::new(),
                                        aux_in: vec![
                                            FIS_REG_D2H,
                                            0,
                                            0x51,
                                            0x40,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                            0,
                                        ],
                                    };
                                }
                                MockCommandResult {
                                    detail,
                                    data_in: vec![0x5a; sqe.data_len as usize],
                                    aux_in: d2h_ok_fis(),
                                    ..MockCommandResult::ok()
                                }
                            }
                            other => panic!("unexpected ATA op {other:#04x}"),
                        }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 100, 10, 20, 50).unwrap();
        let disk = disks.get(0).unwrap();
        assert_eq!((disk.block_size, disk.block_count), (4096, 64));

        // 17 blocks of 4 KiB = 68 KiB => split into 16 blocks (64 KiB) + 1 block (4 KiB).
        let mut buf = vec![0u8; 17 * 4096];
        read_blocks(&mut ctrl, disk, 2, &mut buf).unwrap();
        assert!(buf.iter().all(|&b| b == 0x5a));

        assert_eq!(
            read_blocks(&mut ctrl, disk, 50, &mut [0u8; 4096]),
            Err(DiskError::AtaError { status: 0x51, error: 0x40 })
        );
    }

    #[test]
    fn sas_read_capacity_10_skips_rc16_and_retries_unit_attention_on_io() {
        let table = make_phy_table(&[(5, PhyProtocol::SasSsp, 25)]);
        let read_attempts = RefCell::new(0u32);

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::SspExec) => {
                        let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                        match cmd.cdb[0] {
                            SCSI_OP_TEST_UNIT_READY => MockCommandResult::ok(),
                            SCSI_OP_INQUIRY => {
                                let mut inq = vec![0u8; 36];
                                inq[0] = SCSI_PDT_RBC;
                                inq[8..16].copy_from_slice(b"HP      ");
                                inq[16..32].copy_from_slice(b"EG0300FBVFL     ");
                                MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_CAPACITY_10 => {
                                let mut cap = vec![0u8; 8];
                                cap[0..4].copy_from_slice(&999u32.to_be_bytes());
                                cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                                MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_SERVICE_ACTION_IN_16 => panic!("RC16 must not be called when RC10 < u32::MAX"),
                            SCSI_OP_READ_10 => {
                                let lba = u32::from_be_bytes([cmd.cdb[2], cmd.cdb[3], cmd.cdb[4], cmd.cdb[5]]);
                                if lba == 900 {
                                    return MockCommandResult {
                                        status: StatusCode::LinkDown,
                                        ..MockCommandResult::ok()
                                    };
                                }
                                let mut n = read_attempts.borrow_mut();
                                *n += 1;
                                if *n == 1 {
                                    let mut sense = vec![0u8; 8];
                                    sense[0] = 0x72; // Descriptor format Unit Attention
                                    sense[1] = SCSI_SENSE_UNIT_ATTENTION;
                                    return MockCommandResult {
                                        status: StatusCode::DeviceError,
                                        residual: 0,
                                        detail: SspDetail {
                                            status: SCSI_STATUS_CHECK_CONDITION,
                                            sense_len: 8,
                                            data_present: DataPresent::Sense as u8,
                                        }
                                        .to_raw(),
                                        data_in: Vec::new(),
                                        aux_in: sense,
                                    };
                                }
                                MockCommandResult { data_in: vec![0xc3; 512], ..MockCommandResult::ok() }
                            }
                            other => panic!("unexpected SCSI op {other:#04x}"),
                        }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 100, 10, 20, 50).unwrap();
        let disk = disks.get(0).unwrap();
        assert_eq!((disk.block_count, disk.model_str()), (1000, "HP EG0300FBVFL"));

        let mut buf = [0u8; 512];
        read_blocks(&mut ctrl, disk, 1, &mut buf).unwrap();
        assert_eq!(buf, [0xc3; 512]);
        assert_eq!(read_blocks(&mut ctrl, disk, 900, &mut buf), Err(DiskError::LinkDown));
    }

    #[test]
    fn scan_disks_returns_empty_without_sas_or_sata_capabilities() {
        let bus = MockBus::new_ready(Capabilities::DMA_64BIT);
        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 100, 10, 20, 50).unwrap();
        assert!(disks.is_empty());
    }

    #[test]
    fn parse_sense_decodes_key_asc_ascq_for_fixed_and_descriptor_formats() {
        let mut fixed = [0u8; 18];
        fixed[0] = 0x70;
        fixed[2] = 0x02;
        fixed[12] = 0x04;
        fixed[13] = 0x02;
        assert_eq!(parse_sense(&fixed), Some(ScsiSense { key: 0x02, asc: 0x04, ascq: 0x02 }));

        let desc = [0x72, 0x02, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00];
        assert_eq!(parse_sense(&desc), Some(ScsiSense { key: 0x02, asc: 0x04, ascq: 0x01 }));
        assert_eq!(parse_sense(&[0x71, 0x00, 0x06]), Some(ScsiSense { key: 0x06, asc: 0, ascq: 0 }));
        assert_eq!(parse_sense(&[0x70, 0x00]), None);
    }

    #[test]
    fn phy_scan_waits_for_slow_hdd_and_transitional_phy_and_exits_promptly_when_empty() {
        // Case 1: fast SSD on PHY 0 at t=0, slow HDD on PHY 1 transitions Up+NO_HANDLE at t=100ms, ready at t=350ms.
        let polls = RefCell::new(0u32);
        let id_ssd = make_ata_identify("Fast SSD", true, 128, 512);
        let id_hdd = make_ata_identify("Slow Spinning HDD", true, 256, 512);

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        let mut n = polls.borrow_mut();
                        let cur = *n;
                        *n += 1;
                        let mut table = make_phy_table(&[(0, PhyProtocol::Sata, 10)]);
                        if cur == 1 || cur == 2 || cur == 3 {
                            // PHY 1 is Up with NO_HANDLE (awaiting initial D2H FIS): scan must NOT exit early!
                            table.entries[1].link_state = LinkState::Up as u8;
                            table.entries[1].protocol = PhyProtocol::Sata as u8;
                            table.entries[1].itct_handle = NO_HANDLE;
                        } else if cur >= 4 {
                            table.entries[1].link_state = LinkState::Up as u8;
                            table.entries[1].protocol = PhyProtocol::Sata as u8;
                            table.entries[1].itct_handle = 11;
                        }
                        MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::StpExec) => {
                        let detail = StpDetail { status: 0x50, error: 0, fis_len: FIS_SIZE as u8 }.to_raw();
                        let data_in = if sqe.target_id == 10 { id_ssd.to_vec() } else { id_hdd.to_vec() };
                        MockCommandResult { detail, data_in, aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 15_000, 100, 200, 300).unwrap();
        assert_eq!(disks.len(), 2);
        assert_eq!(disks.get(0).unwrap().model_str(), "Fast SSD");
        assert_eq!(disks.get(1).unwrap().model_str(), "Slow Spinning HDD");

        // Case 2: empty HBA (all 8 PHYs Down) exits at empty_wait_ms (300 ms), NOT max_wait_ms (15,000 ms).
        let empty_table = make_phy_table(&[]);
        let bus_empty =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_STP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        MockCommandResult { data_in: empty_table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });
        let mut ctrl_empty = Pm8011Controller::init(bus_empty).unwrap();
        let none = scan_disks_with_poll(&mut ctrl_empty, 15_000, 100, 2_000, 300).unwrap();
        assert!(none.is_empty());
        assert_eq!(ctrl_empty.bus().stalled_us, 300_000);
    }

    #[test]
    fn sas_puis_sends_start_stop_unit_polls_becoming_ready_and_retries_busy() {
        use alloc::rc::Rc;

        let table = make_phy_table(&[(2, PhyProtocol::SasSsp, 22)]);
        let step = RefCell::new(0u32);
        let start_stop_seen = Rc::new(RefCell::new(false));
        let start_stop_seen_h = Rc::clone(&start_stop_seen);

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::SspExec) => {
                        let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                        match cmd.cdb[0] {
                            SCSI_OP_TEST_UNIT_READY => {
                                let mut s = step.borrow_mut();
                                let cur = *s;
                                *s += 1;
                                match cur {
                                    0 => {
                                        // 02/04/02 PUIS (fixed sense) -> triggers START STOP UNIT
                                        let mut sense = vec![0u8; 18];
                                        sense[0] = 0x70;
                                        sense[2] = 0x02;
                                        sense[12] = 0x04;
                                        sense[13] = 0x02;
                                        MockCommandResult {
                                            status: StatusCode::DeviceError,
                                            residual: 0,
                                            detail: SspDetail {
                                                status: SCSI_STATUS_CHECK_CONDITION,
                                                sense_len: 18,
                                                data_present: DataPresent::Sense as u8,
                                            }
                                            .to_raw(),
                                            data_in: Vec::new(),
                                            aux_in: sense,
                                        }
                                    }
                                    1 => {
                                        // 02/04/01 Becoming Ready (descriptor sense)
                                        let sense = vec![0x72, 0x02, 0x04, 0x01, 0, 0, 0, 0];
                                        MockCommandResult {
                                            status: StatusCode::DeviceError,
                                            residual: 0,
                                            detail: SspDetail {
                                                status: SCSI_STATUS_CHECK_CONDITION,
                                                sense_len: 8,
                                                data_present: DataPresent::Sense as u8,
                                            }
                                            .to_raw(),
                                            data_in: Vec::new(),
                                            aux_in: sense,
                                        }
                                    }
                                    2 => {
                                        // SCSI BUSY (0x08)
                                        MockCommandResult {
                                            status: StatusCode::DeviceError,
                                            residual: 0,
                                            detail: SspDetail {
                                                status: SCSI_STATUS_BUSY,
                                                sense_len: 0,
                                                data_present: DataPresent::None as u8,
                                            }
                                            .to_raw(),
                                            data_in: Vec::new(),
                                            aux_in: Vec::new(),
                                        }
                                    }
                                    3 => MockCommandResult { status: StatusCode::Busy, ..MockCommandResult::ok() },
                                    _ => MockCommandResult::ok(),
                                }
                            }
                            SCSI_OP_START_STOP_UNIT => {
                                assert_eq!(&cmd.cdb[..6], &[0x1b, 0x01, 0x00, 0x00, 0x01, 0x00]);
                                *start_stop_seen_h.borrow_mut() = true;
                                MockCommandResult::ok()
                            }
                            SCSI_OP_INQUIRY => {
                                // Short INQUIRY transfer (non-zero residual) must be accepted.
                                let mut inq = vec![0u8; 32];
                                inq[0] = SCSI_PDT_DIRECT_ACCESS;
                                inq[8..16].copy_from_slice(b"SEAGATE ");
                                inq[16..32].copy_from_slice(b"ST300MM0006     ");
                                MockCommandResult { residual: 4, data_in: inq, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_CAPACITY_10 => {
                                let mut cap = vec![0u8; 8];
                                cap[0..4].copy_from_slice(&1023u32.to_be_bytes());
                                cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                                MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                            }
                            other => panic!("unexpected SCSI op {other:#04x}"),
                        }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        assert_eq!(disks.len(), 1);
        assert_eq!(disks.get(0).unwrap().model_str(), "SEAGATE ST300MM0006");
        // Verify START STOP UNIT was actually sent during PUIS recovery.
        assert!(*start_stop_seen.borrow());
    }

    #[test]
    fn non_zero_residual_is_rejected_on_block_rw_and_phy_info_and_2tib_boundary_uses_rw16() {
        use alloc::rc::Rc;

        let table = make_phy_table(&[(0, PhyProtocol::SasSsp, 20)]);
        let ops_seen = Rc::new(RefCell::new(Vec::<u8>::new()));
        let ops_seen_h = Rc::clone(&ops_seen);
        let inject_residual = Rc::new(RefCell::new(false));
        let inject_residual_h = Rc::clone(&inject_residual);

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        let residual = if *inject_residual_h.borrow() { 64 } else { 0 };
                        MockCommandResult { residual, data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::SspExec) => {
                        let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                        ops_seen_h.borrow_mut().push(cmd.cdb[0]);
                        match cmd.cdb[0] {
                            SCSI_OP_TEST_UNIT_READY => MockCommandResult::ok(),
                            SCSI_OP_INQUIRY => {
                                let mut inq = vec![0u8; 36];
                                inq[0] = SCSI_PDT_DIRECT_ACCESS;
                                inq[8..16].copy_from_slice(b"HGST    ");
                                inq[16..32].copy_from_slice(b"HUS724040AL     ");
                                MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_CAPACITY_10 => {
                                let mut cap = vec![0u8; 8];
                                cap[0..4].copy_from_slice(&u32::MAX.to_be_bytes());
                                cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                                MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_SERVICE_ACTION_IN_16 => {
                                let mut cap = vec![0u8; 32];
                                let last_lba = u64::from(u32::MAX) + 100;
                                cap[0..8].copy_from_slice(&last_lba.to_be_bytes());
                                cap[8..12].copy_from_slice(&512u32.to_be_bytes());
                                MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_10 => {
                                assert_eq!(&cmd.cdb[2..9], &[0xff, 0xff, 0xff, 0xff, 0, 0, 1]);
                                MockCommandResult { data_in: vec![0xbb; 512], ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_16 => {
                                let residual = if *inject_residual_h.borrow() { 512 } else { 0 };
                                MockCommandResult {
                                    residual,
                                    data_in: vec![0xaa; sqe.data_len as usize],
                                    ..MockCommandResult::ok()
                                }
                            }
                            other => panic!("unexpected SCSI op {other:#04x}"),
                        }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        let disk = disks.get(0).unwrap();

        // READ(10) still addresses the block at u32::MAX itself.
        ops_seen.borrow_mut().clear();
        let mut last = [0u8; 512];
        read_blocks(&mut ctrl, disk, u64::from(u32::MAX), &mut last).unwrap();
        assert_eq!(*ops_seen.borrow(), vec![SCSI_OP_READ_10]);
        assert_eq!(last, [0xbb; 512]);

        // Reading 4 blocks starting at u32::MAX - 1 crosses 2 TiB (last block > u32::MAX) -> MUST use READ(16)!
        ops_seen.borrow_mut().clear();
        let mut buf = [0u8; 4 * 512];
        read_blocks(&mut ctrl, disk, u64::from(u32::MAX) - 1, &mut buf).unwrap();
        assert_eq!(*ops_seen.borrow(), vec![SCSI_OP_READ_16]);

        // Non-zero residual on READ must return DiskError::ShortTransfer.
        *inject_residual.borrow_mut() = true;
        assert_eq!(
            read_blocks(&mut ctrl, disk, u64::from(u32::MAX) - 1, &mut buf),
            Err(DiskError::ShortTransfer { residual: 512 })
        );
        // Non-zero residual on PHY_INFO must also return DiskError::ShortTransfer.
        assert_eq!(
            scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).err(),
            Some(DiskError::ShortTransfer { residual: 64 })
        );
    }

    fn build_target_list_buf(hdr: &TargetListHeader, entries: &[TargetEntry]) -> (Vec<u8>, u32) {
        let mut buf = Vec::with_capacity(TargetListHeader::SIZE + entries.len() * TargetEntry::SIZE);
        buf.extend_from_slice(&hdr.to_bytes());
        for e in entries {
            buf.extend_from_slice(&e.to_bytes());
        }
        let residual = (TARGET_LIST_BUF_SIZE - buf.len()) as u32;
        (buf, residual)
    }

    #[test]
    fn target_list_discovers_12_lff_expander_drives_handles_discovery_in_progress_and_fast_exits_empty() {
        use alloc::rc::Rc;

        let polls = RefCell::new(0u32);
        let id_sata = make_ata_identify("SATA-LFF-BAY", true, 2048, 512);
        let truncate = Rc::new(RefCell::new(false));
        let truncate_h = Rc::clone(&truncate);

        let caps = Capabilities::DMA_64BIT
            .union(Capabilities::SAS_STP)
            .union(Capabilities::SAS_SSP)
            .union(Capabilities::EXPANDER);

        let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let table = make_phy_table(&[(0, PhyProtocol::SasExpander, 8)]);
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                assert_eq!(sqe.target_id, 0);
                assert_eq!(sqe.data_len as usize, TARGET_LIST_BUF_SIZE);
                let mut n = polls.borrow_mut();
                let cur = *n;
                *n += 1;

                let mut entries = Vec::new();
                // Parent expander (must be skipped as a non-block device).
                entries.push(TargetEntry {
                    itct_handle: 8,
                    protocol: PhyProtocol::SasExpander as u8,
                    link_rate: LinkRate::Gen3 as u8,
                    port_id: 0,
                    parent_phy_mask: 0x0f,
                    expander_phy_id: 0,
                    flags: TargetEntry::DIRECT_ATTACH,
                    sas_addr: 0x5001_4380_0000_0001,
                    parent_sas_addr: 0,
                    parent_handle: NO_HANDLE,
                    reserved: [0; 6],
                });

                let (generation, flags) = if cur < 2 {
                    // Still running SMP discovery on expander.
                    (1, TargetListHeader::DISCOVERY_IN_PROGRESS)
                } else {
                    // 8 SAS drives (bays 0..7) arrive at poll 2; 4 SATA drives (bays 8..11) arrive staggered at poll 4.
                    for bay in 0..8u8 {
                        entries.push(TargetEntry {
                            itct_handle: 20 + u16::from(bay),
                            protocol: PhyProtocol::SasSsp as u8,
                            link_rate: LinkRate::Gen3 as u8,
                            port_id: 0,
                            parent_phy_mask: 0x0f,
                            expander_phy_id: bay,
                            flags: TargetEntry::BEHIND_EXPANDER,
                            sas_addr: 0x5000_c500_0000_0000 + u64::from(bay),
                            parent_sas_addr: 0x5001_4380_0000_0001,
                            parent_handle: 8,
                            reserved: [0; 6],
                        });
                    }
                    if cur >= 4 {
                        for bay in 8..12u8 {
                            entries.push(TargetEntry {
                                itct_handle: 20 + u16::from(bay),
                                protocol: PhyProtocol::Sata as u8,
                                link_rate: LinkRate::Gen3 as u8,
                                port_id: 0,
                                parent_phy_mask: 0x0f,
                                expander_phy_id: bay,
                                flags: TargetEntry::BEHIND_EXPANDER | TargetEntry::NCQ_CAPABLE,
                                sas_addr: 0x5001_4380_0000_0100 + u64::from(bay),
                                parent_sas_addr: 0x5001_4380_0000_0001,
                                parent_handle: 8,
                                reserved: [0; 6],
                            });
                        }
                        (3, 0)
                    } else {
                        (2, 0)
                    }
                };

                let hdr = TargetListHeader {
                    count: entries.len() as u16,
                    total_targets: entries.len() as u16,
                    generation,
                    flags,
                    reserved: 0,
                };
                let (data_in, mut residual) = build_target_list_buf(&hdr, &entries);
                if *truncate_h.borrow() {
                    residual += 16;
                }
                MockCommandResult { residual, data_in, ..MockCommandResult::ok() }
            }
            Some(Opcode::StpExec) => {
                let detail = StpDetail { status: 0x50, error: 0, fis_len: FIS_SIZE as u8 }.to_raw();
                MockCommandResult { detail, data_in: id_sata.to_vec(), aux_in: d2h_ok_fis(), ..MockCommandResult::ok() }
            }
            Some(Opcode::SspExec) => {
                let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                match cmd.cdb[0] {
                    SCSI_OP_TEST_UNIT_READY => MockCommandResult::ok(),
                    SCSI_OP_INQUIRY => {
                        let mut inq = vec![0u8; 36];
                        inq[0] = SCSI_PDT_DIRECT_ACCESS;
                        inq[8..16].copy_from_slice(b"SEAGATE ");
                        inq[16..32].copy_from_slice(b"ST4000NM0023    ");
                        MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                    }
                    SCSI_OP_READ_CAPACITY_10 => {
                        let mut cap = vec![0u8; 8];
                        cap[0..4].copy_from_slice(&4095u32.to_be_bytes());
                        cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                        MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected SCSI op {other:#04x}"),
                }
            }
            other => panic!("unexpected opcode {other:?}"),
        });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 20_000, 100, 300, 300).unwrap();
        assert_eq!(disks.len(), 12);
        for bay in 0..8usize {
            let d = disks.get(bay).unwrap();
            assert_eq!((d.phy_id, d.port_id, d.behind_expander, d.itct_handle), (bay as u8, 0, true, 20 + bay as u16));
            assert_eq!(d.transport, DiskTransport::Sas);
        }
        for bay in 8..12usize {
            let d = disks.get(bay).unwrap();
            assert_eq!((d.phy_id, d.port_id, d.behind_expander, d.itct_handle), (bay as u8, 0, true, 20 + bay as u16));
            assert_eq!(d.transport, DiskTransport::Sata { lba48: true, flush_ext: true });
        }

        // Truncated TARGET_LIST (residual too large for header + count * 32) must fail with ShortTransfer.
        *truncate.borrow_mut() = true;
        assert!(matches!(scan_disks_with_poll(&mut ctrl, 500, 100, 200, 200), Err(DiskError::ShortTransfer { .. })));

        // Empty HBA with EXPANDER capability and 0 expanders exits promptly at empty_wait_ms (300 ms).
        let bus_empty = MockBus::new_ready(caps).with_handler(|sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let table = make_phy_table(&[]);
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                let hdr = TargetListHeader::zeroed();
                let (data_in, residual) = build_target_list_buf(&hdr, &[]);
                MockCommandResult { residual, data_in, ..MockCommandResult::ok() }
            }
            other => panic!("unexpected opcode {other:?}"),
        });
        let mut ctrl_empty = Pm8011Controller::init(bus_empty).unwrap();
        let none = scan_disks_with_poll(&mut ctrl_empty, 20_000, 100, 3_000, 300).unwrap();
        assert!(none.is_empty());
        assert_eq!(ctrl_empty.bus().stalled_us, 300_000);
    }

    #[test]
    fn parallel_puis_spin_up_sends_immed_start_stop_to_all_sas_targets_before_second_tur_round() {
        use alloc::rc::Rc;

        let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP).union(Capabilities::EXPANDER);
        let tur_counts = Rc::new(RefCell::new([0u32; 4]));
        let ssu_before_second_tur = Rc::new(RefCell::new(0u32));
        let tur_counts_h = Rc::clone(&tur_counts);
        let ssu_before_second_tur_h = Rc::clone(&ssu_before_second_tur);

        let entries: Vec<TargetEntry> = (0..4u8)
            .map(|bay| TargetEntry {
                itct_handle: 20 + u16::from(bay),
                protocol: PhyProtocol::SasSsp as u8,
                link_rate: LinkRate::Gen3 as u8,
                port_id: 0,
                parent_phy_mask: 0x0f,
                expander_phy_id: bay,
                flags: TargetEntry::BEHIND_EXPANDER,
                sas_addr: 0x5000_c500_0000_0010 + u64::from(bay),
                parent_sas_addr: 0x5001_4380_0000_0001,
                parent_handle: 8,
                reserved: [0; 6],
            })
            .collect();
        let hdr = TargetListHeader { count: 4, total_targets: 4, generation: 1, flags: 0, reserved: 0 };
        let (tl_buf, tl_res) = build_target_list_buf(&hdr, &entries);

        let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let table = make_phy_table(&[(0, PhyProtocol::SasExpander, 8)]);
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                MockCommandResult { residual: tl_res, data_in: tl_buf.clone(), ..MockCommandResult::ok() }
            }
            Some(Opcode::SspExec) => {
                let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                let idx = usize::from(sqe.target_id - 20);
                match cmd.cdb[0] {
                    SCSI_OP_TEST_UNIT_READY => {
                        let mut counts = tur_counts_h.borrow_mut();
                        let step = counts[idx];
                        counts[idx] += 1;
                        match step {
                            0 => {
                                // Pass 1: all 4 SAS drives report 02/04/02 PUIS.
                                let mut sense = vec![0u8; 18];
                                sense[0] = 0x70;
                                sense[2] = 0x02;
                                sense[12] = 0x04;
                                sense[13] = 0x02;
                                MockCommandResult {
                                    status: StatusCode::DeviceError,
                                    residual: 0,
                                    detail: SspDetail {
                                        status: SCSI_STATUS_CHECK_CONDITION,
                                        sense_len: 18,
                                        data_present: DataPresent::Sense as u8,
                                    }
                                    .to_raw(),
                                    data_in: Vec::new(),
                                    aux_in: sense,
                                }
                            }
                            1 => {
                                // Pass 2 round 1: all 4 still spinning up (02/04/01 Becoming Ready).
                                let sense = vec![0x72, 0x02, 0x04, 0x01, 0, 0, 0, 0];
                                MockCommandResult {
                                    status: StatusCode::DeviceError,
                                    residual: 0,
                                    detail: SspDetail {
                                        status: SCSI_STATUS_CHECK_CONDITION,
                                        sense_len: 8,
                                        data_present: DataPresent::Sense as u8,
                                    }
                                    .to_raw(),
                                    data_in: Vec::new(),
                                    aux_in: sense,
                                }
                            }
                            _ => MockCommandResult::ok(),
                        }
                    }
                    SCSI_OP_START_STOP_UNIT => {
                        assert_eq!(&cmd.cdb[..6], &[0x1b, 0x01, 0x00, 0x00, 0x01, 0x00]);
                        // Must happen in Pass 1 before ANY drive receives a 2nd TUR.
                        if tur_counts_h.borrow().iter().all(|&c| c <= 1) {
                            *ssu_before_second_tur_h.borrow_mut() += 1;
                        }
                        MockCommandResult::ok()
                    }
                    SCSI_OP_INQUIRY => {
                        let mut inq = vec![0u8; 36];
                        inq[0] = SCSI_PDT_DIRECT_ACCESS;
                        inq[8..16].copy_from_slice(b"HGST    ");
                        inq[16..32].copy_from_slice(b"HUC101860CSS200 ");
                        MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                    }
                    SCSI_OP_READ_CAPACITY_10 => {
                        let mut cap = vec![0u8; 8];
                        cap[0..4].copy_from_slice(&2047u32.to_be_bytes());
                        cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                        MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected SCSI op {other:#04x}"),
                }
            }
            other => panic!("unexpected opcode {other:?}"),
        });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 0, 50).unwrap();
        assert_eq!(disks.len(), 4);
        // All 4 drives issued IMMED=1 START STOP UNIT during Pass 1 before any 2nd TUR.
        assert_eq!(*ssu_before_second_tur.borrow(), 4);
        // Shared parallel poll budget: 2 rounds * 500 ms = 1,000 ms total (NOT 4 * 1,000 ms = 4,000 ms!).
        assert_eq!(ctrl.bus().stalled_us, 1_000_000);
    }

    fn sense_not_ready_result(ascq: u8) -> MockCommandResult {
        let mut sense = vec![0u8; 18];
        sense[0] = 0x70;
        sense[2] = SCSI_SENSE_NOT_READY;
        sense[12] = SCSI_ASC_LUN_NOT_READY;
        sense[13] = ascq;
        MockCommandResult {
            status: StatusCode::DeviceError,
            residual: 0,
            detail: SspDetail {
                status: SCSI_STATUS_CHECK_CONDITION,
                sense_len: 18,
                data_present: DataPresent::Sense as u8,
            }
            .to_raw(),
            data_in: Vec::new(),
            aux_in: sense,
        }
    }

    #[test]
    fn a_sas_disk_gets_45_seconds_to_become_ready() {
        // The first TUR comes at 0 s, then one every 500 ms, the last one at 45 s.
        let cases = [
            ("ready at 25 s", 50, 1, 25_000_000),
            ("ready at 45 s", 90, 1, 45_000_000),
            ("not ready at 45 s", 91, 0, 45_000_000),
        ];
        for (case, not_ready_turs, found, stalled_us) in cases {
            let entry = TargetEntry { itct_handle: 20, protocol: PhyProtocol::SasSsp as u8, ..TargetEntry::zeroed() };
            let hdr = TargetListHeader { count: 1, total_targets: 1, generation: 1, flags: 0, reserved: 0 };
            let (tl_buf, tl_res) = build_target_list_buf(&hdr, &[entry]);
            let turs_left = RefCell::new(not_ready_turs);

            let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP).union(Capabilities::EXPANDER);
            let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    let table = make_phy_table(&[]);
                    MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                }
                Some(Opcode::TargetList) => {
                    MockCommandResult { residual: tl_res, data_in: tl_buf.clone(), ..MockCommandResult::ok() }
                }
                Some(Opcode::SspExec) => match SspExecCmd::from_bytes(&sqe.cmd).cdb[0] {
                    SCSI_OP_TEST_UNIT_READY => {
                        let mut left = turs_left.borrow_mut();
                        if *left == 0 {
                            return MockCommandResult::ok();
                        }
                        *left -= 1;
                        sense_not_ready_result(SCSI_ASCQ_BECOMING_READY)
                    }
                    SCSI_OP_INQUIRY => MockCommandResult { data_in: vec![0u8; 36], ..MockCommandResult::ok() },
                    SCSI_OP_READ_CAPACITY_10 => {
                        MockCommandResult { data_in: vec![0, 0, 0x07, 0xff, 0, 0, 0x02, 0], ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected SCSI op {other:#04x}"),
                },
                other => panic!("unexpected opcode {other:?}"),
            });

            let mut ctrl = Pm8011Controller::init(bus).unwrap();
            let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 0, 50).unwrap();
            assert_eq!((disks.len(), ctrl.bus().stalled_us), (found, stalled_us), "{case}");
        }
    }

    #[test]
    fn enclosures_in_a_full_target_list_get_no_tur_and_take_no_disk_slots() {
        const FIRST_HANDLE: u16 = 8;
        const TARGETS: u16 = pm8011_proto::sas::MAX_TARGETS as u16;
        // The last MAX_DISKS targets are disks. The first of them answers INQUIRY only after a TUR, the second one
        // returns 4 bytes of INQUIRY data.
        const SLOW_DISK: u16 = FIRST_HANDLE + TARGETS - MAX_DISKS as u16;
        const SHORT_INQUIRY_DISK: u16 = SLOW_DISK + 1;

        let entries: Vec<TargetEntry> = (0..TARGETS)
            .map(|i| TargetEntry {
                itct_handle: FIRST_HANDLE + i,
                protocol: PhyProtocol::SasSsp as u8,
                flags: TargetEntry::BEHIND_EXPANDER,
                ..TargetEntry::zeroed()
            })
            .collect();
        let hdr = TargetListHeader { count: TARGETS, total_targets: TARGETS, generation: 1, flags: 0, reserved: 0 };
        let (tl_buf, tl_res) = build_target_list_buf(&hdr, &entries);
        let slow_disk_ready = RefCell::new(false);

        let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP).union(Capabilities::EXPANDER);
        let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let table = make_phy_table(&[]);
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                MockCommandResult { residual: tl_res, data_in: tl_buf.clone(), ..MockCommandResult::ok() }
            }
            Some(Opcode::SspExec) => {
                let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                match cmd.cdb[0] {
                    SCSI_OP_TEST_UNIT_READY => {
                        assert!(sqe.target_id >= SLOW_DISK, "TUR to enclosure {}", sqe.target_id);
                        if sqe.target_id == SLOW_DISK {
                            *slow_disk_ready.borrow_mut() = true;
                        }
                        MockCommandResult::ok()
                    }
                    SCSI_OP_INQUIRY => {
                        if sqe.target_id == SLOW_DISK && !*slow_disk_ready.borrow() {
                            return sense_not_ready_result(SCSI_ASCQ_BECOMING_READY);
                        }
                        let mut inq = vec![0u8; 36];
                        inq[0] = if sqe.target_id >= SLOW_DISK {
                            SCSI_PDT_DIRECT_ACCESS
                        } else if sqe.target_id.is_multiple_of(2) {
                            0x0d // Enclosure services
                        } else {
                            0x20 // Direct access, but qualifier 1: no device at this LUN
                        };
                        let residual = if sqe.target_id == SHORT_INQUIRY_DISK { 32 } else { 0 };
                        MockCommandResult { residual, data_in: inq, ..MockCommandResult::ok() }
                    }
                    SCSI_OP_READ_CAPACITY_10 => {
                        let mut cap = vec![0u8; 8];
                        cap[0..4].copy_from_slice(&2047u32.to_be_bytes());
                        cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                        MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected SCSI op {other:#04x}"),
                }
            }
            other => panic!("unexpected opcode {other:?}"),
        });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 0, 50).unwrap();
        let handles: Vec<u16> = disks.iter().map(|disk| disk.itct_handle).collect();
        let expected: Vec<u16> =
            (SLOW_DISK..FIRST_HANDLE + TARGETS).filter(|&handle| handle != SHORT_INQUIRY_DISK).collect();
        assert_eq!(handles, expected);
    }

    #[test]
    fn target_list_request_respects_the_firmware_transfer_limit() {
        const LIMIT: u32 = 4096;
        let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP).union(Capabilities::EXPANDER);
        let mut bus = MockBus::new_ready(caps).with_handler(|sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let table = make_phy_table(&[]);
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                assert_eq!(sqe.data_len, LIMIT);
                MockCommandResult {
                    residual: LIMIT - TargetListHeader::SIZE as u32,
                    data_in: TargetListHeader::zeroed().to_bytes().to_vec(),
                    ..MockCommandResult::ok()
                }
            }
            other => panic!("unexpected opcode {other:?}"),
        });
        bus.cfg_mem[0x28..0x2c].copy_from_slice(&LIMIT.to_le_bytes());

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        assert!(scan_disks_with_poll(&mut ctrl, 100, 10, 20, 50).unwrap().is_empty());
    }

    #[test]
    fn sas_enterprise_spinup_handles_not_ready_ascq_variants_and_task_set_full() {
        use alloc::rc::Rc;

        // Three SAS targets exercise every enterprise NOT_READY ASCQ (00/09/0b/0f/11) and TASK_SET_FULL (0x28).
        let table =
            make_phy_table(&[(0, PhyProtocol::SasSsp, 20), (1, PhyProtocol::SasSsp, 21), (2, PhyProtocol::SasSsp, 22)]);
        let steps = RefCell::new([0u32; 3]);
        let ssu_counts = Rc::new(RefCell::new([0u32; 3]));
        let ssu_counts_h = Rc::clone(&ssu_counts);
        let read_tsf_left = RefCell::new(1u32);

        let bus =
            MockBus::new_ready(Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP)).with_handler(move |sqe, _| {
                match Opcode::from_raw(sqe.opcode) {
                    Some(Opcode::PhyInfo) => {
                        MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                    }
                    Some(Opcode::SspExec) => {
                        let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                        let idx = usize::from(sqe.target_id - 20);
                        match cmd.cdb[0] {
                            SCSI_OP_TEST_UNIT_READY => {
                                let mut s = steps.borrow_mut();
                                let cur = s[idx];
                                s[idx] += 1;
                                match (idx, cur) {
                                    // Target 0: 02/04/00 -> 02/04/09 -> 02/04/11 (triggers SSU once) -> 02/04/0f ->
                                    // TASK_SET_FULL (0x28) -> BUSY -> UA -> StatusCode::Busy -> OK.
                                    (0, 0) => sense_not_ready_result(SCSI_ASCQ_CAUSE_NOT_REPORTABLE),
                                    (0, 1) => sense_not_ready_result(SCSI_ASCQ_SELF_TEST_IN_PROGRESS),
                                    (0, 2) => sense_not_ready_result(SCSI_ASCQ_ENABLE_SPINUP_REQUIRED),
                                    (0, 3) => sense_not_ready_result(SCSI_ASCQ_NOTIFY_REQUIRED),
                                    (0, 4) => MockCommandResult {
                                        status: StatusCode::DeviceError,
                                        residual: 0,
                                        detail: SspDetail {
                                            status: SCSI_STATUS_TASK_SET_FULL,
                                            sense_len: 0,
                                            data_present: DataPresent::None as u8,
                                        }
                                        .to_raw(),
                                        data_in: Vec::new(),
                                        aux_in: Vec::new(),
                                    },
                                    (0, 5) => MockCommandResult {
                                        status: StatusCode::DeviceError,
                                        residual: 0,
                                        detail: SspDetail {
                                            status: SCSI_STATUS_BUSY,
                                            sense_len: 0,
                                            data_present: DataPresent::None as u8,
                                        }
                                        .to_raw(),
                                        data_in: Vec::new(),
                                        aux_in: Vec::new(),
                                    },
                                    (0, 6) => {
                                        let mut sense = vec![0u8; 18];
                                        sense[0] = 0x70;
                                        sense[2] = SCSI_SENSE_UNIT_ATTENTION;
                                        MockCommandResult {
                                            status: StatusCode::DeviceError,
                                            residual: 0,
                                            detail: SspDetail {
                                                status: SCSI_STATUS_CHECK_CONDITION,
                                                sense_len: 18,
                                                data_present: DataPresent::Sense as u8,
                                            }
                                            .to_raw(),
                                            data_in: Vec::new(),
                                            aux_in: sense,
                                        }
                                    }
                                    (0, 7) => MockCommandResult { status: StatusCode::Busy, ..MockCommandResult::ok() },
                                    // Target 1: 02/04/0f triggers SSU once, then Ready.
                                    (1, 0) => sense_not_ready_result(SCSI_ASCQ_NOTIFY_REQUIRED),
                                    // Target 2: 02/04/0b (standby) triggers SSU once, then Ready.
                                    (2, 0) => sense_not_ready_result(SCSI_ASCQ_STANDBY),
                                    _ => MockCommandResult::ok(),
                                }
                            }
                            SCSI_OP_START_STOP_UNIT => {
                                assert_eq!(&cmd.cdb[..6], &[0x1b, 0x01, 0x00, 0x00, 0x01, 0x00]);
                                ssu_counts_h.borrow_mut()[idx] += 1;
                                MockCommandResult::ok()
                            }
                            SCSI_OP_INQUIRY => {
                                let mut inq = vec![0u8; 36];
                                inq[0] = SCSI_PDT_DIRECT_ACCESS;
                                inq[8..16].copy_from_slice(b"SEAGATE ");
                                inq[16..32].copy_from_slice(b"ST6000NM0034    ");
                                MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_CAPACITY_10 => {
                                let mut cap = vec![0u8; 8];
                                cap[0..4].copy_from_slice(&2047u32.to_be_bytes());
                                cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                                MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                            }
                            SCSI_OP_READ_10 => {
                                let mut left = read_tsf_left.borrow_mut();
                                if *left > 0 {
                                    *left -= 1;
                                    return MockCommandResult {
                                        status: StatusCode::DeviceError,
                                        residual: 0,
                                        detail: SspDetail {
                                            status: SCSI_STATUS_TASK_SET_FULL,
                                            sense_len: 0,
                                            data_present: DataPresent::None as u8,
                                        }
                                        .to_raw(),
                                        data_in: Vec::new(),
                                        aux_in: Vec::new(),
                                    };
                                }
                                MockCommandResult { data_in: vec![0x42; 512], ..MockCommandResult::ok() }
                            }
                            other => panic!("unexpected SCSI op {other:#04x}"),
                        }
                    }
                    other => panic!("unexpected opcode {other:?}"),
                }
            });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 20, 50).unwrap();
        assert_eq!(disks.len(), 3);
        // Each target must receive START STOP UNIT IMMED=1 exactly once (target 0 only on 02/04/11, not on 00/09/0f).
        assert_eq!(*ssu_counts.borrow(), [1, 1, 1]);

        // Block I/O also retries SCSI TASK_SET_FULL (0x28).
        let mut buf = [0u8; 512];
        read_blocks(&mut ctrl, disks.get(0).unwrap(), 0, &mut buf).unwrap();
        assert_eq!(buf, [0x42; 512]);
    }

    #[test]
    fn poll_target_list_waits_for_transitional_phys_before_empty_exit() {
        assert_eq!(EXP_SCAN_EMPTY_WAIT_MS, 8_000);

        let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_SSP).union(Capabilities::EXPANDER);
        let polls = RefCell::new(0u32);

        let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::PhyInfo) => {
                let cur = *polls.borrow();
                let mut table = make_phy_table(&[]);
                if cur < 5 {
                    // PHY 0 is Up with NO_HANDLE (transitional uplink awaiting IDENTIFY) past empty_wait_ms (300 ms).
                    table.entries[0].link_state = LinkState::Up as u8;
                    table.entries[0].protocol = PhyProtocol::SasExpander as u8;
                    table.entries[0].itct_handle = NO_HANDLE;
                } else {
                    table.entries[0].link_state = LinkState::Up as u8;
                    table.entries[0].protocol = PhyProtocol::SasExpander as u8;
                    table.entries[0].itct_handle = 8;
                }
                MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
            }
            Some(Opcode::TargetList) => {
                let mut p = polls.borrow_mut();
                let cur = *p;
                *p += 1;
                if cur < 5 {
                    // Still empty and discovery_in_progress == 0: only transitional PHY keeps scan alive!
                    let hdr = TargetListHeader::zeroed();
                    let (data_in, residual) = build_target_list_buf(&hdr, &[]);
                    MockCommandResult { residual, data_in, ..MockCommandResult::ok() }
                } else {
                    let entries = [
                        TargetEntry {
                            itct_handle: 8,
                            protocol: PhyProtocol::SasExpander as u8,
                            link_rate: LinkRate::Gen3 as u8,
                            port_id: 0,
                            parent_phy_mask: 0x0f,
                            expander_phy_id: 0,
                            flags: TargetEntry::DIRECT_ATTACH,
                            sas_addr: 0x5001_4380_0000_0001,
                            parent_sas_addr: 0,
                            parent_handle: NO_HANDLE,
                            reserved: [0; 6],
                        },
                        TargetEntry {
                            itct_handle: 20,
                            protocol: PhyProtocol::SasSsp as u8,
                            link_rate: LinkRate::Gen3 as u8,
                            port_id: 0,
                            parent_phy_mask: 0x0f,
                            expander_phy_id: 0,
                            flags: TargetEntry::BEHIND_EXPANDER,
                            sas_addr: 0x5000_c500_0000_0001,
                            parent_sas_addr: 0x5001_4380_0000_0001,
                            parent_handle: 8,
                            reserved: [0; 6],
                        },
                    ];
                    let hdr = TargetListHeader { count: 2, total_targets: 2, generation: 2, flags: 0, reserved: 0 };
                    let (data_in, residual) = build_target_list_buf(&hdr, &entries);
                    MockCommandResult { residual, data_in, ..MockCommandResult::ok() }
                }
            }
            Some(Opcode::SspExec) => {
                let cmd = SspExecCmd::from_bytes(&sqe.cmd);
                match cmd.cdb[0] {
                    SCSI_OP_TEST_UNIT_READY => MockCommandResult::ok(),
                    SCSI_OP_INQUIRY => {
                        let mut inq = vec![0u8; 36];
                        inq[0] = SCSI_PDT_DIRECT_ACCESS;
                        inq[8..16].copy_from_slice(b"HGST    ");
                        inq[16..32].copy_from_slice(b"HUS726040AL5210 ");
                        MockCommandResult { data_in: inq, ..MockCommandResult::ok() }
                    }
                    SCSI_OP_READ_CAPACITY_10 => {
                        let mut cap = vec![0u8; 8];
                        cap[0..4].copy_from_slice(&4095u32.to_be_bytes());
                        cap[4..8].copy_from_slice(&512u32.to_be_bytes());
                        MockCommandResult { data_in: cap, ..MockCommandResult::ok() }
                    }
                    other => panic!("unexpected SCSI op {other:#04x}"),
                }
            }
            other => panic!("unexpected opcode {other:?}"),
        });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 5_000, 100, 200, 300).unwrap();
        assert_eq!(disks.len(), 1);
        assert_eq!(disks.get(0).unwrap().model_str(), "HGST HUS726040AL5210");
        assert!(ctrl.bus().stalled_us >= 500_000);
    }

    #[test]
    fn scan_waits_for_a_phy_whose_receiver_is_being_adapted_before_its_link_is_up() {
        use alloc::rc::Rc;

        const DFE_POLLS: u32 = 5;

        let direct = Capabilities::DMA_64BIT.union(Capabilities::SAS_STP);
        for caps in [direct, direct.union(Capabilities::EXPANDER)] {
            let polls = Rc::new(RefCell::new(0u32));
            let polls_h = Rc::clone(&polls);
            let identify = make_ata_identify("LATE", true, 128, 512);
            let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    *polls_h.borrow_mut() += 1;
                    let table = if *polls_h.borrow() > DFE_POLLS {
                        make_phy_table(&[(3, PhyProtocol::Sata, 10)])
                    } else {
                        let mut table = make_phy_table(&[]);
                        table.entries[3].flags |= PhyInfoEntry::DFE_ACTIVE;
                        table
                    };
                    MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() }
                }
                Some(Opcode::TargetList) => {
                    let entry =
                        TargetEntry { itct_handle: 10, protocol: PhyProtocol::Sata as u8, ..TargetEntry::zeroed() };
                    let entries = if *polls_h.borrow() > DFE_POLLS { vec![entry] } else { Vec::new() };
                    let count = entries.len() as u16;
                    let hdr = TargetListHeader { count, total_targets: count, generation: 1, flags: 0, reserved: 0 };
                    let (data_in, residual) = build_target_list_buf(&hdr, &entries);
                    MockCommandResult { residual, data_in, ..MockCommandResult::ok() }
                }
                Some(Opcode::StpExec) => MockCommandResult { data_in: identify.to_vec(), ..MockCommandResult::ok() },
                other => panic!("unexpected opcode {other:?}"),
            });

            let mut ctrl = Pm8011Controller::init(bus).unwrap();
            // An empty HBA would end the scan after 300 ms, at the fourth poll.
            let disks = scan_disks_with_poll(&mut ctrl, 15_000, 100, 200, 300).unwrap();
            assert_eq!(disks.len(), 1, "{caps:?}");
            assert!(*polls.borrow() > DFE_POLLS, "{caps:?}");
        }
    }

    fn known_disk(transport: DiskTransport, sas_addr: u64, serial: &[u8; 20]) -> DiskInfo {
        DiskInfo {
            phy_id: 3,
            port_id: 0,
            behind_expander: true,
            itct_handle: 20,
            transport,
            block_size: 512,
            block_count: 1024,
            model: [b'M'; 40],
            model_len: 40,
            sas_addr,
            serial: *serial,
        }
    }

    #[test]
    fn transient_errors_are_retried_three_times_and_link_down_is_not() {
        use alloc::rc::Rc;

        type Answer = fn() -> MockCommandResult;
        const BUSY: Answer = || MockCommandResult { status: StatusCode::Busy, ..MockCommandResult::ok() };
        const ABORTED: Answer = || MockCommandResult { status: StatusCode::Aborted, ..MockCommandResult::ok() };
        const LINK_DOWN: Answer = || MockCommandResult { status: StatusCode::LinkDown, ..MockCommandResult::ok() };
        const BECOMING_READY: Answer = || sense_not_ready_result(SCSI_ASCQ_BECOMING_READY);
        const NEEDS_START: Answer = || sense_not_ready_result(SCSI_ASCQ_INIT_CMD_REQUIRED);
        const SATA: DiskTransport = DiskTransport::Sata { lba48: true, flush_ext: true };
        const SAS: DiskTransport = DiskTransport::Sas;

        // (transport, answer, how many times it comes, expected commands, expected success)
        let cases = [
            (SATA, BUSY, 3, 4, true),
            (SATA, BUSY, 9, 4, false),
            (SATA, ABORTED, 3, 4, true),
            (SATA, ABORTED, 9, 4, false),
            (SATA, LINK_DOWN, 1, 1, false),
            (SAS, BUSY, 3, 4, true),
            (SAS, ABORTED, 3, 4, true),
            (SAS, ABORTED, 9, 4, false),
            (SAS, BECOMING_READY, 3, 4, true),
            (SAS, BECOMING_READY, 9, 4, false),
            // The disk waits for a START STOP UNIT, which a repeated read does not replace.
            (SAS, NEEDS_START, 1, 1, false),
            (SAS, LINK_DOWN, 1, 1, false),
        ];
        for (idx, (transport, answer, failures, expected_commands, succeeds)) in cases.into_iter().enumerate() {
            let commands = Rc::new(RefCell::new(0u64));
            let commands_h = Rc::clone(&commands);
            let caps = Capabilities::DMA_64BIT.union(Capabilities::SAS_STP).union(Capabilities::SAS_SSP);
            let bus = MockBus::new_ready(caps).with_handler(move |_sqe, _| {
                *commands_h.borrow_mut() += 1;
                if *commands_h.borrow() <= failures {
                    answer()
                } else {
                    MockCommandResult { data_in: vec![0x5a; 512], ..MockCommandResult::ok() }
                }
            });
            let mut ctrl = Pm8011Controller::init(bus).unwrap();
            let mut buf = [0u8; 512];

            let res = read_blocks(&mut ctrl, &known_disk(transport, 1, &[b'S'; 20]), 0, &mut buf);
            assert_eq!(res.is_ok(), succeeds, "case {idx}: {res:?}");
            assert_eq!(buf == [0x5a; 512], succeeds, "case {idx}");
            assert_eq!(*commands.borrow(), expected_commands, "case {idx}");
            assert_eq!(ctrl.bus().stalled_us, (expected_commands - 1) * IO_RETRY_BUSY_US, "case {idx}");
        }
    }

    #[test]
    fn ata_identify_serial_number_is_unswapped() {
        let mut raw = make_ata_identify("SERIAL", true, 1024, 512);
        assert_eq!(parse_ata_identify(&raw).unwrap().serial, [b' '; 20]);
        raw[20..40].copy_from_slice(b"2143658709      BADC");
        assert_eq!(&parse_ata_identify(&raw).unwrap().serial, b"1234567890      ABCD");
    }

    #[test]
    fn same_disk_needs_a_known_identity_and_ignores_only_the_handle() {
        const SATA: DiskTransport = DiskTransport::Sata { lba48: true, flush_ext: true };
        let sas = known_disk(DiskTransport::Sas, 0x5000_c500_0000_0001, &[b' '; 20]);
        let sata = known_disk(SATA, 0x5001_4380_0000_0003, b"SERIAL-1            ");

        for disk in [&sas, &sata] {
            assert!(disk.is_same_disk(&DiskInfo { itct_handle: 99, ..disk.clone() }));
            for other in [
                DiskInfo { sas_addr: disk.sas_addr + 1, ..disk.clone() },
                DiskInfo { block_count: 2048, ..disk.clone() },
                DiskInfo { block_size: 4096, ..disk.clone() },
                DiskInfo { model: [b'N'; 40], ..disk.clone() },
            ] {
                assert!(!disk.is_same_disk(&other), "{other:?}");
            }
        }

        // The SAS address follows the disk to another slot. For a SATA disk it names the slot.
        assert!(sas.is_same_disk(&DiskInfo { phy_id: 4, ..sas.clone() }));
        assert!(!sata.is_same_disk(&DiskInfo { phy_id: 4, ..sata.clone() }));
        assert!(!sata.is_same_disk(&DiskInfo { serial: *b"SERIAL-2            ", ..sata.clone() }));

        let nameless_sas = DiskInfo { sas_addr: 0, ..sas };
        assert!(!nameless_sas.is_same_disk(&nameless_sas));
        let nameless_sata = DiskInfo { serial: [b' '; 20], ..sata };
        assert!(!nameless_sata.is_same_disk(&nameless_sata));
    }

    /// Scans one target per character of `script` and returns the positions of the disks found, the number of commands
    /// that timed out, and the positions of the targets that got a command.
    ///
    /// Upper case is SAS, lower case is SATA: `H` healthy, `D` times out on every command, `E` answers with an error,
    /// `a` ATAPI. `T`, `U` and `C` time out only on `TEST UNIT READY`, `START STOP UNIT` and `READ CAPACITY(10)`.
    fn scan_script(script: &'static str) -> (Vec<usize>, usize, Vec<usize>) {
        use alloc::collections::BTreeSet;
        use alloc::rc::Rc;

        const FIRST_HANDLE: u16 = 20;

        let entries: Vec<TargetEntry> = (FIRST_HANDLE..)
            .zip(script.bytes())
            .map(|(itct_handle, kind)| {
                let protocol = if kind.is_ascii_uppercase() { PhyProtocol::SasSsp } else { PhyProtocol::Sata };
                TargetEntry { itct_handle, protocol: protocol as u8, ..TargetEntry::zeroed() }
            })
            .collect();
        let count = entries.len() as u16;
        let hdr = TargetListHeader { count, total_targets: count, generation: 1, flags: 0, reserved: 0 };
        let (tl_buf, tl_res) = build_target_list_buf(&hdr, &entries);

        let timeouts = Rc::new(RefCell::new(0usize));
        let probed = Rc::new(RefCell::new(BTreeSet::new()));
        let timeouts_h = Rc::clone(&timeouts);
        let probed_h = Rc::clone(&probed);

        let caps = Capabilities::DMA_64BIT
            .union(Capabilities::SAS_STP)
            .union(Capabilities::SAS_SSP)
            .union(Capabilities::EXPANDER);
        let bus = MockBus::new_ready(caps).with_handler(move |sqe, _| {
            let op = match Opcode::from_raw(sqe.opcode) {
                Some(Opcode::PhyInfo) => {
                    let table = make_phy_table(&[]);
                    return MockCommandResult { data_in: table.to_bytes().to_vec(), ..MockCommandResult::ok() };
                }
                Some(Opcode::TargetList) => {
                    return MockCommandResult { residual: tl_res, data_in: tl_buf.clone(), ..MockCommandResult::ok() };
                }
                Some(Opcode::SspExec) => SspExecCmd::from_bytes(&sqe.cmd).cdb[0],
                Some(Opcode::StpExec) => StpExecCmd::from_bytes(&sqe.cmd).fis[2],
                other => panic!("unexpected opcode {other:?}"),
            };
            let idx = usize::from(sqe.target_id - FIRST_HANDLE);
            probed_h.borrow_mut().insert(idx);
            match (script.as_bytes()[idx], op) {
                (b'D' | b'd', _)
                | (b'T', SCSI_OP_TEST_UNIT_READY)
                | (b'U', SCSI_OP_START_STOP_UNIT)
                | (b'C', SCSI_OP_READ_CAPACITY_10) => {
                    *timeouts_h.borrow_mut() += 1;
                    MockCommandResult { status: StatusCode::Timeout, ..MockCommandResult::ok() }
                }
                (b'E' | b'e', _) => MockCommandResult { status: StatusCode::DeviceError, ..MockCommandResult::ok() },
                (b'U', SCSI_OP_TEST_UNIT_READY) => sense_not_ready_result(SCSI_ASCQ_INIT_CMD_REQUIRED),
                (_, SCSI_OP_TEST_UNIT_READY) => MockCommandResult::ok(),
                (_, SCSI_OP_INQUIRY) => MockCommandResult { data_in: vec![0u8; 36], ..MockCommandResult::ok() },
                (_, SCSI_OP_READ_CAPACITY_10) => {
                    MockCommandResult { data_in: vec![0, 0, 0x07, 0xff, 0, 0, 0x02, 0], ..MockCommandResult::ok() }
                }
                (kind, ATA_CMD_IDENTIFY_DEVICE) => {
                    let mut identify = make_ata_identify("SCRIPTED", true, 4096, 512);
                    if kind == b'a' {
                        identify[1] = 0x80;
                    }
                    MockCommandResult { data_in: identify.to_vec(), ..MockCommandResult::ok() }
                }
                (kind, op) => panic!("unexpected command {op:#04x} for target kind {kind:#04x}"),
            }
        });

        let mut ctrl = Pm8011Controller::init(bus).unwrap();
        let disks = scan_disks_with_poll(&mut ctrl, 500, 10, 0, 50).unwrap();
        let found = disks.iter().map(|disk| usize::from(disk.itct_handle - FIRST_HANDLE)).collect();
        let timeouts = *timeouts.borrow();
        let probed = probed.borrow().iter().copied().collect();
        (found, timeouts, probed)
    }

    #[test]
    fn three_timeouts_in_a_row_stop_probing_within_and_across_phases() {
        // INQUIRY; IDENTIFY; INQUIRY then IDENTIFY; READ CAPACITY after a good INQUIRY.
        for script in ["DDDDdd", "dddd", "DDdd", "CCCh"] {
            assert_eq!(scan_script(script), (vec![], 3, vec![0, 1, 2]), "{script}");
        }
    }

    #[test]
    fn any_answer_but_a_timeout_restarts_the_timeout_count() {
        let cases: [(&str, &[usize]); 5] =
            [("DDHDDH", &[2, 5]), ("ddhddh", &[2, 5]), ("DDEDDH", &[5]), ("ddeddh", &[5]), ("ddaddh", &[5])];
        for (script, found) in cases {
            assert_eq!(scan_script(script), (found.to_vec(), 4, vec![0, 1, 2, 3, 4, 5]), "{script}");
        }
    }

    #[test]
    fn disks_accepted_before_the_stop_are_kept() {
        let cases: [(&str, &[usize], usize, &[usize]); 6] = [
            ("Hdddd", &[0], 3, &[0, 1, 2, 3]),
            ("HDDDH", &[0], 3, &[0, 1, 2, 3]),
            // A SATA target gets no command during INQUIRY, so it does not restart the count there.
            ("DDhDH", &[2], 3, &[0, 1, 2, 3]),
            ("HTTTH", &[0], 3, &[0, 1, 2, 3, 4]),
            ("HUUUH", &[0], 3, &[0, 1, 2, 3, 4]),
            // The SATA targets accepted before the stop get one more timeout, not three.
            ("ddDDD", &[], 4, &[0, 2, 3, 4]),
        ];
        for (script, found, timeouts, probed) in cases {
            assert_eq!(scan_script(script), (found.to_vec(), timeouts, probed.to_vec()), "{script}");
        }
    }
}
