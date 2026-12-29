//! SATA (STP) and SAS (SSP) disk discovery and synchronous block I/O over [`Pm8011Controller`].
//!
//! All device commands address targets by `PhyInfoEntry::itct_handle` (never bare PHY numbers), matching both the
//! PM8011 firmware and the Linux `pm8011_hba` driver so stale handles after a drive swap are rejected cleanly.

use core::fmt;

use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Direction, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::{
    DataPresent, FIS_REG_H2D, FIS_SIZE, LinkState, MAX_PHYS, MAX_SENSE_SIZE, NO_HANDLE, PhyInfoEntry, PhyInfoTable,
    PhyProtocol, SspDetail, SspExecCmd, StpDetail, StpExecCmd, StpProtocol, TaskAttribute,
};

use crate::controller::{BOUNCE_SIZE, ControllerBus, ControllerError, DEFAULT_CMD_TIMEOUT_MS, Pm8011Controller};

/// Maximum number of direct-attached disks supported (one per PHY).
pub const MAX_DISKS: usize = MAX_PHYS;

const CMD_TIMEOUT_MS: u32 = 15_000;
const _: () = assert!(DEFAULT_CMD_TIMEOUT_MS < CMD_TIMEOUT_MS);

const PHY_SCAN_MAX_WAIT_MS: u32 = 15_000;
const PHY_SCAN_POLL_MS: u32 = 100;
const PHY_SCAN_SETTLE_MS: u32 = 2_000;
const PHY_SCAN_EMPTY_WAIT_MS: u32 = 3_000;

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
const SCSI_SENSE_NOT_READY: u8 = 0x02;
/// SCSI Sense Key `ILLEGAL REQUEST` (`0x05`).
pub const SCSI_SENSE_ILLEGAL_REQUEST: u8 = 0x05;
const SCSI_SENSE_UNIT_ATTENTION: u8 = 0x06;
const SCSI_ASC_LUN_NOT_READY: u8 = 0x04;
const SCSI_ASCQ_BECOMING_READY: u8 = 0x01;
const SCSI_ASCQ_INIT_CMD_REQUIRED: u8 = 0x02;

const SCSI_PDT_DIRECT_ACCESS: u8 = 0x00;
const SCSI_PDT_RBC: u8 = 0x0e;

const TUR_MAX_WAIT_MS: u32 = 20_000;
const TUR_POLL_INTERVAL_MS: u32 = 500;
const TUR_UA_BUSY_MAX_RETRIES: usize = 5;
const UA_IO_RETRIES: usize = 3;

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
    },
    /// SAS disk addressed over SSP (`SSP_EXEC`).
    Sas,
}

/// Geometry and identification metadata of a discovered SATA or SAS disk.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DiskInfo {
    /// Controller PHY index (`0..8`).
    pub phy_id: u8,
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
}

impl DiskInfo {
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
#[derive(Debug, Clone, Default)]
pub struct DiskList {
    entries: [Option<DiskInfo>; MAX_DISKS],
    len: usize,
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

/// Discovers all SATA and SAS direct-access disks attached to the controller.
///
/// If the controller advertises `SAS_STP` or `SAS_SSP`, polls `PHY_INFO` up to 15 s so slow-spinning HDDs and links
/// restarted by a soft reset can come up: waits while any PHY is transitional (`Up` with `NO_HANDLE`), allows a 2 s
/// settle window after the last newly discovered PHY, and exits after 3 s if no PHY shows any link activity.
///
/// # Errors
///
/// Returns [`DiskError`] only if `PHY_INFO` itself fails at the controller level. Individual unresponsive or
/// non-block devices are skipped so remaining healthy disks remain bootable.
pub fn scan_disks<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>) -> Result<DiskList, DiskError> {
    scan_disks_with_poll(ctrl, PHY_SCAN_MAX_WAIT_MS, PHY_SCAN_POLL_MS, PHY_SCAN_SETTLE_MS, PHY_SCAN_EMPTY_WAIT_MS)
}

/// Variant of [`scan_disks`] with configurable polling parameters (in milliseconds) for deterministic testing.
///
/// # Errors
///
/// Returns [`DiskError`] if `PHY_INFO` fails.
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

    let table = poll_phy_table(ctrl, max_wait_ms, poll_interval_ms, settle_ms, empty_wait_ms)?;
    let mut disks = DiskList::new();

    for entry in &table.entries {
        if !phy_entry_is_ready(entry) {
            continue;
        }
        let disk = match PhyProtocol::from_raw(entry.protocol) {
            Some(PhyProtocol::Sata) if has_stp => probe_sata_disk(ctrl, entry).ok().flatten(),
            Some(PhyProtocol::SasSsp) if has_ssp => probe_sas_disk(ctrl, entry).ok().flatten(),
            _ => None,
        };
        if let Some(disk) = disk {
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
            DiskTransport::Sata { lba48 } => {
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
            DiskTransport::Sata { lba48 } => {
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
        DiskTransport::Sata { lba48 } => {
            let mut fis = [0u8; FIS_SIZE];
            fis[0] = FIS_REG_H2D;
            fis[1] = ATA_FIS_FLAG_COMMAND;
            fis[2] = if lba48 { ATA_CMD_FLUSH_CACHE_EXT } else { ATA_CMD_FLUSH_CACHE };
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
    /// Logical sector size in bytes.
    pub block_size: u32,
    /// Total logical sectors on the drive.
    pub block_count: u64,
    /// Trimmed ASCII model string buffer.
    pub model: [u8; 40],
    /// Length of trimmed ASCII model string.
    pub model_len: usize,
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

    let mut raw_model = [0u8; 40];
    for (i, dst) in raw_model.iter_mut().enumerate() {
        let b = data[27 * 2 + (i ^ 1)];
        *dst = if (0x20..0x7f).contains(&b) { b } else { b' ' };
    }
    let (model, model_len) = trim_ascii_40(&raw_model);

    Some(AtaIdentity { lba48, block_size, block_count, model, model_len })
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

fn phy_entry_is_transitional(entry: &PhyInfoEntry) -> bool {
    LinkState::from_raw(entry.link_state) == Some(LinkState::Up) && entry.itct_handle == NO_HANDLE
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

fn probe_sata_disk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    entry: &PhyInfoEntry,
) -> Result<Option<DiskInfo>, DiskError> {
    let mut fis = [0u8; FIS_SIZE];
    fis[0] = FIS_REG_H2D;
    fis[1] = ATA_FIS_FLAG_COMMAND;
    fis[2] = ATA_CMD_IDENTIFY_DEVICE;

    let mut identify = [0u8; 512];
    exec_stp(ctrl, entry.itct_handle, fis, StpProtocol::Pio, Direction::FromDevice, None, Some(&mut identify))?;

    let Some(ident) = parse_ata_identify(&identify) else {
        return Ok(None);
    };

    Ok(Some(DiskInfo {
        phy_id: entry.phy_id,
        itct_handle: entry.itct_handle,
        transport: DiskTransport::Sata { lba48: ident.lba48 },
        block_size: ident.block_size,
        block_count: ident.block_count,
        model: ident.model,
        model_len: ident.model_len,
    }))
}

fn probe_sas_disk<B: ControllerBus>(
    ctrl: &mut Pm8011Controller<B>,
    entry: &PhyInfoEntry,
) -> Result<Option<DiskInfo>, DiskError> {
    // 1. TEST UNIT READY: handle PUIS spin-up (02/04/02 -> START STOP UNIT), Becoming Ready (02/04/01, up to 20 s),
    // Unit Attention (06), and SCSI/firmware BUSY.
    if !wait_sas_unit_ready(ctrl, entry.itct_handle)? {
        return Ok(None);
    }

    // 2. INQUIRY (36 bytes): allow short transfers per SPC; skip non-block devices.
    let mut inq_cdb = [0u8; 16];
    inq_cdb[0] = SCSI_OP_INQUIRY;
    inq_cdb[4] = 36;
    let mut inq = [0u8; 36];
    exec_ssp_with_ua_retry(ctrl, entry.itct_handle, inq_cdb, 6, Direction::FromDevice, None, Some(&mut inq), true)?;

    let qualifier = (inq[0] >> 5) & 0x07;
    let pdt = inq[0] & 0x1f;
    if qualifier != 0 || (pdt != SCSI_PDT_DIRECT_ACCESS && pdt != SCSI_PDT_RBC) {
        return Ok(None);
    }
    let (model, model_len) = format_scsi_model(&inq);

    // 3. READ CAPACITY(10), falling back to READ CAPACITY(16) when last_lba == 0xffff_ffff.
    let mut cap10_cdb = [0u8; 16];
    cap10_cdb[0] = SCSI_OP_READ_CAPACITY_10;
    let mut cap10 = [0u8; 8];
    exec_ssp_with_ua_retry(
        ctrl,
        entry.itct_handle,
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
            entry.itct_handle,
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
        phy_id: entry.phy_id,
        itct_handle: entry.itct_handle,
        transport: DiskTransport::Sas,
        block_size,
        block_count,
        model,
        model_len,
    }))
}

fn wait_sas_unit_ready<B: ControllerBus>(ctrl: &mut Pm8011Controller<B>, itct_handle: u16) -> Result<bool, DiskError> {
    let tur_cdb = [SCSI_OP_TEST_UNIT_READY; 16];
    let mut waited_ms = 0u32;
    let mut start_sent = false;
    let mut ua_busy_retries = 0usize;

    loop {
        match exec_ssp_once(ctrl, itct_handle, tur_cdb, 6, Direction::None, None, None, false) {
            Ok(()) => return Ok(true),
            Err(DiskError::ScsiError {
                status: SCSI_STATUS_CHECK_CONDITION,
                sense:
                    Some(ScsiSense {
                        key: SCSI_SENSE_NOT_READY,
                        asc: SCSI_ASC_LUN_NOT_READY,
                        ascq: SCSI_ASCQ_INIT_CMD_REQUIRED,
                    }),
            }) => {
                if !start_sent {
                    let mut start_cdb = [0u8; 16];
                    start_cdb[0] = SCSI_OP_START_STOP_UNIT;
                    start_cdb[4] = 0x01; // START=1
                    match exec_ssp_once(ctrl, itct_handle, start_cdb, 6, Direction::None, None, None, false) {
                        Ok(())
                        | Err(DiskError::ScsiError { .. })
                        | Err(DiskError::FirmwareStatus(StatusCode::Busy)) => {}
                        Err(err) => return Err(err),
                    }
                    start_sent = true;
                }
                if waited_ms >= TUR_MAX_WAIT_MS {
                    return Ok(false);
                }
                let step = TUR_POLL_INTERVAL_MS.min(TUR_MAX_WAIT_MS - waited_ms);
                ctrl.stall_us(u64::from(step) * 1000);
                waited_ms = waited_ms.saturating_add(step);
            }
            Err(DiskError::ScsiError {
                status: SCSI_STATUS_CHECK_CONDITION,
                sense:
                    Some(ScsiSense {
                        key: SCSI_SENSE_NOT_READY,
                        asc: SCSI_ASC_LUN_NOT_READY,
                        ascq: SCSI_ASCQ_BECOMING_READY,
                    }),
            }) => {
                if waited_ms >= TUR_MAX_WAIT_MS {
                    return Ok(false);
                }
                let step = TUR_POLL_INTERVAL_MS.min(TUR_MAX_WAIT_MS - waited_ms);
                ctrl.stall_us(u64::from(step) * 1000);
                waited_ms = waited_ms.saturating_add(step);
            }
            Err(DiskError::ScsiError {
                status: SCSI_STATUS_CHECK_CONDITION,
                sense: Some(ScsiSense { key: SCSI_SENSE_UNIT_ATTENTION, .. }),
            }) if ua_busy_retries < TUR_UA_BUSY_MAX_RETRIES => {
                ua_busy_retries += 1;
                ctrl.stall_us(10_000);
            }
            Err(
                DiskError::ScsiError { status: SCSI_STATUS_BUSY, .. } | DiskError::FirmwareStatus(StatusCode::Busy),
            ) if ua_busy_retries < TUR_UA_BUSY_MAX_RETRIES => {
                ua_busy_retries += 1;
                ctrl.stall_us(50_000);
            }
            Err(err) => return Err(err),
        }
    }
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
        DiskTransport::Sata { lba48: true } => max_by_bounce.min(65_536),
        DiskTransport::Sata { lba48: false } => max_by_bounce.min(256),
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
    let cdb_len = if lba.saturating_add(u64::from(count)) <= u64::from(u32::MAX) && count <= u32::from(u16::MAX) {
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
    data_in: Option<&mut [u8]>,
) -> Result<(), DiskError> {
    let cmd = StpExecCmd {
        fis,
        protocol: protocol as u8,
        ncq_tag: 0,
        aux_len: FIS_SIZE as u16,
        stp_flags: StpExecCmd::RETURN_D2H_ALWAYS,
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
    let cqe = ctrl.exec(sqe, data_out, data_in, Some(&mut d2h), CMD_TIMEOUT_MS)?;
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
    let mut last_err = DiskError::ScsiError {
        status: SCSI_STATUS_CHECK_CONDITION,
        sense: Some(ScsiSense { key: SCSI_SENSE_UNIT_ATTENTION, asc: 0, ascq: 0 }),
    };
    for attempt in 0..=UA_IO_RETRIES {
        let res = exec_ssp_once(ctrl, itct_handle, cdb, cdb_len, dir, data_out, data_in.as_deref_mut(), allow_residual);
        match res {
            Ok(()) => return Ok(()),
            Err(
                err @ DiskError::ScsiError {
                    status: SCSI_STATUS_CHECK_CONDITION,
                    sense: Some(ScsiSense { key: SCSI_SENSE_UNIT_ATTENTION, .. }),
                },
            ) if attempt < UA_IO_RETRIES => {
                last_err = err;
                ctrl.stall_us(10_000);
            }
            Err(
                err @ (DiskError::ScsiError { status: SCSI_STATUS_BUSY, .. }
                | DiskError::FirmwareStatus(StatusCode::Busy)),
            ) if attempt < UA_IO_RETRIES => {
                last_err = err;
                ctrl.stall_us(50_000);
            }
            Err(err) => return Err(err),
        }
    }
    Err(last_err)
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
    let cqe = ctrl.exec(sqe, data_out, data_in, Some(&mut sense), CMD_TIMEOUT_MS)?;

    match cqe.code() {
        Some(StatusCode::Ok) => {
            if !allow_residual && cqe.residual != 0 {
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
            put_word(83, 0x4000 | (1 << 10));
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
        assert_eq!((d48.phy_id, d48.itct_handle, d48.transport), (1, 11, DiskTransport::Sata { lba48: true }));
        assert_eq!(d48.model_str(), "SATA 48");

        // Write and read back 130 sectors (66,560 B > 64 KiB bounce buffer => 2 chunks).
        let write_buf: Vec<u8> = (0..(130 * 512)).map(|i| (i % 251) as u8).collect();
        write_blocks(&mut ctrl, d48, 10, &write_buf).unwrap();
        let mut read_buf = vec![0u8; write_buf.len()];
        read_blocks(&mut ctrl, d48, 10, &mut read_buf).unwrap();
        assert_eq!(read_buf, write_buf);
        flush(&mut ctrl, d48).unwrap();

        let d28 = disks.get(1).unwrap();
        assert_eq!((d28.phy_id, d28.itct_handle, d28.transport), (2, 12, DiskTransport::Sata { lba48: false }));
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
                        (21, SCSI_OP_TEST_UNIT_READY) => MockCommandResult::ok(),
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
                                assert_eq!(&cmd.cdb[..6], &[0x1b, 0x00, 0x00, 0x00, 0x01, 0x00]);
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

        // Reading 4 blocks starting at u32::MAX - 1 crosses 2 TiB (lba + count > u32::MAX) -> MUST use READ(16)!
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
}
