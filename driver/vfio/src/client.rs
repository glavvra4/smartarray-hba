//! The host side of the protocol with one queue that is polled.
//!
//! [`Client::probe`] only reads, so it is safe for a card with the stock firmware. Only a card it has recognized can
//! become a [`Session`], which writes the registers and gives the card DMA. [`Client::emergency_switch_bank`] writes the
//! registers as well, but needs neither a queue nor DMA. [`FirmwareLog::read`] only reads, and needs no working firmware.

mod flash;
mod log;

use std::fmt;
use std::time::Duration;

use pm8011_proto::cfg::{Capabilities, CfgTable, HOST_PAGE_SIZE, IdentifyData, Notification, QueueDesc, SIGNATURE};
use pm8011_proto::crc32::crc32;
use pm8011_proto::flash::{EmergencySwitchError, FlashBank, FlashFault};
use pm8011_proto::queue::{CqCursor, Cqe, Direction, Opcode, QueueDepth, RingState, Sqe, SqeFlags, StatusCode};
use pm8011_proto::regs::{self, DoorbellWord, FwState};
use pm8011_proto::sas::{
    FIS_REG_H2D, FIS_SIZE, MAX_PHYS, MAX_SENSE_SIZE, MAX_TARGETS, PhyAction, PhyControlCmd, PhyInfoTable, SspDetail,
    SspExecCmd, StpDetail, StpExecCmd, StpProtocol, TargetEntry, TargetListHeader, TargetResetAction, TargetResetCmd,
    TaskAttribute, WCS_SIZE,
};
use pm8011_proto::{MIN_QUEUE_DEPTH, PROTO_MAJOR, PROTO_MINOR};

pub(crate) use self::flash::{
    FlashBackend, FlashBoardIdentity, FlashRange, decode_flash_status, read_flash_range, switch_bank_checked,
};
pub(crate) use self::log::FirmwareLog;
use crate::transport::{BarTransport, DmaBuffer, TransportError};

/// The first bytes of the table of the stock firmware, the signature of CISS.
const STOCK_SIGNATURE: [u8; 4] = *b"CISS";
/// The offset of the half of the table that the host writes.
const HOST_HALF: usize = pm8011_proto::cfg::CFG_HOST_OFFSET;

const BOOT_LIMIT: Duration = Duration::from_secs(30);
const BOOT_STEP: Duration = Duration::from_millis(100);
/// The firmware does not answer the doorbell while it erases and writes a sector of the flash, up to 15 seconds.
const DOORBELL_LIMIT: Duration = Duration::from_secs(15);
/// After this time the firmware completes a command itself.
const CMD_TIMEOUT_MS: u32 = 30_000;
/// The host waits longer than the firmware.
const CMD_LIMIT: Duration = Duration::from_secs(35);
const POLL_STEP: Duration = Duration::from_millis(1);

const ATA_CMD_IDENTIFY_DEVICE: u8 = 0xec;
/// The bit C of a Register H2D FIS: the FIS carries a command.
const FIS_COMMAND: u8 = 0x80;
const ATA_IDENTIFY_SIZE: usize = 512;
const SCSI_CMD_INQUIRY: u8 = 0x12;
/// The length of the standard INQUIRY data that every device has.
const INQUIRY_SIZE: usize = 36;
/// The lowest ITCT target handle (`0..=7` are HBA PHY IDs).
const MIN_TARGET_HANDLE: u16 = MAX_PHYS as u16;
/// The highest ITCT target handle (`8..=255`, 248 targets).
const MAX_TARGET_HANDLE: u16 = MIN_TARGET_HANDLE + MAX_TARGETS as u16 - 1;
/// Buffer size large enough for `TargetListHeader` plus all [`MAX_TARGETS`] [`TargetEntry`] records (`<= 8192`).
pub(crate) const TARGET_LIST_BUF_SIZE: usize = TargetListHeader::SIZE + MAX_TARGETS * TargetEntry::SIZE;

/// Why the bench has not got what it asked for.
#[derive(Debug)]
pub(crate) enum ClientError {
    /// The access to the card has failed.
    Transport(TransportError),
    /// The firmware does not leave [`FwState::Booting`].
    StillBooting,
    /// The registers point to no table.
    NoTable { scratchpad: u32, ctcfg: u32, ctmem: u32 },
    /// The card has the stock firmware.
    StockFirmware,
    /// The table has the signature of neither firmware.
    ForeignSignature([u8; 8]),
    /// The firmware speaks another major version.
    ProtoMajor(u16),
    /// The firmware allows no ring the client can use.
    QueueLimits,
    /// The firmware has not cleared the bit of the doorbell.
    DoorbellTimeout(u32),
    /// The firmware is in a state other than the one it was asked for.
    WrongState(u32),
    /// The firmware has refused the configuration with the code.
    ConfigRefused(u32),
    /// The firmware does not have the capability of the command.
    Unsupported(Opcode),
    /// The length of the data is above the limit of the firmware.
    TooLong { len: u32, limit: u32 },
    /// The submission ring has no place.
    QueueFull,
    /// The command has not been completed.
    CommandTimeout(Opcode),
    /// An echo of no bytes shows nothing.
    EmptyEcho,
    /// The module has the disks of the card, and the command would take them away.
    DisksAttached,
    /// The completion contradicts the protocol.
    BadCompletion { tag: u32, sq_head: u16, status: u16 },
    /// The command has failed in the controller.
    Command { opcode: Opcode, code: StatusCode, detail: u32 },
    /// The command has ended with a status the protocol does not have.
    UnknownStatus { opcode: Opcode, status: u16, detail: u32 },
    /// The checksum the card has counted is not that of the data.
    EchoCrc { expected: u32, actual: u32 },
    /// The data has come back changed.
    EchoData { offset: usize, expected: u8, actual: u8 },
    /// The module has found that the data has come back changed; it does not tell where.
    EchoReturn,
    /// A SATA disk has returned an error.
    Ata { status: u8, error: u8 },
    /// A SAS disk has returned a status other than GOOD.
    Scsi { status: u8, sense: Vec<u8> },
    /// The device has sent less data than it must.
    ShortData { missing: u32 },
    /// The checksum of IDENTIFY DEVICE is wrong.
    IdentifyChecksum,
    /// BAR0 has no log of the firmware.
    NoLog,
    /// The flash does not hold what was written at the offset.
    Flash { fault: FlashFault, offset: u32 },
    /// The bank has no image to start from.
    EmptyBank(FlashBank),
    /// The firmware has reported success, but the selector has another number.
    BankNotSwitched { target: FlashBank, active: u8 },
    /// Refused a flash write or bank switch on an embedded controller without `--allow-embedded`.
    EmbeddedController { board: String },
    /// The firmware does not have the emergency switch of the bank.
    NoEmergencySwitch,
    /// The emergency switch has failed with the value of `last_error`.
    EmergencySwitch(u32),
}

impl fmt::Display for ClientError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Transport(error) => fmt::Display::fmt(error, f),
            Self::StillBooting => f.write_str("firmware did not finish booting within 30 seconds"),
            Self::NoTable { scratchpad, ctcfg, ctmem } => {
                f.write_str("no PM8011-HBA config table on card: ")?;
                write!(f, "SCRATCHPAD {scratchpad:#010x}, CTCFG {ctcfg:#010x}, CTMEM {ctmem:#010x}")
            }
            Self::StockFirmware => f.write_str("card is running stock firmware (CISS); nothing written to card"),
            Self::ForeignSignature(raw) => write!(f, "unknown config table signature: {raw:02x?}"),
            Self::ProtoMajor(major) => write!(f, "protocol version {major}, supported {PROTO_MAJOR}"),
            Self::QueueLimits => write!(f, "firmware does not allow queue depth {MIN_QUEUE_DEPTH}"),
            Self::DoorbellTimeout(bit) => write!(f, "firmware did not clear bit {bit:#x} in INBOUND_DOORBELL"),
            Self::WrongState(raw) => write!(f, "unexpected firmware state: {raw:#010x}"),
            Self::ConfigRefused(code) => write!(f, "firmware rejected configuration: last_error {code}"),
            Self::Unsupported(opcode) => write!(f, "firmware does not support {opcode:?}"),
            Self::TooLong { len, limit } => write!(f, "{len} bytes exceeds firmware limit of {limit}"),
            Self::QueueFull => f.write_str("submission queue is full"),
            Self::CommandTimeout(opcode) => write!(f, "{opcode:?}: timed out after 35 seconds"),
            Self::EmptyEcho => f.write_str("ECHO_DMA: length 0 tests nothing"),
            Self::DisksAttached => f.write_str("card disks are attached to kernel module; command refused"),
            Self::BadCompletion { tag, sq_head, status } => {
                write!(f, "invalid completion: tag {tag:#x}, sq_head {sq_head}, status {status:#06x}")
            }
            Self::Command { opcode, code, detail } => write!(f, "{opcode:?}: {code:?}, detail {detail:#010x}"),
            Self::UnknownStatus { opcode, status, detail } => {
                write!(f, "{opcode:?}: unknown completion status {status:#06x}, detail {detail:#010x}")
            }
            Self::EchoCrc { expected, actual } => {
                write!(f, "host-to-card DMA read: CRC-32 {actual:#010x}, expected {expected:#010x}")
            }
            Self::EchoData { offset, expected, actual } => {
                write!(f, "card-to-host DMA write: byte {offset} is {actual:#04x}, expected {expected:#04x}")
            }
            Self::EchoReturn => f.write_str("card-to-host DMA write: returned data does not match what was sent"),
            Self::Ata { status, error } => write!(f, "SATA disk error: status {status:#04x}, error {error:#04x}"),
            Self::Scsi { status, sense } => write!(f, "SAS disk error: status {status:#04x}, sense {sense:02x?}"),
            Self::ShortData { missing } => write!(f, "device returned {missing} fewer bytes than expected"),
            Self::IdentifyChecksum => f.write_str("invalid IDENTIFY DEVICE checksum"),
            Self::NoLog => f.write_str("no PM8011-HBA log ring in BAR0"),
            Self::Flash { fault, offset } => {
                let reason = match fault {
                    FlashFault::Timeout => "flash chip timed out",
                    FlashFault::Failed => "flash chip reported an error",
                    FlashFault::Verify => "sector readback does not match written data",
                };
                write!(f, "flash offset {offset:#08x}: {reason}")
            }
            Self::EmptyBank(bank) => write!(f, "bank {} has no valid image; bank selection unchanged", *bank as u8),
            Self::BankNotSwitched { target, active } => {
                write!(f, "selector did not change: bank {active} selected instead of {}", *target as u8)
            }
            Self::EmbeddedController { board } => {
                write!(f, "detected embedded controller {board}: flash modification refused without --allow-embedded")
            }
            Self::NoEmergencySwitch => {
                f.write_str("firmware does not support emergency bank switch; nothing written to card")
            }
            Self::EmergencySwitch(code) => {
                write!(f, "bank switch failed, last_error {code:#x}: {}", describe_emergency_error(*code))
            }
        }
    }
}

/// Returns what an error of the emergency switch means, and what has become of the selector.
fn describe_emergency_error(code: u32) -> &'static str {
    match u8::try_from(code).ok().and_then(EmergencySwitchError::from_raw) {
        Some(EmergencySwitchError::BadMagic) => "firmware did not see magic word; selector unchanged",
        Some(EmergencySwitchError::InvalidBank) => "firmware rejected bank number; selector unchanged",
        Some(EmergencySwitchError::NoImage) => "bank has no valid image; selector unchanged",
        Some(EmergencySwitchError::UnknownChip) => "flash chip or sector layout is unsupported; selector unchanged",
        Some(EmergencySwitchError::ChipTimeout) => {
            "flash chip timed out; selector state uncertain — retry without power-cycling"
        }
        Some(EmergencySwitchError::ChipFailed) => {
            "flash chip reported an error; selector state uncertain — retry without power-cycling"
        }
        Some(EmergencySwitchError::ChipVerify) => {
            "selector readback does not match written data — retry without power-cycling"
        }
        None => "not an emergency bank switch error code; selector state unknown",
    }
}

impl std::error::Error for ClientError {}

impl From<TransportError> for ClientError {
    fn from(error: TransportError) -> Self {
        Self::Transport(error)
    }
}

/// The number of a PHY, 0 to 7.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct PhyId(u8);

impl PhyId {
    /// Returns the PHY, `None` for a number the chip does not have.
    pub(crate) fn new(number: u8) -> Option<Self> {
        if usize::from(number) < MAX_PHYS { Some(Self(number)) } else { None }
    }
}

impl fmt::Display for PhyId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// An ITCT target handle (`8..=255`), identifying a direct-attach or expander-attached target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct TargetHandle(u16);

impl TargetHandle {
    /// Returns the handle when `number` is within `8..=255`.
    pub(crate) fn new(number: u16) -> Option<Self> {
        (MIN_TARGET_HANDLE..=MAX_TARGET_HANDLE).contains(&number).then_some(Self(number))
    }

    /// Returns the handle as a wire `u16`.
    pub(crate) const fn raw(self) -> u16 {
        self.0
    }

    /// Returns the handle as a `u32` for ioctl requests.
    pub(crate) const fn number(self) -> u32 {
        self.0 as u32
    }
}

impl fmt::Display for TargetHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// A disk target specifier: either an HBA PHY ID (`0..=7`) or an ITCT target handle (`8..=255`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct TargetId(u16);

impl TargetId {
    /// Returns the target ID when `number` is within `0..=255`.
    pub(crate) fn new(number: u16) -> Option<Self> {
        (number <= MAX_TARGET_HANDLE).then_some(Self(number))
    }

    /// Returns whether this target refers to an HBA PHY (`0..=7`) rather than an ITCT handle (`8..=255`).
    pub(crate) const fn is_phy(self) -> bool {
        (self.0 as usize) < MAX_PHYS
    }

    /// Returns the raw `Sqe::target_id` value.
    pub(crate) const fn raw(self) -> u16 {
        self.0
    }

    /// Returns the value as a `u32` for ioctl requests.
    pub(crate) const fn number(self) -> u32 {
        self.0 as u32
    }
}

impl From<PhyId> for TargetId {
    fn from(phy: PhyId) -> Self {
        Self(u16::from(phy.0))
    }
}

impl From<TargetHandle> for TargetId {
    fn from(handle: TargetHandle) -> Self {
        Self(handle.0)
    }
}

impl fmt::Display for TargetId {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// Parsed response of `TARGET_LIST`: header metadata followed by all returned [`TargetEntry`] descriptors.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct TargetList {
    pub(crate) header: TargetListHeader,
    pub(crate) entries: Vec<TargetEntry>,
}

impl TargetList {
    /// Parses a `TARGET_LIST` buffer (`TargetListHeader` followed by `header.count` [`TargetEntry`] records).
    pub(crate) fn parse(raw: &[u8]) -> Result<Self, ClientError> {
        let Some(hdr_bytes) = raw.first_chunk::<{ TargetListHeader::SIZE }>() else {
            return Err(ClientError::ShortData { missing: (TargetListHeader::SIZE - raw.len()) as u32 });
        };
        let header = TargetListHeader::from_bytes(hdr_bytes);
        let count = usize::from(header.count);
        let needed = TargetListHeader::SIZE + count * TargetEntry::SIZE;
        if raw.len() < needed {
            return Err(ClientError::ShortData { missing: (needed - raw.len()) as u32 });
        }
        let (chunks, _) = raw[TargetListHeader::SIZE..needed].as_chunks::<{ TargetEntry::SIZE }>();
        let entries = chunks.iter().map(TargetEntry::from_bytes).collect();
        Ok(Self { header, entries })
    }
}

/// Waits until the card is ready. The pauses are counted, not the time of the clock. Returns whether it became ready.
fn wait_until<T: BarTransport>(
    transport: &mut T,
    limit: Duration,
    step: Duration,
    mut is_ready: impl FnMut(&mut T) -> bool,
) -> bool {
    let mut waited = Duration::ZERO;
    while !is_ready(transport) {
        if waited >= limit {
            return false;
        }
        transport.pause(step);
        waited += step;
    }
    true
}

fn read_state<T: BarTransport>(transport: &mut T) -> Option<FwState> {
    FwState::from_raw(transport.read32(regs::SCRATCHPAD))
}

/// Fills `out`, a whole number of words, with BAR0 from an aligned offset.
fn read_bar<T: BarTransport>(transport: &mut T, offset: u32, out: &mut [u8]) {
    for (word, at) in out.as_chunks_mut::<4>().0.iter_mut().zip((offset..).step_by(4)) {
        *word = transport.read32(at).to_le_bytes();
    }
}

fn read_table<T: BarTransport>(transport: &mut T, offset: u32) -> CfgTable {
    let mut raw = [0; CfgTable::SIZE];
    read_bar(transport, offset, &mut raw);
    CfgTable::from_bytes(&raw)
}

/// Finds the table of the firmware PM8011-HBA, whatever the state of the firmware is. Returns it with its offset.
fn find_table<T: BarTransport>(transport: &mut T) -> Result<(CfgTable, u32), ClientError> {
    let bar_len = transport.bar_len();
    if bar_len < u64::from(regs::REGS_SIZE) {
        return Err(ClientError::NoTable { scratchpad: 0, ctcfg: 0, ctmem: 0 });
    }
    let ctcfg = transport.read32(regs::CTCFG_OFFSET);
    let ctmem = transport.read32(regs::CTMEM_OFFSET);
    let is_in_bar = ctcfg & regs::CTCFG_MASK == regs::CTCFG_BAR0
        && ctmem.is_multiple_of(4)
        && u64::from(ctmem) + CfgTable::SIZE as u64 <= bar_len;
    let no_table = ClientError::NoTable { scratchpad: transport.read32(regs::SCRATCHPAD), ctcfg, ctmem };
    if !is_in_bar {
        return Err(no_table);
    }

    let table = read_table(transport, ctmem);
    if table.signature.starts_with(&STOCK_SIGNATURE) {
        return Err(ClientError::StockFirmware);
    }
    if table.signature != SIGNATURE {
        return Err(ClientError::ForeignSignature(table.signature));
    }
    // The stock firmware may have its table anywhere, this one only at a page above the registers.
    if ctmem < regs::REGS_SIZE || !ctmem.is_multiple_of(regs::CFG_TABLE_ALIGN) {
        return Err(no_table);
    }
    if table.proto_major != PROTO_MAJOR {
        return Err(ClientError::ProtoMajor(table.proto_major));
    }
    Ok((table, ctmem))
}

/// A card with the firmware PM8011-HBA that nothing has been written to.
#[derive(Debug)]
pub(crate) struct Client<T> {
    transport: T,
    table: CfgTable,
    table_offset: u32,
    pci_bdf: Option<String>,
}

impl<T: BarTransport> Client<T> {
    /// Recognizes the firmware by reading BAR0 only.
    ///
    /// # Errors
    ///
    /// [`ClientError`] for a card with another firmware, among them the stock one.
    pub(crate) fn probe(mut transport: T) -> Result<Self, ClientError> {
        let is_booted = |transport: &mut T| read_state(transport) != Some(FwState::Booting);
        // A BAR0 without the registers has no state to wait for, and no table either.
        let has_state = transport.bar_len() >= u64::from(regs::REGS_SIZE);
        if has_state && !wait_until(&mut transport, BOOT_LIMIT, BOOT_STEP, is_booted) {
            return Err(ClientError::StillBooting);
        }
        let (table, table_offset) = find_table(&mut transport)?;
        Ok(Self { transport, table, table_offset, pci_bdf: None })
    }

    /// Attaches the known PCI BDF string (e.g. `0000:01:00.0`) for human-facing flash plans and safety errors.
    pub(crate) fn with_pci_bdf(mut self, bdf: impl Into<String>) -> Self {
        self.pci_bdf = Some(bdf.into());
        self
    }

    /// Returns the table as it was at the probe.
    pub(crate) const fn table(&self) -> &CfgTable {
        &self.table
    }

    /// Reads the state of the firmware, `None` for a value that is not of the protocol.
    pub(crate) fn state(&mut self) -> Option<FwState> {
        read_state(&mut self.transport)
    }

    /// Starts one queue without interrupts.
    ///
    /// # Errors
    ///
    /// [`ClientError`]; the transport is dropped then, and with it the access of the card to the memory.
    pub(crate) fn init_polled_queue(mut self) -> Result<Session<T>, ClientError> {
        let depth = QueueDepth::new(MIN_QUEUE_DEPTH)
            .filter(|depth| depth.get() <= self.table.max_queue_depth)
            .ok_or(ClientError::QueueLimits)?;

        self.transport.write32(regs::OUTBOUND_INTR_MASK, regs::INTR_MASK);
        if self.state() != Some(FwState::Ready) {
            self.reset()?;
        }

        self.transport.enable_dma()?;
        let sq = self.transport.alloc_dma(usize::from(depth.get()) * Sqe::SIZE)?;
        let cq = self.transport.alloc_dma(usize::from(depth.get()) * Cqe::SIZE)?;
        let descs = self.transport.alloc_dma(QueueDesc::SIZE)?;
        let desc = QueueDesc {
            sq_dma_addr: sq.iova(),
            cq_dma_addr: cq.iova(),
            depth: depth.get(),
            flags: QueueDesc::ENABLE,
            ..QueueDesc::zeroed()
        };
        self.transport.write_dma(descs, 0, &desc.to_bytes());
        self.commit(&CfgTable {
            host_proto_major: PROTO_MAJOR,
            // The firmware refuses a minor version above its own.
            host_proto_minor: PROTO_MINOR.min(self.table.proto_minor),
            host_features: Notification::FEAT_POLLING,
            num_queues: 1,
            queue_depth: depth.get(),
            queue_desc_addr: descs.iova(),
            host_page_size: HOST_PAGE_SIZE,
            cmd_timeout_ms: CMD_TIMEOUT_MS,
            ..CfgTable::zeroed()
        })?;

        let (ring, cursor) = (RingState::new(depth), CqCursor::new(depth));
        Ok(Session { client: self, sq, cq, ring, cursor, next_tag: 1, sector: None })
    }

    /// Writes the half of the host and asks the firmware to work by it.
    fn commit(&mut self, choice: &CfgTable) -> Result<(), ClientError> {
        let raw = choice.to_bytes();
        let start = self.table_offset + HOST_HALF as u32;
        for (word, at) in raw[HOST_HALF..].as_chunks::<4>().0.iter().zip((start..).step_by(4)) {
            self.transport.write32(at, u32::from_le_bytes(*word));
        }
        self.ring_doorbell(regs::DB_CFG_COMMIT, DOORBELL_LIMIT)?;
        if self.state() == Some(FwState::Running) {
            return Ok(());
        }
        Err(ClientError::ConfigRefused(read_table(&mut self.transport, self.table_offset).last_error))
    }

    /// Stops the queues; after success the card does no DMA.
    fn reset(&mut self) -> Result<(), ClientError> {
        self.ring_doorbell(regs::DB_SOFT_RESET, DOORBELL_LIMIT)?;
        let raw = self.transport.read32(regs::SCRATCHPAD);
        if FwState::from_raw(raw) == Some(FwState::Ready) { Ok(()) } else { Err(ClientError::WrongState(raw)) }
    }

    /// Sets the bit and waits until the firmware clears it.
    fn ring_doorbell(&mut self, bit: u32, limit: Duration) -> Result<(), ClientError> {
        self.transport.write32(regs::INBOUND_DOORBELL, bit);
        let is_done = |transport: &mut T| transport.read32(regs::INBOUND_DOORBELL) & bit == 0;
        if wait_until(&mut self.transport, limit, POLL_STEP, is_done) {
            Ok(())
        } else {
            Err(ClientError::DoorbellTimeout(bit))
        }
    }
}

impl PhyId {
    /// Returns the number of the PHY for a request to the module.
    pub(crate) fn number(self) -> u32 {
        u32::from(self.0)
    }
}

/// What `ECHO_DMA` has shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct EchoReport {
    /// The number of bytes that went to the card and back.
    pub(crate) len: u32,
    /// Their CRC-32, the same on both sides.
    pub(crate) crc: u32,
}

/// What `LOAD_WCS` has changed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct WcsReport {
    /// The CRC-32 of the microcode, the same on both sides.
    pub(crate) crc: u32,
    /// The capabilities of the firmware after the command.
    pub(crate) capabilities: u64,
}

/// What a SATA disk tells about itself.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct AtaIdentity {
    /// The model.
    pub(crate) model: String,
    /// The serial number.
    pub(crate) serial: String,
    /// The version of the firmware.
    pub(crate) firmware: String,
    /// The number of logical sectors.
    pub(crate) sectors: u64,
}

impl AtaIdentity {
    /// Parses the data of IDENTIFY DEVICE.
    pub(crate) fn parse(raw: &[u8; ATA_IDENTIFY_SIZE]) -> Result<Self, ClientError> {
        // The byte 0xa5 tells that the byte after it makes the sum of all bytes 0.
        if raw[510] == 0xa5 && raw.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte)) != 0 {
            return Err(ClientError::IdentifyChecksum);
        }
        let word = |index: usize| u16::from_le_bytes([raw[index * 2], raw[index * 2 + 1]]);
        let number = |first: usize, count: usize| {
            (first..first + count).rev().fold(0_u64, |number, index| (number << 16) | u64::from(word(index)))
        };
        // ATA puts the first character of each pair into the high byte of the word.
        let string = |first: usize, count: usize| {
            let bytes: Vec<u8> = (first..first + count).flat_map(|index| word(index).to_be_bytes()).collect();
            printable(&bytes)
        };
        let has_lba48 = word(83) & (1 << 10) != 0;
        Ok(Self {
            serial: string(10, 10),
            firmware: string(23, 4),
            model: string(27, 20),
            sectors: if has_lba48 { number(100, 4) } else { number(60, 2) },
        })
    }
}

/// What a SCSI device tells about itself.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct ScsiIdentity {
    /// The type of the device, 0 for a disk.
    pub(crate) device_type: u8,
    /// The vendor.
    pub(crate) vendor: String,
    /// The model.
    pub(crate) product: String,
    /// The version of the firmware.
    pub(crate) revision: String,
}

impl ScsiIdentity {
    /// Parses the standard INQUIRY data.
    pub(crate) fn parse(raw: &[u8; INQUIRY_SIZE]) -> Self {
        Self {
            device_type: raw[0] & 0x1f,
            vendor: printable(&raw[8..16]),
            product: printable(&raw[16..32]),
            revision: printable(&raw[32..36]),
        }
    }
}

/// Returns the text up to the first NUL without the spaces around it; what is not printable ASCII becomes `?`, so that
/// no device controls the terminal.
pub(crate) fn printable(bytes: &[u8]) -> String {
    let is_shown = |byte: u8| byte == b' ' || byte.is_ascii_graphic();
    let text = bytes.iter().take_while(|byte| **byte != 0);
    let text: String = text.map(|byte| if is_shown(*byte) { char::from(*byte) } else { '?' }).collect();
    text.trim().to_owned()
}

/// Returns the byte of the pattern of `ECHO_DMA`. It has no period of a power of two, so a shifted block is noticed.
const fn echo_byte(index: usize) -> u8 {
    (index.wrapping_mul(31) + (index >> 8)) as u8
}

/// Returns the CRC-32 of the pattern of `ECHO_DMA`, which the module `pm8011_hba` sends as well.
pub(crate) fn echo_crc(len: u32) -> u32 {
    let pattern: Vec<u8> = (0..len as usize).map(echo_byte).collect();
    crc32(&pattern)
}

/// Returns the error of a SATA disk by the detail of the completion.
pub(crate) fn ata_error(detail: u32) -> ClientError {
    let detail = StpDetail::from_raw(detail);
    ClientError::Ata { status: detail.status, error: detail.error }
}

/// The commands of a card whose queue works; those of its flash are in [`FlashBackend`].
pub(crate) trait CardBackend: FlashBackend {
    /// Returns the capabilities of the firmware as they are now: `LOAD_WCS` adds some.
    fn capabilities(&mut self) -> Result<Capabilities, ClientError>;

    /// Runs `IDENTIFY_CONTROLLER`.
    fn identify(&mut self) -> Result<IdentifyData, ClientError>;

    /// Runs `PHY_INFO`.
    fn phy_info(&mut self) -> Result<PhyInfoTable, ClientError>;

    /// Sends `len` bytes to the card and back and compares them.
    ///
    /// # Errors
    ///
    /// [`ClientError::EchoCrc`] when the way to the card is bad, [`ClientError::EchoData`] or
    /// [`ClientError::EchoReturn`] when the way back is.
    fn echo_dma(&mut self, len: u32) -> Result<EchoReport, ClientError>;

    /// Gives the firmware the microcode of the SAS block. The links of the disks come up later.
    fn load_wcs(&mut self, microcode: &[u8; WCS_SIZE]) -> Result<WcsReport, ClientError>;

    /// Runs an action of `PHY_CONTROL`; the rate mask 0 keeps the rates. The link comes up later: see `PHY_INFO`.
    fn phy_control(&mut self, phy: PhyId, action: PhyAction, rate_mask: u8) -> Result<(), ClientError>;

    /// Runs `TARGET_LIST` and returns all direct-attach and expander-attached targets known to the firmware.
    fn target_list(&mut self) -> Result<TargetList, ClientError>;

    /// Runs `TARGET_RESET` on one target identified by its ITCT handle (`8..=255`).
    fn target_reset(&mut self, handle: TargetHandle, action: TargetResetAction) -> Result<(), ClientError>;

    /// Runs IDENTIFY DEVICE on the SATA disk at `target` (HBA PHY `0..=7` or ITCT handle `8..=255`).
    ///
    /// # Errors
    ///
    /// [`ClientError::Ata`] when the disk fails the command.
    fn sat_identify(&mut self, target: TargetId) -> Result<AtaIdentity, ClientError>;

    /// Runs INQUIRY on unit 0 of the SAS disk at `target` (HBA PHY `0..=7` or ITCT handle `8..=255`).
    ///
    /// # Errors
    ///
    /// [`ClientError::Scsi`] when the disk fails the command.
    fn scsi_inquiry(&mut self, target: TargetId) -> Result<ScsiIdentity, ClientError>;
}

/// A card with a working queue. The commands run one at a time; the drop stops the queue.
#[derive(Debug)]
pub(crate) struct Session<T: BarTransport> {
    client: Client<T>,
    sq: DmaBuffer,
    cq: DmaBuffer,
    ring: RingState,
    cursor: CqCursor,
    next_tag: u32,
    /// The buffer of a sector of the flash. The transport frees no buffer, so all commands of the flash share one.
    sector: Option<DmaBuffer>,
}

impl<T: BarTransport> Session<T> {
    /// Runs `NOP`: the queue works.
    pub(crate) fn nop(&mut self) -> Result<(), ClientError> {
        self.run(Sqe { flags: SqeFlags::new(Direction::None).raw(), ..Sqe::zeroed() }, Opcode::Nop)?;
        Ok(())
    }
}

impl<T: BarTransport> CardBackend for Session<T> {
    fn capabilities(&mut self) -> Result<Capabilities, ClientError> {
        Ok(Capabilities::from_raw(self.client.table.capabilities))
    }

    fn identify(&mut self) -> Result<IdentifyData, ClientError> {
        let data = self.read_from_controller(Opcode::IdentifyController)?;
        Ok(IdentifyData::from_bytes(&data))
    }

    fn phy_info(&mut self) -> Result<PhyInfoTable, ClientError> {
        self.require_phys(Opcode::PhyInfo)?;
        let data = self.read_from_controller(Opcode::PhyInfo)?;
        Ok(PhyInfoTable::from_bytes(&data))
    }

    fn echo_dma(&mut self, len: u32) -> Result<EchoReport, ClientError> {
        self.require(Capabilities::ECHO_DMA, Opcode::EchoDma)?;
        if len == 0 {
            return Err(ClientError::EmptyEcho);
        }
        let limit = self.client.table.max_transfer_bytes;
        if len > limit {
            return Err(ClientError::TooLong { len, limit });
        }

        let sent: Vec<u8> = (0..len as usize).map(echo_byte).collect();
        // Every byte the card does not write differs from the expected one.
        let mut received: Vec<u8> = sent.iter().map(|byte| !byte).collect();
        let source = self.client.transport.alloc_dma(sent.len())?;
        let target = self.client.transport.alloc_dma(sent.len())?;
        self.client.transport.write_dma(source, 0, &sent);
        self.client.transport.write_dma(target, 0, &received);

        let sqe = Sqe {
            flags: SqeFlags::new(Direction::Bidirectional).raw(),
            data_len: len,
            sgl_addr: source.iova(),
            aux_addr: target.iova(),
            ..Sqe::zeroed()
        };
        let actual = self.run(sqe, Opcode::EchoDma)?.residual;
        let expected = crc32(&sent);
        if actual != expected {
            return Err(ClientError::EchoCrc { expected, actual });
        }
        self.client.transport.read_dma(target, 0, &mut received);
        match sent.iter().zip(&received).enumerate().find(|(_, (expected, actual))| expected != actual) {
            Some((offset, (expected, actual))) => {
                Err(ClientError::EchoData { offset, expected: *expected, actual: *actual })
            }
            None => Ok(EchoReport { len, crc: expected }),
        }
    }

    /// Fails with [`ClientError::EchoCrc`] when the firmware has read other bytes than those of the host.
    fn load_wcs(&mut self, microcode: &[u8; WCS_SIZE]) -> Result<WcsReport, ClientError> {
        self.require(Capabilities::LOAD_WCS, Opcode::LoadWcs)?;
        let buffer = self.client.transport.alloc_dma(WCS_SIZE)?;
        self.client.transport.write_dma(buffer, 0, microcode);
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::ToDevice).raw(),
            data_len: WCS_SIZE as u32,
            sgl_addr: buffer.iova(),
            ..Sqe::zeroed()
        };
        let actual = self.run(sqe, Opcode::LoadWcs)?.residual;
        let expected = crc32(microcode);
        if actual != expected {
            return Err(ClientError::EchoCrc { expected, actual });
        }
        // The firmware has added the capabilities of the disks to the table.
        self.client.table = read_table(&mut self.client.transport, self.client.table_offset);
        Ok(WcsReport { crc: actual, capabilities: self.client.table.capabilities })
    }

    fn phy_control(&mut self, phy: PhyId, action: PhyAction, rate_mask: u8) -> Result<(), ClientError> {
        self.require_phys(Opcode::PhyControl)?;
        let cmd = PhyControlCmd { action: action as u8, rate_mask, ..PhyControlCmd::zeroed() };
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::None).raw(),
            target_id: u16::from(phy.0),
            cmd: cmd.to_bytes(),
            ..Sqe::zeroed()
        };
        self.run(sqe, Opcode::PhyControl)?;
        Ok(())
    }

    fn target_list(&mut self) -> Result<TargetList, ClientError> {
        self.require(Capabilities::EXPANDER, Opcode::TargetList)?;
        // The firmware returns as many targets as the buffer holds.
        let len = TARGET_LIST_BUF_SIZE.min(self.client.table.max_transfer_bytes as usize);
        let buffer = self.client.transport.alloc_dma(len)?;
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            data_len: len as u32,
            sgl_addr: buffer.iova(),
            ..Sqe::zeroed()
        };
        let cqe = self.run(sqe, Opcode::TargetList)?;
        let written = len.saturating_sub(cqe.residual as usize);
        let mut raw = vec![0; written];
        self.client.transport.read_dma(buffer, 0, &mut raw);
        TargetList::parse(&raw)
    }

    fn target_reset(&mut self, handle: TargetHandle, action: TargetResetAction) -> Result<(), ClientError> {
        self.require(Capabilities::EXPANDER, Opcode::TargetReset)?;
        let cmd = TargetResetCmd { action: action as u8, ..TargetResetCmd::zeroed() };
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::None).raw(),
            target_id: handle.raw(),
            cmd: cmd.to_bytes(),
            ..Sqe::zeroed()
        };
        self.run(sqe, Opcode::TargetReset)?;
        Ok(())
    }

    fn sat_identify(&mut self, target: TargetId) -> Result<AtaIdentity, ClientError> {
        self.require(Capabilities::SAS_STP, Opcode::StpExec)?;
        let mut cmd = StpExecCmd { protocol: StpProtocol::Pio as u8, ..StpExecCmd::zeroed() };
        cmd.aux_len = FIS_SIZE as u16;
        cmd.fis[..3].copy_from_slice(&[FIS_REG_H2D, FIS_COMMAND, ATA_CMD_IDENTIFY_DEVICE]);
        let (cqe, code, data, _) = self.read_from_disk(target, Opcode::StpExec, cmd.to_bytes(), FIS_SIZE)?;
        if code == StatusCode::DeviceError {
            return Err(ata_error(cqe.detail));
        }
        check_length(&cqe)?;
        AtaIdentity::parse(&data)
    }

    fn scsi_inquiry(&mut self, target: TargetId) -> Result<ScsiIdentity, ClientError> {
        self.require(Capabilities::SAS_SSP, Opcode::SspExec)?;
        let mut cmd = SspExecCmd {
            task_attr: TaskAttribute::Simple as u8,
            aux_len: MAX_SENSE_SIZE,
            cdb_len: 6,
            ..SspExecCmd::zeroed()
        };
        cmd.cdb[0] = SCSI_CMD_INQUIRY;
        cmd.cdb[4] = INQUIRY_SIZE as u8;
        let aux_len = usize::from(MAX_SENSE_SIZE);
        let (cqe, code, data, aux) = self.read_from_disk(target, Opcode::SspExec, cmd.to_bytes(), aux_len)?;
        if code == StatusCode::DeviceError {
            let detail = SspDetail::from_raw(cqe.detail);
            let mut sense = vec![0; usize::from(detail.sense_len)];
            self.client.transport.read_dma(aux, 0, &mut sense);
            return Err(ClientError::Scsi { status: detail.status, sense });
        }
        check_length(&cqe)?;
        Ok(ScsiIdentity::parse(&data))
    }
}

impl<T: BarTransport> Session<T> {
    fn require(&self, capability: Capabilities, opcode: Opcode) -> Result<(), ClientError> {
        let capabilities = Capabilities::from_raw(self.client.table.capabilities);
        if capabilities.contains(capability) { Ok(()) } else { Err(ClientError::Unsupported(opcode)) }
    }

    /// Checks for the commands of the PHYs, which come with either protocol of the disks.
    fn require_phys(&self, opcode: Opcode) -> Result<(), ClientError> {
        self.require(Capabilities::SAS_STP, opcode).or_else(|_| self.require(Capabilities::SAS_SSP, opcode))
    }

    /// Runs a command without parameters that returns a structure of `N` bytes.
    fn read_from_controller<const N: usize>(&mut self, opcode: Opcode) -> Result<[u8; N], ClientError> {
        let buffer = self.client.transport.alloc_dma(N)?;
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            data_len: N as u32,
            sgl_addr: buffer.iova(),
            ..Sqe::zeroed()
        };
        let cqe = self.run(sqe, opcode)?;
        check_length(&cqe)?;
        Ok(self.fetch(buffer))
    }

    /// Runs a command of a disk that reads `N` bytes. Returns the completion, its code, the data and the second buffer.
    fn read_from_disk<const N: usize>(
        &mut self,
        target: TargetId,
        opcode: Opcode,
        cmd: [u8; 32],
        aux_len: usize,
    ) -> Result<(Cqe, StatusCode, [u8; N], DmaBuffer), ClientError> {
        let buffer = self.client.transport.alloc_dma(N)?;
        let aux = self.client.transport.alloc_dma(aux_len)?;
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            target_id: target.raw(),
            data_len: N as u32,
            sgl_addr: buffer.iova(),
            aux_addr: aux.iova(),
            cmd,
            ..Sqe::zeroed()
        };
        let (cqe, code) = self.execute(sqe, opcode)?;
        if code != StatusCode::Ok && code != StatusCode::DeviceError {
            return Err(ClientError::Command { opcode, code, detail: cqe.detail });
        }
        let data = self.fetch(buffer);
        Ok((cqe, code, data, aux))
    }

    fn fetch<const N: usize>(&self, buffer: DmaBuffer) -> [u8; N] {
        let mut raw = [0; N];
        self.client.transport.read_dma(buffer, 0, &mut raw);
        raw
    }

    /// Runs a command that has no result but success.
    fn run(&mut self, sqe: Sqe, opcode: Opcode) -> Result<Cqe, ClientError> {
        match self.execute(sqe, opcode)? {
            (cqe, StatusCode::Ok) => Ok(cqe),
            (cqe, code) => Err(ClientError::Command { opcode, code, detail: cqe.detail }),
        }
    }

    /// Submits the command and waits for its completion, whatever its code is.
    fn execute(&mut self, sqe: Sqe, opcode: Opcode) -> Result<(Cqe, StatusCode), ClientError> {
        let tag = self.next_tag;
        self.next_tag = tag.wrapping_add(1);
        let slot = self.ring.push().ok_or(ClientError::QueueFull)?;
        let word = DoorbellWord::encode(0, self.ring.tail()).ok_or(ClientError::QueueFull)?;
        let sqe = Sqe { opcode: opcode as u16, tag, ..sqe };
        self.client.transport.write_dma(self.sq, usize::from(slot) * Sqe::SIZE, &sqe.to_bytes());
        self.client.transport.write32(regs::INBOUND_POST_Q, word.raw());

        let cqe = self.wait_cqe().ok_or(ClientError::CommandTimeout(opcode))?;
        self.cursor.advance();
        let bad = ClientError::BadCompletion { tag: cqe.tag, sq_head: cqe.sq_head, status: cqe.status };
        if cqe.tag != tag || self.ring.set_head(cqe.sq_head).is_err() {
            return Err(bad);
        }
        let code = cqe.code().ok_or(bad)?;
        Ok((cqe, code))
    }

    /// Waits for the next entry of the completion ring; `None` when it does not come.
    fn wait_cqe(&mut self) -> Option<Cqe> {
        let offset = usize::from(self.cursor.index()) * Cqe::SIZE;
        let (cq, phase) = (self.cq, self.cursor.phase());
        let read = |transport: &mut T| {
            let mut raw = [0; Cqe::SIZE];
            transport.read_dma(cq, offset, &mut raw);
            Cqe::from_bytes(&raw)
        };
        let is_new = |transport: &mut T| read(transport).phase() == phase;
        // The entry is read again: its other fields may be older than the phase in the read that has seen it.
        wait_until(&mut self.client.transport, CMD_LIMIT, POLL_STEP, is_new).then(|| read(&mut self.client.transport))
    }
}

fn check_length(cqe: &Cqe) -> Result<(), ClientError> {
    if cqe.residual == 0 { Ok(()) } else { Err(ClientError::ShortData { missing: cqe.residual }) }
}

impl<T: BarTransport> Drop for Session<T> {
    fn drop(&mut self) {
        // When the firmware does not answer, the drop of the transport still takes the memory away from the card.
        let _ = self.client.reset();
    }
}

#[cfg(test)]
mod tests;
