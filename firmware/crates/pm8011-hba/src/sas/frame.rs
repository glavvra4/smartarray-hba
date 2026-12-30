//! What the sequencer is given to send and what it reports: the slots of frames, the events and the received frames.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 5.7, 5.9 and 7.4 to 7.7.

use pm8011_pac::sas::PhyId;
use pm8011_proto::sas::{
    DataPresent, FIS_REG_D2H, FIS_REG_H2D, FIS_SIZE, SMP_MAX_INLINE_REQUEST, SMP_MAX_REQUEST_LEN, SMP_MAX_RESPONSE_LEN,
    SMP_MIN_REQUEST_LEN, SspExecCmd, StpProtocol, TmfFunction,
};

use super::iost::IostTag;
use super::itct::ItctTag;

/// The number of words in the slot of a frame to send.
pub const SLOT_WORDS: usize = 16;
/// The size of the frame that names this controller to a SAS device.
pub const IDENTIFY_SIZE: usize = 0x20;
/// The most bytes of a received frame buffer: the size of a buffer of the queue `0x7f`.
pub const FRAME_SIZE: usize = 0x400;
/// The size of the log of the errors of NCQ.
pub const NCQ_LOG_SIZE: usize = 512;
/// The command READ LOG EXT, the byte 2 of its FIS.
pub const READ_LOG_EXT: u8 = 0x2f;

/// The first word of an SSP command.
const SSP_COMMAND: u32 = 0xb002_0106;
/// The first word of an SSP task management function.
const SSP_TASK: u32 = 0xb002_0116;
/// The length of the information unit of both, 28 bytes, below an empty target port transfer tag.
const SSP_LENGTH: u32 = 0xffff_001c;
/// The first word of a FIS; the protocols add bits.
const STP_FIS: u32 = 0xb002_0200;
/// High bits of word 0 for an inline SMP request (`0xb000_0000 | frame_type`).
const SMP_INLINE_WORD0: u32 = 0xb000_0000;
/// High bits of word 0 for an indirect SMP request via DDR (`0x9000_0000 | 0x4800_0000 | frame_type`).
const SMP_INDIRECT_WORD0: u32 = 0xd800_0000;
/// IMQ opcode 3 status word that identifies an SMP response frame (`aap2.mem` `0x80348334`).
pub const IMQ_SMP_RESPONSE_STATUS: u32 = 0x8001_0040;
/// The offset of the payload in a slot.
const PAYLOAD: usize = 0x10;
/// The offset of the function in the slot of a task management function.
const TASK_FUNCTION: usize = 0x1a;
/// The offset of the tag of the managed command in the slot of a task management function; two zeros follow it.
const MANAGED_TAG: usize = 0x1c;
/// The bits of the first word of READ LOG EXT to a device that has reported an error of NCQ.
const NCQ_RECOVERY: u32 = 0x0008_0800;
/// The first byte of a Set Device Bits FIS.
pub const FIS_SET_DEVICE_BITS: u8 = 0xa1;
/// The size of a Set Device Bits FIS.
const SET_DEVICE_BITS_SIZE: usize = 8;

/// Returns the IDENTIFY frame of a PHY: an end device that is an SSP, STP and SMP initiator.
pub fn identify(sas_address: u64, phy: PhyId) -> [u8; IDENTIFY_SIZE] {
    let mut frame = [0; IDENTIFY_SIZE];
    frame[..0x04].copy_from_slice(&0x000e_0010_u32.to_le_bytes());
    frame[0x04..0x0c].copy_from_slice(b"PMCS8010");
    frame[0x0c..0x14].copy_from_slice(&sas_address.to_be_bytes());
    frame[0x14] = phy.number();
    frame
}

/// The entries of the device and of the command that a frame belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tags {
    /// The device.
    pub itct: ItctTag,
    /// The command.
    pub iost: IostTag,
}

/// The slot of a frame to send.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Slot {
    bytes: [u8; SLOT_WORDS * 4],
}

impl Slot {
    /// Returns a command to a logical unit. The IOST has the length and the direction of the data.
    pub fn ssp_command(tags: Tags, command: &SspExecCmd) -> Self {
        let mut slot = Self::new(SSP_COMMAND, tags, SSP_LENGTH, &command.lun);
        // Bits 2:0 and 6:3 (`aap2.mem` `0x9c841828`): a value that is too large must not get into the other field.
        slot.bytes[0x19] = (command.task_attr & 0x7) | ((command.task_prio & 0xf) << 3);
        slot.bytes[0x1c..0x2c].copy_from_slice(&command.cdb);
        slot
    }

    /// Returns a task management function.
    pub fn ssp_task(tags: Tags, lun: &[u8; 8], function: TmfFunction, managed: Option<IostTag>) -> Self {
        let mut slot = Self::new(SSP_TASK, tags, SSP_LENGTH, lun);
        slot.bytes[TASK_FUNCTION] = function as u8;
        // A field of the frame itself, so the high byte comes first (`aap2.mem` `0x9c860120..0x9c860130`), unlike the
        // device tag (`tags.itct`) in word 3 (`aap2.mem` `0x9c8600b4`), which is little-endian for the sequencer.
        slot.bytes[MANAGED_TAG..][..2].copy_from_slice(&managed.map_or(0, IostTag::raw).to_be_bytes());
        slot
    }

    /// Returns a command to a SATA device; `ncq_recovery` marks `READ LOG EXT` or `SRST` deassert after an error of
    /// NCQ (`re/registers/pm8011-sas-phy.md`, 7.5).
    pub fn stp_command(
        tags: Tags,
        fis: &[u8; FIS_SIZE],
        protocol: StpProtocol,
        ncq_tag: u8,
        ncq_recovery: bool,
    ) -> Self {
        let (flags, ncq_tag) = match protocol {
            // `aap2.mem` `0x9c860348..0x9c8603c8`.
            StpProtocol::SrstAssert => (0x0088_0000, 0),
            StpProtocol::SrstDeassert | StpProtocol::DeviceReset => (0x0008_0000, 0),
            StpProtocol::NonData | StpProtocol::Pio | StpProtocol::Dma => (0, 0),
            StpProtocol::Ncq => (0x0020_0000, u32::from(ncq_tag) << 16),
        };
        let recovery = if ncq_recovery { NCQ_RECOVERY } else { 0 };
        Self::new(STP_FIS | flags | recovery, tags, ncq_tag | FIS_SIZE as u32, fis)
    }

    /// Returns the command that reads the log of the errors of NCQ, after which the device takes commands again.
    pub fn stp_read_log(tags: Tags) -> Self {
        let mut fis = [0; FIS_SIZE];
        // READ LOG EXT, page 10h, LBA bit (Device = 0x40), one sector.
        (fis[0], fis[1], fis[2], fis[4], fis[7], fis[12]) = (FIS_REG_H2D, 0x80, READ_LOG_EXT, 0x10, 0x40, 1);
        Self::new(STP_FIS | NCQ_RECOVERY, tags, FIS_SIZE as u32, &fis)
    }

    /// Returns an inline SMP request slot (`4..=52` bytes excluding the 4-byte hardware CRC), `None` otherwise.
    ///
    /// Hardware layout verified from `aap2.mem`:
    /// - word 0: `0xb000_0000 | req[0]`
    /// - word 1: `itct | (iost << 16)`
    /// - word 2: `(req[2] << 24) | (req[1] << 16) | (req.len() - 4)`
    /// - word 3: `req[3]`
    /// - bytes `0x10..`: `req[4..]` (up to 48 bytes)
    pub fn smp_request(tags: Tags, request: &[u8]) -> Option<Self> {
        if !(SMP_MIN_REQUEST_LEN..=SMP_MAX_INLINE_REQUEST).contains(&request.len()) {
            return None;
        }
        let body = &request[4..];
        let mut slot =
            Self::smp_base(SMP_INLINE_WORD0, tags, [request[0], request[1], request[2], request[3]], body.len());
        slot.bytes[PAYLOAD..][..body.len()].copy_from_slice(body);
        Some(slot)
    }

    /// Returns an indirect SMP request slot whose body (`53..=1028` total bytes, `49..=1024` body bytes) is in DDR
    /// (pointed to by the matching `IOST` entry with `NO_DATA` cleared), `None` if `total_len` is out of range.
    pub fn smp_indirect(tags: Tags, header: [u8; 4], total_len: usize) -> Option<Self> {
        if total_len <= SMP_MAX_INLINE_REQUEST || total_len > SMP_MAX_REQUEST_LEN {
            return None;
        }
        let body_len = total_len - 4;
        let mut slot = Self::smp_base(SMP_INDIRECT_WORD0, tags, header, body_len);
        slot.bytes[PAYLOAD..PAYLOAD + 4].copy_from_slice(&(body_len as u32).to_le_bytes());
        Some(slot)
    }

    fn smp_base(kind_hi: u32, tags: Tags, header: [u8; 4], body_len: usize) -> Self {
        let mut bytes = [0; SLOT_WORDS * 4];
        let owner = u32::from(tags.itct.raw()) | (u32::from(tags.iost.raw()) << 16);
        let word0 = kind_hi | u32::from(header[0]);
        let word2 = (u32::from(header[2]) << 24) | (u32::from(header[1]) << 16) | (body_len as u32);
        let word3 = u32::from(header[3]);
        for (place, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip([word0, owner, word2, word3]) {
            *place = word.to_le_bytes();
        }
        Self { bytes }
    }

    fn new(kind: u32, tags: Tags, length: u32, payload: &[u8]) -> Self {
        let mut bytes = [0; SLOT_WORDS * 4];
        let owner = u32::from(tags.itct.raw()) | (u32::from(tags.iost.raw()) << 16);
        // Word 3 (`slot[0x0c]`) carries the device ITCT tag (`aap2.mem` `0x9c8417f0`, `0x9c8600b4`, `0x9c860504`).
        let head = [kind, owner, length, u32::from(tags.itct.raw())];
        for (place, word) in bytes.as_chunks_mut::<4>().0.iter_mut().zip(head) {
            *place = word.to_le_bytes();
        }
        bytes[PAYLOAD..][..payload.len()].copy_from_slice(payload);
        Self { bytes }
    }

    /// Returns the bytes.
    pub const fn bytes(&self) -> &[u8; SLOT_WORDS * 4] {
        &self.bytes
    }

    /// Returns the words for the GSM.
    pub fn words(&self) -> impl Iterator<Item = u32> {
        self.bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word))
    }
}

/// What an event says.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EventKind {
    /// The command succeeded.
    Good,
    /// The SAS device sent a response.
    Response,
    /// The SATA device reported an error in a FIS.
    AtaError,
    /// A frame came that starts something: IDENTIFY, the first FIS of a SATA device or the answer of an expander.
    Received,
    /// The connection or the transfer failed.
    TransferError,
    /// The sequencer of the PHY has stopped.
    SequencerFault,
    /// A slot of a data descriptor is stuck.
    StuckSlot {
        /// The element of the slot, as the queues `0x7b` to `0x7d` have it.
        element: u32,
        /// What has happened: the stock firmware knows only 1.
        status: u32,
    },
    /// A non-terminal or informational IMQ event (`opcode == 0` without any terminal status bit, such as `0x8000`,
    /// or `opcode == 0xb`). Stock `aap2.mem` (`0x803496c0`, `0x8034b9a4`) and `aap2_zmr.mem` (`0x9c868530`) free any
    /// attached `0x7e`/`0x7f` buffers and leave the `IOST` active to await its final completion.
    Ignored,
    /// An unrecognized IMQ opcode that the stock firmware does not dispatch either.
    Unknown,
}

impl EventKind {
    /// Returns the name of an error for the log, `None` for an event of the normal work.
    pub const fn error_name(self) -> Option<&'static str> {
        match self {
            Self::Good | Self::Response | Self::Received | Self::Ignored => None,
            Self::AtaError => Some("AtaError"),
            Self::TransferError => Some("TransferError"),
            Self::SequencerFault => Some("SequencerFault"),
            Self::StuckSlot { .. } => Some("StuckSlot"),
            Self::Unknown => Some("Unknown"),
        }
    }
}

/// An event of the queues `0x61` and `0x62` (IMQ).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// What it says.
    pub kind: EventKind,
    /// The PHY.
    pub phy: PhyId,
    /// The device entry named in `words[1][15:0]`; `None` for a stuck slot.
    pub itct: Option<ItctTag>,
    /// The command it is about; it means nothing for a frame that no command has asked for. The event of a stuck slot
    /// has none: the tag is in the slot.
    pub iost: Option<IostTag>,
    /// The address of the header of the received frame.
    pub header: Option<u32>,
    /// Whether this event is an SMP response (`opcode == 3`, `status == 0x8001_0040`), whose first 4 bytes lie at
    /// `hdr+0x2c` in the `0x7e` header slot.
    pub is_smp_response: bool,
    /// Full raw 32-bit `words[2]` status word from the IMQ slot.
    pub raw_status: u32,
    /// The opcode in bits 31:28 and the status below: the field `detail` of a command that failed.
    pub detail: u32,
}

impl Event {
    /// Splits the words of an event, matching the stock `aap2.mem` IMQ fast path (`0x9c85c48c`), dispatcher
    /// (`0x8034b774..0x8034b9f4`), and opcode-0 handler (`0x80349458..0x803496d8`).
    pub const fn parse(words: [u32; 4]) -> Self {
        let [head, tags, status, header] = words;
        let opcode = (head >> 1) & 0xf;
        let has_frame = status & (1 << 31) != 0;
        let code = status & 0x7fff_ffff;
        let kind = match (opcode, code) {
            // Fast-path SATA GOOD (`0x9c85c4d0`) and STP with returned D2H FIS (`0x8000_0200`, `aap2.mem`
            // `0x80349540 -> 0x803489a4` when `RETURN_FIS` bit 24 is set in `IOST[0]`).
            (0, 0x200) => EventKind::Good,
            // Fast-path SSP GOOD (`0x9c85c4a4`) and slow-path GOOD (`0x803496a0`, `0x8034b824`). The stock firmware
            // compares all 32 bits, so none of these codes counts with bit 31 set.
            (0, 0x1 | 0x0001_0001) | (1, 0x22) if !has_frame => EventKind::Good,
            // Bit 17 (`0x80349498` -> `0x80347dbc`): SSP/TMF response IU in `0x7f`, or error if no frame attached.
            (0, _) if code & 0x0002_0000 != 0 => {
                if has_frame {
                    EventKind::Response
                } else {
                    EventKind::TransferError
                }
            }
            // Bits 4:1 with bit 31 set (`0x803494cc..0x80349520`): SSP Response IU or TMF response.
            (0, _) if has_frame && code & 0x1e != 0 => EventKind::Response,
            // Bit 8 (`0x803495bc` -> `0x80348dd8`): SATA D2H/SDB error FIS.
            (0, _) if code & 0x100 != 0 => EventKind::AtaError,
            // Bits 5, 6, 7 (`0x80349574`, `0x803495ec`, `0x8034957c`): GOOD for SAS; for SATA, bit 6 (`0x40`)
            // signals delivery error `0x51` and is rejected in `SasTransport::answer`.
            (0, _) if code & (0x20 | 0x40 | 0x80) != 0 => EventKind::Good,
            // Any other opcode-0 status (e.g. `0x8000` seen on live SAS expander SSP commands) or opcode 0xb:
            // stock `aap2.mem` (`0x803496c0`, `0x8034b9a4`) frees any attached `0x7e`/`0x7f` slots and does not
            // complete or abort the active IOST.
            (0 | 0xb, _) => EventKind::Ignored,
            (2, 0x25 | 0x3034) => EventKind::AtaError,
            (1 | 2 | 5, _) => EventKind::TransferError,
            (3, _) => EventKind::Received,
            (4, _) => EventKind::SequencerFault,
            // The second word is no pair of tags here (`aap2.mem` `0x8034b250`).
            (6, _) => EventKind::StuckSlot { element: tags, status },
            _ => EventKind::Unknown,
        };
        let is_slot = matches!(kind, EventKind::StuckSlot { .. });
        Self {
            kind,
            phy: PhyId::ALL[((head >> 8) & 0x7) as usize],
            itct: if is_slot { None } else { Some(ItctTag::from_raw(tags as u16)) },
            iost: if is_slot { None } else { Some(IostTag::from_raw((tags >> 16) as u16)) },
            header: if has_frame && !is_slot { Some(header) } else { None },
            is_smp_response: opcode == 3 && status == IMQ_SMP_RESPONSE_STATUS,
            raw_status: status,
            detail: (opcode << 28) | (status & 0x0fff_ffff),
        }
    }

    /// Returns whether this `opcode == 0` event carries status bit 6 (`0x40`), which stock `aap2.mem` (`0x803495ec`..
    /// `0x8034967c`) treats as delivery error `0x51` for SATA commands while accepting it as GOOD for SAS commands.
    pub const fn is_sata_bit6_error(&self) -> bool {
        (self.detail >> 28) == 0 && (self.raw_status & 0x40) != 0 && (self.raw_status & 0x7fff_ffff) != 0x200
    }

    /// Classifies how the `0x7e` header and optional `0x7f` buffer of this event must be parsed.
    pub const fn rx_frame_kind(&self) -> RxFrameKind {
        if self.is_smp_response {
            RxFrameKind::SmpResponse
        } else if matches!(self.kind, EventKind::Received) {
            RxFrameKind::Unsolicited
        } else {
            RxFrameKind::CommandResponse
        }
    }
}

/// How an incoming `0x7e` frame header + optional `0x7f` buffer must be interpreted (`aap2.mem` `0x8034aa64..0x8034ab64`,
/// `0x80348334`, `0x80347f80`, `0x803485a4`).
///
/// Hardware sets bit 16 of `hdr[0]` on **all** SAS frames (IDENTIFY, SMP responses, and SSP responses), not only
/// IDENTIFY; `aap2.mem` only treats bit 16 as IDENTIFY inside the unsolicited-frame handler (`opcode == 3`,
/// `status == 0x8000_0040`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxFrameKind {
    /// Unsolicited frame (`opcode == 3`, `status != 0x8001_0040`): bit 16 of `hdr[0]` selects inline IDENTIFY vs FIS.
    Unsolicited,
    /// SMP response (`opcode == 3`, `status == 0x8001_0040`): 4 B header at `hdr+0x2c`, body in `0x7f` buffer.
    SmpResponse,
    /// Command response (SSP Response IU / Sense / TMF or SATA FIS): never IDENTIFY; payload in `0x7f` or inline.
    CommandResponse,
}

/// Where the payload bytes of a received frame live.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FramePayload {
    /// No payload bytes to read (for example `hdr[1]` has bit 31 set without bit 30 on a non-IDENTIFY frame).
    None,
    /// Inline inside the `0x7e` header slot at `hdr + 0x10` (always used for IDENTIFY frames, and when no `0x7f`
    /// buffer is attached).
    Inline,
    /// In the attached `0x7f` buffer slot (`hdr[1]` bits 31 and 30 both set on a non-IDENTIFY frame).
    Buffer,
}

/// The header of a received frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FrameHeader {
    /// The number of bytes of payload to copy.
    pub length: usize,
    /// The frame is IDENTIFY and not a FIS; it tells SAS from SATA.
    pub is_identify: bool,
    /// Attached `0x7f` buffer slot (`hdr[1]` bit 31 set); must always be freed back to queue `0x7f`.
    pub buffer: Option<u32>,
    /// Where the payload bytes live.
    pub payload: FramePayload,
}

impl FrameHeader {
    /// The offset of the bytes of a frame without a buffer (and always for IDENTIFY frames).
    pub const INLINE: u32 = 0x10;
    /// The most bytes of a frame without a buffer.
    pub const INLINE_SIZE: usize = 0x50;
    /// Size of an incoming IDENTIFY frame inline at `hdr+0x10..0x2c` (28 bytes, `aap2.mem` `0x80348edc`).
    pub const IDENTIFY_FRAME_SIZE: usize = 0x1c;
    /// Byte offset inside a `0x7e` header slot where hardware places the first 4 bytes of an SMP response
    /// (`[0x41, func, result, resp_len]`, word index 11, `aap2.mem` `0x80348334..0x80348468`).
    pub const SMP_HEADER_OFFSET: u32 = 0x2c;

    /// Splits the first two words of a header (`aap2.mem` `0x8034b7d4..0x8034b804`, `0x8034b9c0`, `0x8034ab0c..0x8034ab34`,
    /// `0x80348334`, `0x80347f80`, `0x803485a4`).
    pub fn parse(words: [u32; 2], kind: RxFrameKind) -> Self {
        let is_identify = kind == RxFrameKind::Unsolicited && (words[0] & (1 << 16) != 0);
        let has_buffer = words[1] & (1 << 31) != 0;
        let buffer = has_buffer.then_some(words[1] & 0x007f_ffff);
        let raw_len = (words[0] & 0xffff) as usize;
        if is_identify {
            // IDENTIFY is always read inline from `hdr+0x10..0x2c` (28 bytes), even if a `0x7f` buffer is attached.
            let length = if raw_len == 0 { Self::IDENTIFY_FRAME_SIZE } else { raw_len.min(Self::IDENTIFY_FRAME_SIZE) };
            return Self { length, is_identify: true, buffer, payload: FramePayload::Inline };
        }
        if has_buffer && (words[1] & (1 << 30) != 0) {
            Self { length: FRAME_SIZE.min(raw_len), is_identify: false, buffer, payload: FramePayload::Buffer }
        } else if has_buffer || kind == RxFrameKind::SmpResponse {
            // Bit 31 set without bit 30 (or SMP response without 0x7f buffer): no payload in buffer; free 0x7f if set.
            Self { length: 0, is_identify: false, buffer, payload: FramePayload::None }
        } else {
            Self {
                length: Self::INLINE_SIZE.min(raw_len),
                is_identify: false,
                buffer: None,
                payload: FramePayload::Inline,
            }
        }
    }
}

/// A received frame, copied out of the memory of the hardware.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReceivedFrame {
    is_identify: bool,
    length: usize,
    bytes: [u8; SMP_MAX_RESPONSE_LEN],
}

impl ReceivedFrame {
    /// Returns a frame without contents.
    pub const fn new() -> Self {
        Self { is_identify: false, length: 0, bytes: [0; SMP_MAX_RESPONSE_LEN] }
    }

    /// Takes the length and the kind of a header and returns the place for the bytes.
    pub fn start(&mut self, header: &FrameHeader) -> &mut [u8] {
        self.is_identify = header.is_identify;
        self.length = header.length.min(FRAME_SIZE);
        &mut self.bytes[..self.length]
    }

    /// Prepends the 4-byte SMP response header from `hdr+0x2c` and returns the slice for the remaining `body_len`
    /// bytes from the `0x7f` buffer (capped cleanly so total length never exceeds [`SMP_MAX_RESPONSE_LEN`]).
    pub fn start_smp(&mut self, smp_header: [u8; 4], body_len: usize) -> &mut [u8] {
        let body_len = body_len.min(FRAME_SIZE);
        self.is_identify = false;
        self.bytes[..4].copy_from_slice(&smp_header);
        self.length = 4 + body_len;
        &mut self.bytes[4..4 + body_len]
    }

    /// Returns whether the frame is IDENTIFY.
    pub const fn is_identify(&self) -> bool {
        self.is_identify
    }

    /// Returns the bytes.
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.length]
    }

    /// Returns the bytes of a FIS of the device, `None` for a shorter frame.
    pub fn fis(&self) -> Option<&[u8; FIS_SIZE]> {
        self.bytes().first_chunk()
    }
}

impl Default for ReceivedFrame {
    fn default() -> Self {
        Self::new()
    }
}

/// Returns the FIS of a SATA device with zeros up to the size of the longest one, `None` for a frame that is cut off.
pub fn device_fis(frame: &[u8]) -> Option<[u8; FIS_SIZE]> {
    let length = if *frame.first()? == FIS_SET_DEVICE_BITS { SET_DEVICE_BITS_SIZE } else { FIS_SIZE };
    let mut fis = [0; FIS_SIZE];
    fis[..length].copy_from_slice(frame.get(..length)?);
    Some(fis)
}

/// The device that an IDENTIFY frame names.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IdentifiedDevice {
    /// The SAS address.
    pub sas_address: u64,
    /// The device is an expander.
    pub is_expander: bool,
}

impl IdentifiedDevice {
    /// Reads an IDENTIFY frame, `None` when nothing is attached, an end device is not an SSP target, or the frame is
    /// too short.
    pub fn parse(frame: &[u8]) -> Option<Self> {
        let address = frame.get(0x0c..)?.first_chunk()?;
        let device_type = (frame[0] >> 4) & 0x7;
        let is_expander = matches!(device_type, 2 | 3);
        // Byte 3 bit 3 is SSP TARGET PORT (SPL-4).
        let is_ssp_target = device_type == 1 && frame[3] & 0x08 != 0;
        (is_ssp_target || is_expander).then_some(Self { sas_address: u64::from_be_bytes(*address), is_expander })
    }
}

/// The information unit of an SSP response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SspResponse<'a> {
    /// The SCSI status.
    pub status: u8,
    /// What the data is.
    pub data_present: DataPresent,
    /// The sense data or the response data, as much of it as was received.
    pub data: &'a [u8],
}

impl<'a> SspResponse<'a> {
    /// Reads a response, `None` for a frame that is too short or has a reserved kind of data.
    pub fn parse(frame: &'a [u8]) -> Option<Self> {
        let (head, data) = frame.split_first_chunk::<0x18>()?;
        let data_present = DataPresent::from_raw(head[0x0a] & 0x3)?;
        let length_at = |at: usize| u32::from_be_bytes([head[at], head[at + 1], head[at + 2], head[at + 3]]) as usize;
        let length = match data_present {
            DataPresent::None => 0,
            DataPresent::Response => length_at(0x14),
            DataPresent::Sense => length_at(0x10),
        };
        Some(Self { status: head[0x0b], data_present, data: &data[..length.min(data.len())] })
    }

    /// Returns the code of the answer to a task management function.
    pub fn task_code(&self) -> Option<u8> {
        if self.data_present == DataPresent::Response { self.data.get(3).copied() } else { None }
    }
}

/// Returns the tag and the D2H FIS of the command that the log of the errors of NCQ blames; `None` when the log is
/// broken or is about a command that was not queued.
pub fn blamed_command(log: &[u8; NCQ_LOG_SIZE]) -> Option<(u8, [u8; FIS_SIZE])> {
    let sum = log.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte));
    let is_queued = log[0] & 0x80 == 0;
    let mut fis = [0; FIS_SIZE];
    fis[0] = FIS_REG_D2H;
    fis[2..14].copy_from_slice(&log[2..14]);
    (sum == 0 && is_queued).then_some((log[0] & 0x1f, fis))
}

#[cfg(test)]
mod tests {
    use pm8011_pac::sas::PhyId;
    use pm8011_proto::sas::{DataPresent, SspExecCmd, StpProtocol, TmfFunction};

    use super::{
        Event, EventKind, FrameHeader, FramePayload, IdentifiedDevice, ReceivedFrame, RxFrameKind, Slot, SspResponse,
        Tags, blamed_command, device_fis, identify,
    };
    use crate::sas::iost::IostTag;
    use crate::sas::itct::{ItctPool, ItctTag};

    fn tags() -> Tags {
        Tags { itct: ItctPool::new().allocate().unwrap(), iost: IostTag::from_raw(0x4003) }
    }

    fn words(slot: &Slot) -> [u32; 16] {
        let mut words = [0; 16];
        for (place, word) in words.iter_mut().zip(slot.words()) {
            *place = word;
        }
        words
    }

    #[test]
    fn the_controller_names_itself_as_an_initiator() {
        #[rustfmt::skip]
        let expected = [
            0x10, 0x00, 0x0e, 0x00, b'P', b'M', b'C', b'S', b'8', b'0', b'1', b'0',
            0x50, 0x01, 0x43, 0x80, 0x12, 0x34, 0x56, 0x78, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
        ];
        assert_eq!(identify(0x5001_4380_1234_5678, PhyId::ALL[3]), expected);
    }

    #[test]
    fn an_ssp_command_has_the_lun_the_attribute_and_the_cdb() {
        let mut cdb = [0; 16];
        cdb[..6].copy_from_slice(&[0x12, 1, 0x80, 0, 0xfc, 0]);
        let lun = [0, 5, 0, 0, 0, 0, 0, 0];
        let command = SspExecCmd { lun, cdb, task_attr: 2, task_prio: 5, cdb_len: 6, ..SspExecCmd::zeroed() };
        let head = [0xb002_0106, 0x4003_0008, 0xffff_001c, 0x0008, 0x0500, 0, 0x2a00, 0x0080_0112];
        let slot = words(&Slot::ssp_command(tags(), &command));
        assert_eq!((&slot[..8], &slot[8..]), (&head[..], &[0xfc, 0, 0, 0, 0, 0, 0, 0][..]));
    }

    #[test]
    fn a_task_attribute_and_a_priority_stay_in_their_own_bits() {
        for (task_attr, task_prio, byte) in [(0xff, 0, 0x07), (0, 0xff, 0x78), (0x0a, 0x15, 0x2a)] {
            let command = SspExecCmd { task_attr, task_prio, ..SspExecCmd::zeroed() };
            let slot = Slot::ssp_command(tags(), &command);
            assert_eq!(slot.bytes()[0x18..0x1c], [0, byte, 0, 0], "{task_attr:#x}, {task_prio:#x}");
        }
    }

    #[test]
    fn a_task_names_its_function_and_the_managed_command() {
        let lun = [0, 5, 0, 0, 0, 0, 0, 0];
        let managed = Some(IostTag::from_raw(0x8011));
        let slot = Slot::ssp_task(tags(), &lun, TmfFunction::AbortTask, managed);
        let expected = [0xb002_0116, 0x4003_0008, 0xffff_001c, 0x0008, 0x0500, 0, 0x0001_0000, 0x1180];
        assert_eq!(words(&slot)[..8], expected);
        // The high byte of the tag goes first on the wire.
        assert_eq!(slot.bytes()[0x1c..0x20], [0x80, 0x11, 0, 0]);
        let slot = Slot::ssp_task(tags(), &lun, TmfFunction::LogicalUnitReset, None);
        assert_eq!(words(&slot)[6..], [0x0008_0000, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    }

    #[test]
    fn a_fis_goes_with_the_bits_of_its_protocol() {
        let fis = core::array::from_fn(|index| index as u8);
        for (protocol, kind, length) in [
            (StpProtocol::SrstAssert, 0xb08a_0200, 0x14),
            (StpProtocol::SrstDeassert, 0xb00a_0200, 0x14),
            (StpProtocol::NonData, 0xb002_0200, 0x14),
            (StpProtocol::Pio, 0xb002_0200, 0x14),
            (StpProtocol::Dma, 0xb002_0200, 0x14),
            (StpProtocol::Ncq, 0xb022_0200, 0x001f_0014),
            (StpProtocol::DeviceReset, 0xb00a_0200, 0x14),
        ] {
            let slot = Slot::stp_command(tags(), &fis, protocol, 31, false);
            assert_eq!(words(&slot)[..4], [kind, 0x4003_0008, length, 0x0008], "{protocol:?}");
            assert_eq!((&slot.bytes()[0x10..0x24], &slot.bytes()[0x24..]), (&fis[..], &[0; 28][..]), "{protocol:?}");
        }
        // SRST deassert during NCQ error recovery sets bit 0x800 in word 0.
        let srst_ncq = Slot::stp_command(tags(), &fis, StpProtocol::SrstDeassert, 0, true);
        assert_eq!(words(&srst_ncq)[0], 0xb00a_0a00);
    }

    #[test]
    fn the_log_of_ncq_is_read_with_the_bits_of_the_recovery() {
        let slot = Slot::stp_read_log(tags());
        assert_eq!(words(&slot)[..5], [0xb00a_0a00, 0x4003_0008, 0x14, 0x0008, 0x002f_8027]);
        assert_eq!(words(&slot)[5..9], [0x4000_0010, 0, 1, 0]);
    }

    #[test]
    fn slot_word3_carries_itct_with_generation_not_iost() {
        let distinct = Tags { itct: ItctTag::from_raw(0x8019), iost: IostTag::from_raw(0x4007) };
        let cmd = SspExecCmd::zeroed();
        let fis = [0_u8; 20];
        for (name, slot) in [
            ("ssp_command", Slot::ssp_command(distinct, &cmd)),
            ("ssp_task", Slot::ssp_task(distinct, &[0; 8], TmfFunction::QueryTask, None)),
            ("stp_command", Slot::stp_command(distinct, &fis, StpProtocol::Dma, 0, false)),
            ("stp_read_log", Slot::stp_read_log(distinct)),
        ] {
            let w = words(&slot);
            assert_eq!((w[1], w[3]), (0x4007_8019, 0x0000_8019), "{name}");
        }
    }

    #[test]
    fn an_smp_request_fits_into_the_slot_or_uses_indirect_ddr() {
        // Inline REPORT GENERAL (4 B): body_len = 0, word2 = (0x11 << 24) | (0x00 << 16) | 0, word3 = 0.
        let rg = Slot::smp_request(tags(), &[0x40, 0x00, 0x11, 0x00]).unwrap();
        assert_eq!(words(&rg)[..5], [0xb000_0040, 0x4003_0008, 0x1100_0000, 0, 0]);
        // Inline DISCOVER (12 B): body_len = 8, req[3] = 0x02, payload at 0x10..0x18.
        let mut disc = [0_u8; 12];
        disc[..4].copy_from_slice(&[0x40, 0x10, 0x1c, 0x02]);
        disc[9] = 7;
        let disc_slot = Slot::smp_request(tags(), &disc).unwrap();
        assert_eq!(words(&disc_slot)[..6], [0xb000_0040, 0x4003_0008, 0x1c10_0008, 2, 0, 0x0000_0700]);
        // Boundaries of inline (4..=52) vs indirect (53..=1028).
        let inline_fits = [0, 3, 4, 52, 53].map(|len| Slot::smp_request(tags(), &[0x40; 53][..len]).is_some());
        assert_eq!(inline_fits, [false, false, true, true, false]);
        let ind = Slot::smp_indirect(tags(), [0x40, 0x91, 0x00, 0x0f], 64).unwrap();
        assert_eq!(words(&ind)[..6], [0xd800_0040, 0x4003_0008, 0x0091_003c, 0x0f, 60, 0]);
        let ind_fits = [52, 53, 1028, 1029].map(|len| Slot::smp_indirect(tags(), [0x40, 1, 2, 3], len).is_some());
        assert_eq!(ind_fits, [false, true, true, false]);
    }

    #[test]
    fn an_event_is_known_by_its_opcode_and_status() {
        for (opcode, status, kind) in [
            (0, 0x1, EventKind::Good),
            (0, 0x200, EventKind::Good),
            (0, 0x0001_0001, EventKind::Good),
            (0, 0x20, EventKind::Good),
            (0, 0x40, EventKind::Good),
            (0, 0x80, EventKind::Good),
            (0, 0x8000_0002, EventKind::Response),
            (0, 0x8000_0010, EventKind::Response),
            (0, 0x8002_0000, EventKind::Response),
            (0, 0x0002_0000, EventKind::TransferError),
            (0, 0x8000_0100, EventKind::AtaError),
            // Bits 4:1 without bit 31 (no frame) and unrecognised opcode-0 statuses (e.g. 0x8000, 0x400) are
            // non-terminal/ignored in `aap2.mem` (`0x803494cc`, `0x803496c0`), as is opcode 0xb (`0x8034b9a4`).
            (0, 0x0000_0002, EventKind::Ignored),
            (0, 0x0000_8000, EventKind::Ignored),
            (0, 0x8000_8000, EventKind::Ignored),
            (0, 0x400, EventKind::Ignored),
            (0xb, 0, EventKind::Ignored),
            // SSP/slow GOOD codes require bit 31 = 0; SATA `0x200` also arrives with bit 31 set (`0x8000_0200`) when
            // `RETURN_FIS` (`IostKind::StpWithFis`) attaches a D2H FIS to a successful completion.
            (0, 0x8000_0001, EventKind::Ignored),
            (0, 0x8000_0200, EventKind::Good),
            (0, 0x8001_0001, EventKind::Ignored),
            (1, 0x8000_0022, EventKind::TransferError),
            (1, 0x22, EventKind::Good),
            (1, 0x21, EventKind::TransferError),
            (2, 0x22, EventKind::TransferError),
            (2, 0x8000_0025, EventKind::AtaError),
            (2, 0x8000_3034, EventKind::AtaError),
            (3, 0x8000_0040, EventKind::Received),
            (4, 0, EventKind::SequencerFault),
            (5, 0x55, EventKind::TransferError),
            (6, 1, EventKind::StuckSlot { element: 0, status: 1 }),
            (7, 0, EventKind::Unknown),
        ] {
            let event = Event::parse([opcode << 1, 0, status, 0]);
            assert_eq!(event.kind, kind, "opcode {opcode}, status {status:#x}");
            assert_eq!(event.raw_status, status);
        }
        assert!(Event::parse([0, 0, 0x40, 0]).is_sata_bit6_error());
        assert!(!Event::parse([0, 0, 0x200, 0]).is_sata_bit6_error());
        assert!(!Event::parse([0, 0, 0x1, 0]).is_sata_bit6_error());
    }

    #[test]
    fn an_event_names_the_phy_the_command_and_the_frame() {
        let expected = Event {
            kind: EventKind::TransferError,
            phy: PhyId::ALL[5],
            itct: Some(ItctTag::from_raw(0x8009)),
            iost: Some(IostTag::from_raw(0x4003)),
            header: Some(0x0047_8000),
            is_smp_response: false,
            raw_status: 0x8000_1153,
            detail: 0x5000_1153,
        };
        assert_eq!(Event::parse([0x050a, 0x4003_8009, 0x8000_1153, 0x0047_8000]), expected);
        assert_eq!(Event::parse([0, 0, 1, 0x0047_8000]).header, None);
        let smp = Event::parse([(3 << 1) | (2 << 8), 0x0001_0008, 0x8001_0040, 0x47_8060]);
        assert_eq!((smp.kind, smp.is_smp_response, smp.itct), (EventKind::Received, true, Some(ItctTag::from_raw(8))));
    }

    #[test]
    fn an_event_of_a_stuck_slot_has_neither_a_tag_nor_a_frame() {
        let expected = Event {
            kind: EventKind::StuckSlot { element: 0x0009_3000, status: 0x8000_0002 },
            phy: PhyId::ALL[1],
            itct: None,
            iost: None,
            header: None,
            is_smp_response: false,
            raw_status: 0x8000_0002,
            detail: 0x6000_0002,
        };
        assert_eq!(Event::parse([0x010c, 0x0009_3000, 0x8000_0002, 0x0047_8000]), expected);
    }

    #[test]
    fn a_fis_of_a_device_is_as_long_as_its_kind() {
        let bits = [0xa1, 0, 0x41, 0x40, 0x20, 0, 0, 0];
        let mut expected = [0; 20];
        expected[..8].copy_from_slice(&bits);
        assert_eq!(device_fis(&bits), Some(expected));
        assert_eq!((device_fis(&bits[..7]), device_fis(&[])), (None, None));
        assert_eq!((device_fis(&[0x34; 20]), device_fis(&[0x34; 19])), (Some([0x34; 20]), None));
    }

    #[test]
    fn a_header_tells_sas_from_sata_and_where_the_bytes_are() {
        let header = |length, is_identify, buffer, payload| FrameHeader { length, is_identify, buffer, payload };
        assert_eq!(
            FrameHeader::parse([0x0001_001c, 0], RxFrameKind::Unsolicited),
            header(0x1c, true, None, FramePayload::Inline)
        );
        // Both bit 31 and bit 30 set on a non-IDENTIFY frame: read payload from 0x7f buffer and free it.
        assert_eq!(
            FrameHeader::parse([0x0000_0014, 0xc049_a400], RxFrameKind::CommandResponse),
            header(0x14, false, Some(0x0049_a400), FramePayload::Buffer)
        );
        // Bit 16 set on an SMP response or SSP response is NOT IDENTIFY: must read body from 0x7f buffer!
        assert_eq!(
            FrameHeader::parse([0x0001_0030, 0xc049_a400], RxFrameKind::SmpResponse),
            header(0x30, false, Some(0x0049_a400), FramePayload::Buffer)
        );
        assert_eq!(
            FrameHeader::parse([0x0001_002a, 0xc049_a400], RxFrameKind::CommandResponse),
            header(0x2a, false, Some(0x0049_a400), FramePayload::Buffer)
        );
        // SMP response with no 0x7f buffer attached yields empty body (4 B header only at hdr+0x2c).
        assert_eq!(
            FrameHeader::parse([0x0001_0030, 0], RxFrameKind::SmpResponse),
            header(0, false, None, FramePayload::None)
        );
        // Bit 31 set without bit 30: buffer must be freed to 0x7f, but no data is read.
        assert_eq!(
            FrameHeader::parse([0x0000_0038, 0x8049_a400], RxFrameKind::CommandResponse),
            header(0, false, Some(0x0049_a400), FramePayload::None)
        );
        // Bit 30 without bit 31: no 0x7f buffer is attached; read inline.
        assert_eq!(
            FrameHeader::parse([0x0000_0014, 0x4049_a400], RxFrameKind::CommandResponse),
            header(0x14, false, None, FramePayload::Inline)
        );
        // Unsolicited IDENTIFY with bit 31 (or bits 31+30) set: ALWAYS read 28-byte inline AND free 0x7f.
        assert_eq!(
            FrameHeader::parse([0x0001_0000, 0x8049_a400], RxFrameKind::Unsolicited),
            header(0x1c, true, Some(0x0049_a400), FramePayload::Inline)
        );
        assert_eq!(
            FrameHeader::parse([0x0001_001c, 0xc049_a400], RxFrameKind::Unsolicited),
            header(0x1c, true, Some(0x0049_a400), FramePayload::Inline)
        );
        assert_eq!(FrameHeader::parse([0xffff, 0], RxFrameKind::CommandResponse).length, 0x50);
        assert_eq!(FrameHeader::parse([0xffff, 0xc000_0000], RxFrameKind::CommandResponse).length, 0x400);
    }

    #[test]
    fn a_frame_has_only_the_bytes_that_came() {
        let mut frame = ReceivedFrame::new();
        frame.start(&FrameHeader::parse([20, 0], RxFrameKind::CommandResponse)).fill(0x34);
        assert_eq!((frame.is_identify(), frame.fis()), (false, Some(&[0x34; 20])));
        frame.start(&FrameHeader::parse([0x1_0013, 0], RxFrameKind::Unsolicited)).fill(1);
        assert_eq!((frame.is_identify(), frame.bytes(), frame.fis()), (true, &[1; 19][..], None));
        frame.start_smp([0x41, 0x10, 0x00, 0x1c], 4).copy_from_slice(&[1, 2, 3, 4]);
        assert_eq!((frame.is_identify(), frame.bytes()), (false, &[0x41, 0x10, 0x00, 0x1c, 1, 2, 3, 4][..]));
        // Oversized SMP body is capped to 1024 so total never exceeds 1028.
        let body = frame.start_smp([0x41, 0, 0, 0], 2000);
        assert_eq!(body.len(), 1024);
        assert_eq!(frame.bytes().len(), 1028);
    }

    #[test]
    fn an_identify_frame_names_an_end_device_or_an_expander() {
        let mut frame = [0; 0x1c];
        frame[0x0c..0x14].copy_from_slice(&0x5000_c500_1234_5678_u64.to_be_bytes());
        for (first, target_bits, expected) in [
            (0x00, 0x08, None),
            (0x10, 0x08, Some(false)),
            // End device without SSP TARGET bit (e.g. another initiator) is refused.
            (0x10, 0x00, None),
            (0x20, 0x00, Some(true)),
            (0x30, 0x00, Some(true)),
            (0x40, 0x08, None),
        ] {
            (frame[0], frame[3]) = (first, target_bits);
            let device = |is_expander| IdentifiedDevice { sas_address: 0x5000_c500_1234_5678, is_expander };
            assert_eq!(IdentifiedDevice::parse(&frame), expected.map(device), "{first:#x} {target_bits:#x}");
        }
        (frame[0], frame[3]) = (0x10, 0x08);
        assert_eq!(IdentifiedDevice::parse(&frame[..0x13]), None);
    }

    #[test]
    fn a_response_has_sense_data_or_a_code() {
        let mut frame = [0; 0x1c];
        (frame[0x0a], frame[0x0b], frame[0x13], frame[0x17], frame[0x1b]) = (2, 2, 2, 4, 8);
        let sense = SspResponse { status: 2, data_present: DataPresent::Sense, data: &[0, 0] };
        assert_eq!(SspResponse::parse(&frame), Some(sense));
        // The device announces more than has arrived.
        frame[0x13] = 18;
        assert_eq!(SspResponse::parse(&frame).unwrap().data, [0, 0, 0, 8]);
        frame[0x0a] = 1;
        assert_eq!(SspResponse::parse(&frame).unwrap().task_code(), Some(8));
        frame[0x0a] = 0;
        let bare = SspResponse::parse(&frame).unwrap();
        assert_eq!((bare.status, bare.data.len(), bare.task_code()), (2, 0, None));
        frame[0x0a] = 3;
        assert_eq!((SspResponse::parse(&frame), SspResponse::parse(&frame[..0x17])), (None, None));
    }

    #[test]
    fn the_log_blames_a_queued_command() {
        let mut log = [0; 512];
        log[..14].copy_from_slice(&[0x05, 0, 0x41, 0x40, 0x11, 0x22, 0x33, 0x40, 0x44, 0, 0, 0, 8, 0]);
        let sum = log.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte));
        log[511] = sum.wrapping_neg();
        let fis = [0x34, 0, 0x41, 0x40, 0x11, 0x22, 0x33, 0x40, 0x44, 0, 0, 0, 8, 0, 0, 0, 0, 0, 0, 0];
        assert_eq!(blamed_command(&log), Some((5, fis)));
        log[511] ^= 1;
        assert_eq!(blamed_command(&log), None);
        // The bit NQ with a correct sum.
        log[511] = (sum + 0x80).wrapping_neg();
        log[0] = 0x85;
        assert_eq!(blamed_command(&log), None);
    }
}
