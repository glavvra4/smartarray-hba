//! The queue pair: submission and completion entries and the arithmetic of their rings.
//!
//! The host keeps at most `depth - 1` commands of a queue unfinished, and a command is finished only when the host has
//! read its completion. This is why the firmware never overruns the completion ring, although nothing tells it how far
//! the host has read.

use core::fmt;

use crate::wire::wire_struct;
use crate::{MAX_QUEUE_DEPTH, MIN_QUEUE_DEPTH};

/// The highest number of entries in the scatter-gather list of a command: one segment of the hardware list.
pub const MAX_SGL_ENTRIES: u16 = 64;

/// The code of a command in [`Sqe::opcode`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Opcode {
    /// Does nothing and completes.
    Nop = 0x0001,
    /// Writes [`crate::cfg::IdentifyData`] to the host.
    IdentifyController = 0x0002,
    /// Copies a buffer of the host through the memory of the controller to another buffer of the host.
    EchoDma = 0x0003,
    /// Loads the microcode of the SAS block and starts the PHYs.
    LoadWcs = 0x0004,
    /// Hangs until something happens at a PHY and completes with an [`AsyncEventDetail`].
    AsyncEvent = 0x0005,
    /// Reports the state and the error counters of a PHY (stage 3).
    PhyInfo = 0x0010,
    /// Enables, disables or resets a PHY (stage 3).
    PhyControl = 0x0011,
    /// Reports all direct and expander-attached targets known to the firmware (protocol 1.3).
    TargetList = 0x0012,
    /// Resets one target by ITCT handle without resetting the expander uplink PHY (protocol 1.3).
    TargetReset = 0x0013,
    /// Sends a Register H2D FIS to a SATA device (stage 3).
    StpExec = 0x0020,
    /// Sends a CDB to a SAS device (stage 3).
    SspExec = 0x0021,
    /// Sends a task management function to a SAS device (stage 3).
    SspTmf = 0x0022,
    /// Sends an SMP request to an expander (stage 3).
    SmpExec = 0x0023,
    /// Writes [`crate::flash::FlashInfoData`] to the host.
    FlashInfo = 0x0030,
    /// Reads a part of the flash.
    FlashRead = 0x0031,
    /// Writes a sector of the bank that neither runs nor is selected.
    FlashWriteSector = 0x0032,
    /// Selects the bank of the next start.
    FlashSwitchBank = 0x0033,
}

impl Opcode {
    /// Returns the command of the code, `None` for a code the protocol does not have ([`StatusCode::InvalidOpcode`]).
    pub const fn from_raw(raw: u16) -> Option<Self> {
        match raw {
            0x0001 => Some(Self::Nop),
            0x0002 => Some(Self::IdentifyController),
            0x0003 => Some(Self::EchoDma),
            0x0004 => Some(Self::LoadWcs),
            0x0005 => Some(Self::AsyncEvent),
            0x0010 => Some(Self::PhyInfo),
            0x0011 => Some(Self::PhyControl),
            0x0012 => Some(Self::TargetList),
            0x0013 => Some(Self::TargetReset),
            0x0020 => Some(Self::StpExec),
            0x0021 => Some(Self::SspExec),
            0x0022 => Some(Self::SspTmf),
            0x0023 => Some(Self::SmpExec),
            0x0030 => Some(Self::FlashInfo),
            0x0031 => Some(Self::FlashRead),
            0x0032 => Some(Self::FlashWriteSector),
            0x0033 => Some(Self::FlashSwitchBank),
            _ => None,
        }
    }
}

/// The direction of the data of a command, as the host sees it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Direction {
    /// The command has no data.
    None = 0,
    /// The controller reads the memory of the host.
    ToDevice = 1,
    /// The controller writes the memory of the host.
    FromDevice = 2,
    /// The controller does both.
    Bidirectional = 3,
}

/// The flags of a command in [`Sqe::flags`]: the direction in bits 1:0 and the known bits above it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SqeFlags(u16);

impl SqeFlags {
    /// The bit of [`Sqe::flags`]: [`Sqe::sgl_addr`] points to a list of [`SglEntry`], not to the data.
    pub const SGL_INDIRECT: u16 = 1 << 2;
    /// The bit of [`Sqe::flags`]: the SATA command is queued by the device (NCQ).
    pub const NCQ: u16 = 1 << 3;

    const DIRECTION: u16 = 0b11;

    /// Returns the flags of a command with a direct buffer and without NCQ.
    pub const fn new(direction: Direction) -> Self {
        Self(direction as u16)
    }

    /// Returns the flags of the value, `None` when it has a bit the protocol does not define.
    pub const fn from_raw(raw: u16) -> Option<Self> {
        if raw & !(Self::DIRECTION | Self::SGL_INDIRECT | Self::NCQ) == 0 { Some(Self(raw)) } else { None }
    }

    /// Returns the value of the field.
    pub const fn raw(self) -> u16 {
        self.0
    }

    /// Returns the direction of the data.
    pub const fn direction(self) -> Direction {
        match self.0 & Self::DIRECTION {
            0 => Direction::None,
            1 => Direction::ToDevice,
            2 => Direction::FromDevice,
            _ => Direction::Bidirectional,
        }
    }

    /// Returns whether the data is described by a list.
    pub const fn is_sgl_indirect(self) -> bool {
        self.0 & Self::SGL_INDIRECT != 0
    }

    /// Returns whether the command is queued by the device.
    pub const fn is_ncq(self) -> bool {
        self.0 & Self::NCQ != 0
    }
}

wire_struct! {
    /// A command in the submission ring.
    #[repr(C, align(64))]
    pub struct Sqe [64] {
        /// The code of an [`Opcode`].
        0x00 => opcode: u16,
        /// The value of [`SqeFlags`].
        0x02 => flags: u16,
        /// The number the host knows the command by; the completion returns it.
        0x04 => tag: u32,
        /// The PHY or the device; 0 for a command to the controller itself.
        0x08 => target_id: u16,
        /// The number of entries of an indirect list, 0 for a direct buffer.
        0x0a => sgl_count: u16,
        /// The length of the data in bytes.
        0x0c => data_len: u32,
        /// The DMA address of the data or of the list.
        0x10 => sgl_addr: u64,
        /// The DMA address of the second buffer: the destination of `ECHO_DMA`, the sense data or the response FIS.
        0x18 => aux_addr: u64,
        /// The parameters of the command.
        0x20 => cmd: [u8; 32],
    }
}

wire_struct! {
    /// The parameters of `ECHO_DMA` in [`Sqe::cmd`].
    #[repr(C)]
    pub struct EchoParams [32] {
        /// The CRC-32 the calculation continues from; 0 gives the CRC-32 of the buffer itself.
        0x00 => seed: u32,
        /// Reserved, 0.
        0x04 => flags: u32,
        /// Reserved, 0.
        0x08 => reserved: [u8; 24],
    }
}

wire_struct! {
    /// An entry of a scatter-gather list, bit for bit the entry of the hardware list of the PM8011
    /// (`re/registers/pm8011-sas-phy.md`, section 7.8).
    #[repr(C)]
    pub struct SglEntry [16] {
        /// The low half of the DMA address.
        0x00 => addr_lo: u32,
        /// The high half of the DMA address.
        0x04 => addr_hi: u32,
        /// The length in bytes, 1 to [`SglEntry::MAX_LEN`].
        0x08 => len: u32,
        /// [`SglEntry::LAST`] or 0; the host does not use [`SglEntry::CHAIN`].
        0x0c => flags: u32,
    }
}

impl SglEntry {
    /// The highest length of an entry.
    pub const MAX_LEN: u32 = 0x00ff_ffff;
    /// The flag of the last entry of a list.
    pub const LAST: u32 = 1 << 30;
    /// The flag of an entry that points to the next segment. Only the firmware builds such entries.
    pub const CHAIN: u32 = 1 << 31;

    /// Returns the entry of a piece of data, `None` when the length is 0 or above [`SglEntry::MAX_LEN`].
    pub fn new(addr: u64, len: u32, last: bool) -> Option<Self> {
        if !(1..=Self::MAX_LEN).contains(&len) {
            return None;
        }
        let flags = if last { Self::LAST } else { 0 };
        Some(Self { addr_lo: addr as u32, addr_hi: (addr >> 32) as u32, len, flags })
    }
}

/// The result of a command, bits 15:1 of [`Cqe::status`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum StatusCode {
    /// The command succeeded.
    Ok = 0,
    /// The protocol has no such command.
    InvalidOpcode = 1,
    /// A field of the command is out of range or a reserved one is not 0.
    InvalidParam = 2,
    /// The DMA engine reported an error; [`Cqe::detail`] has its code.
    DmaError = 3,
    /// The command did not finish within the timeout of the configuration.
    Timeout = 4,
    /// The protocol has the command, this firmware does not: its capability is absent.
    Unsupported = 5,
    /// The device returned an error; [`Cqe::detail`] has its status.
    DeviceError = 6,
    /// The PHY has no link.
    LinkDown = 7,
    /// The controller or the device has no resources now.
    Busy = 8,
    /// The command was aborted by a task management function or a reset of the device.
    Aborted = 9,
}

impl StatusCode {
    /// Returns the result of the code, `None` for a code the protocol does not have.
    pub const fn from_raw(raw: u16) -> Option<Self> {
        match raw {
            0 => Some(Self::Ok),
            1 => Some(Self::InvalidOpcode),
            2 => Some(Self::InvalidParam),
            3 => Some(Self::DmaError),
            4 => Some(Self::Timeout),
            5 => Some(Self::Unsupported),
            6 => Some(Self::DeviceError),
            7 => Some(Self::LinkDown),
            8 => Some(Self::Busy),
            9 => Some(Self::Aborted),
            _ => None,
        }
    }
}

/// The phase of a completion, bit 0 of [`Cqe::status`]: it tells a new entry from one of the previous lap.
///
/// The host zeroes the ring, the first lap has [`PhaseBit::One`], and each lap flips the phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum PhaseBit {
    /// Even laps and the zeroed ring.
    Zero = 0,
    /// Odd laps, the first one among them.
    One = 1,
}

impl PhaseBit {
    /// Returns the phase of the next lap.
    pub const fn flip(self) -> Self {
        match self {
            Self::Zero => Self::One,
            Self::One => Self::Zero,
        }
    }
}

wire_struct! {
    /// A completion in the completion ring.
    #[repr(C, align(16))]
    pub struct Cqe [16] {
        /// The tag of the command.
        0x00 => tag: u32,
        /// How far the firmware has read the submission ring: the slots before it are free.
        0x04 => sq_head: u16,
        /// The [`PhaseBit`] in bit 0 and the [`StatusCode`] in bits 15:1.
        0x06 => status: u16,
        /// The number of bytes that were not transferred; for `ECHO_DMA` and `LOAD_WCS`, the CRC-32 of the data.
        0x08 => residual: u32,
        /// The status of the device, the code of the hardware error or an [`AsyncEventDetail`].
        0x0c => detail: u32,
    }
}

impl Cqe {
    /// Returns the value of [`Cqe::status`].
    pub const fn encode_status(code: StatusCode, phase: PhaseBit) -> u16 {
        ((code as u16) << 1) | phase as u16
    }

    /// Returns the phase of the entry.
    pub const fn phase(&self) -> PhaseBit {
        if self.status & 1 == 0 { PhaseBit::Zero } else { PhaseBit::One }
    }

    /// Returns the result, `None` for a code the protocol does not have.
    pub const fn code(&self) -> Option<StatusCode> {
        StatusCode::from_raw(self.status >> 1)
    }
}

/// What has happened, [`Cqe::detail`] of a completed [`Opcode::AsyncEvent`]. Bits 31:24 are 0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AsyncEventDetail {
    /// The PHYs it has happened at, a bit for each; bits 15:0.
    pub phy_mask: u16,
    /// [`AsyncEventDetail::EVENT_PHY_CHANGE`] and [`AsyncEventDetail::EVENT_BROADCAST`]; bits 23:16.
    pub event_flags: u8,
}

impl AsyncEventDetail {
    /// The bit of [`AsyncEventDetail::event_flags`]: `link_state` or `itct_handle` of the PHYs has changed.
    pub const EVENT_PHY_CHANGE: u8 = 1 << 0;
    /// The bit of [`AsyncEventDetail::event_flags`]: an expander behind the PHYs has sent BROADCAST.
    pub const EVENT_BROADCAST: u8 = 1 << 1;

    /// Returns the value of [`Cqe::detail`].
    pub const fn to_raw(self) -> u32 {
        self.phy_mask as u32 | ((self.event_flags as u32) << 16)
    }

    /// Splits the value of [`Cqe::detail`].
    pub const fn from_raw(raw: u32) -> Self {
        Self { phy_mask: raw as u16, event_flags: (raw >> 16) as u8 }
    }
}

/// The depth of a ring: a power of two from [`MIN_QUEUE_DEPTH`] to [`MAX_QUEUE_DEPTH`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueDepth(u16);

impl QueueDepth {
    /// Returns the depth, `None` when the value is not allowed.
    pub fn new(depth: u16) -> Option<Self> {
        if depth.is_power_of_two() && (MIN_QUEUE_DEPTH..=MAX_QUEUE_DEPTH).contains(&depth) {
            Some(Self(depth))
        } else {
            None
        }
    }

    /// Returns the number of slots.
    pub const fn get(self) -> u16 {
        self.0
    }

    /// Returns the number of slots from `from` on to `to`.
    const fn distance(self, from: u16, to: u16) -> u16 {
        to.wrapping_sub(from) & (self.0 - 1)
    }

    /// Returns the slot after `index`.
    const fn after(self, index: u16) -> u16 {
        index.wrapping_add(1) & (self.0 - 1)
    }
}

/// Why an index received from the other side is refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RingError {
    /// The index is not below the depth of the ring.
    OutOfRange,
    /// The new head is past the tail: the other side claims to have read what was not written.
    HeadPastTail,
}

impl fmt::Display for RingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::OutOfRange => "the index is not below the depth of the ring",
            Self::HeadPastTail => "the new head is past the tail of the ring",
        })
    }
}

impl core::error::Error for RingError {}

/// The indices of a submission ring. One slot always stays free: equal indices mean an empty ring.
///
/// The host calls [`RingState::push`] and [`RingState::set_head`], the firmware [`RingState::set_tail`] and
/// [`RingState::pop`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RingState {
    depth: QueueDepth,
    head: u16,
    tail: u16,
}

impl RingState {
    /// Returns an empty ring.
    pub const fn new(depth: QueueDepth) -> Self {
        Self { depth, head: 0, tail: 0 }
    }

    /// Returns the slot to read next.
    pub const fn head(&self) -> u16 {
        self.head
    }

    /// Returns the slot to write next.
    pub const fn tail(&self) -> u16 {
        self.tail
    }

    /// Returns the number of written slots that are not read.
    pub const fn len(&self) -> u16 {
        self.depth.distance(self.head, self.tail)
    }

    /// Returns whether there is nothing to read.
    pub const fn is_empty(&self) -> bool {
        self.head == self.tail
    }

    /// Returns whether there is no slot to write.
    pub const fn is_full(&self) -> bool {
        self.depth.after(self.tail) == self.head
    }

    /// Takes the slot to write, `None` when the ring is full.
    pub const fn push(&mut self) -> Option<u16> {
        if self.is_full() {
            return None;
        }
        let slot = self.tail;
        self.tail = self.depth.after(slot);
        Some(slot)
    }

    /// Takes the slot to read, `None` when the ring is empty.
    pub const fn pop(&mut self) -> Option<u16> {
        if self.is_empty() {
            return None;
        }
        let slot = self.head;
        self.head = self.depth.after(slot);
        Some(slot)
    }

    /// Accepts the tail of a doorbell word.
    ///
    /// # Errors
    ///
    /// [`RingError::OutOfRange`]; the ring does not change.
    pub const fn set_tail(&mut self, tail: u16) -> Result<(), RingError> {
        if tail >= self.depth.get() {
            return Err(RingError::OutOfRange);
        }
        self.tail = tail;
        Ok(())
    }

    /// Accepts the head of a completion.
    ///
    /// # Errors
    ///
    /// [`RingError`]; the ring does not change.
    pub const fn set_head(&mut self, head: u16) -> Result<(), RingError> {
        if head >= self.depth.get() {
            return Err(RingError::OutOfRange);
        }
        if self.depth.distance(self.head, head) > self.len() {
            return Err(RingError::HeadPastTail);
        }
        self.head = head;
        Ok(())
    }
}

/// The place in a completion ring: where the firmware writes next, or where the host expects the next entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CqCursor {
    depth: QueueDepth,
    index: u16,
    phase: PhaseBit,
}

impl CqCursor {
    /// Returns the start of the first lap.
    pub const fn new(depth: QueueDepth) -> Self {
        Self { depth, index: 0, phase: PhaseBit::One }
    }

    /// Returns the slot.
    pub const fn index(&self) -> u16 {
        self.index
    }

    /// Returns the phase of a new entry in the slot.
    pub const fn phase(&self) -> PhaseBit {
        self.phase
    }

    /// Moves to the next slot; the wrap to slot 0 flips the phase.
    pub const fn advance(&mut self) {
        self.index = self.depth.after(self.index);
        if self.index == 0 {
            self.phase = self.phase.flip();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        AsyncEventDetail, CqCursor, Cqe, Direction, EchoParams, Opcode, PhaseBit, QueueDepth, RingError, RingState,
        SglEntry, Sqe, SqeFlags, StatusCode,
    };
    use crate::wire::image;

    fn ring() -> RingState {
        RingState::new(QueueDepth::new(16).unwrap())
    }

    // The images of this module and of `cfg` are the same as in driver/linux/tests/test_proto_abi.c.
    #[test]
    fn a_command_has_its_image() {
        let mut cmd = [0; 32];
        cmd[31] = 0x5a;
        let sqe = Sqe {
            opcode: Opcode::EchoDma as u16,
            flags: SqeFlags::new(Direction::Bidirectional).raw(),
            tag: 0x0102_0304,
            target_id: 0x0506,
            sgl_count: 0x0708,
            data_len: 0x1000,
            sgl_addr: 0x1122_3344_5566_7788,
            aux_addr: 0x99aa_bbcc_ddee_ff00,
            cmd,
        };
        let raw = image(&[
            (0x00, &[0x03, 0x00, 0x03, 0x00, 0x04, 0x03, 0x02, 0x01]),
            (0x08, &[0x06, 0x05, 0x08, 0x07, 0x00, 0x10, 0x00, 0x00]),
            (0x10, &[0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11]),
            (0x18, &[0x00, 0xff, 0xee, 0xdd, 0xcc, 0xbb, 0xaa, 0x99]),
            (0x3f, &[0x5a]),
        ]);
        assert_eq!((sqe.to_bytes(), Sqe::from_bytes(&raw)), (raw, sqe));
    }

    #[test]
    fn the_echo_parameters_have_their_image() {
        let params = EchoParams { seed: 0x0d0e_0f10, flags: 0x0102_0304, reserved: [0; 24] };
        let raw = image(&[(0x00, &[0x10, 0x0f, 0x0e, 0x0d, 0x04, 0x03, 0x02, 0x01])]);
        assert_eq!((params.to_bytes(), EchoParams::from_bytes(&raw)), (raw, params));
    }

    #[test]
    fn a_completion_has_its_image() {
        let status = Cqe::encode_status(StatusCode::Aborted, PhaseBit::One);
        let cqe = Cqe { tag: 0x0102_0304, sq_head: 0x0506, status, residual: 0xcbf4_3926, detail: 0x0708_090a };
        let raw = image(&[
            (0x00, &[0x04, 0x03, 0x02, 0x01, 0x06, 0x05, 0x13, 0x00]),
            (0x08, &[0x26, 0x39, 0xf4, 0xcb, 0x0a, 0x09, 0x08, 0x07]),
        ]);
        assert_eq!((cqe.to_bytes(), Cqe::from_bytes(&raw)), (raw, cqe));
    }

    #[test]
    fn a_list_entry_has_the_image_of_the_hardware_list() {
        let entry = SglEntry::new(0x1122_3344_5566_7788, SglEntry::MAX_LEN, true).unwrap();
        let raw = image(&[
            (0x00, &[0x88, 0x77, 0x66, 0x55, 0x44, 0x33, 0x22, 0x11]),
            (0x08, &[0xff, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x40]),
        ]);
        assert_eq!((entry.to_bytes(), SglEntry::from_bytes(&raw)), (raw, entry));
    }

    #[test]
    fn a_list_entry_is_neither_empty_nor_longer_than_24_bits() {
        assert_eq!(SglEntry::new(0, 1, false), Some(SglEntry { addr_lo: 0, addr_hi: 0, len: 1, flags: 0 }));
        assert_eq!(SglEntry::new(0, 0, false), None);
        assert_eq!(SglEntry::new(0, 0x0100_0000, false), None);
    }

    #[test]
    fn each_code_of_a_command_is_known_and_no_other() {
        let known = (0..=u16::MAX).filter(|raw| Opcode::from_raw(*raw).is_some_and(|opcode| opcode as u16 == *raw));
        assert!(known.eq([1, 2, 3, 4, 5, 0x10, 0x11, 0x12, 0x13, 0x20, 0x21, 0x22, 0x23, 0x30, 0x31, 0x32, 0x33]));
        assert_eq!((0..=u16::MAX).filter(|raw| Opcode::from_raw(*raw).is_some()).count(), 17);
    }

    #[test]
    fn the_detail_of_an_event_has_the_phys_below_the_flags() {
        let change = AsyncEventDetail { phy_mask: 0x8001, event_flags: AsyncEventDetail::EVENT_PHY_CHANGE };
        assert_eq!((change.to_raw(), AsyncEventDetail::from_raw(0xff01_8001)), (0x0001_8001, change));
        let broadcast = AsyncEventDetail { phy_mask: 0x0004, event_flags: AsyncEventDetail::EVENT_BROADCAST };
        assert_eq!((broadcast.to_raw(), AsyncEventDetail::from_raw(0x0002_0004)), (0x0002_0004, broadcast));
    }

    #[test]
    fn the_status_keeps_the_code_and_the_phase_apart() {
        for raw in 0..10 {
            let code = StatusCode::from_raw(raw).unwrap();
            for phase in [PhaseBit::Zero, PhaseBit::One] {
                let cqe = Cqe { status: Cqe::encode_status(code, phase), ..Cqe::zeroed() };
                assert_eq!((cqe.status, cqe.code(), cqe.phase()), (raw * 2 + phase as u16, Some(code), phase));
            }
        }
        for status in [20, 0xffff] {
            assert_eq!(Cqe { status, ..Cqe::zeroed() }.code(), None, "{status}");
        }
    }

    #[test]
    fn the_flags_of_a_command_refuse_an_undefined_bit() {
        let flags = SqeFlags::from_raw(0b1110).unwrap();
        assert_eq!((flags.direction(), flags.is_sgl_indirect(), flags.is_ncq()), (Direction::FromDevice, true, true));
        let flags = SqeFlags::from_raw(0b0001).unwrap();
        assert_eq!((flags.direction(), flags.is_sgl_indirect(), flags.is_ncq()), (Direction::ToDevice, false, false));
        assert_eq!(SqeFlags::from_raw(0b1_0000), None);
    }

    #[test]
    fn a_depth_is_a_power_of_two_within_the_limits() {
        for depth in [16, 32, 1024] {
            assert_eq!(QueueDepth::new(depth).map(QueueDepth::get), Some(depth));
        }
        for depth in [0, 1, 8, 17, 1023, 2048, 0xffff] {
            assert_eq!(QueueDepth::new(depth), None, "{depth}");
        }
    }

    #[test]
    fn a_ring_holds_one_command_less_than_its_depth() {
        let mut ring = ring();
        assert_eq!((ring.is_empty(), ring.is_full(), ring.pop()), (true, false, None));
        for slot in 0..15 {
            assert_eq!(ring.push(), Some(slot));
        }
        assert_eq!((ring.is_empty(), ring.is_full(), ring.len(), ring.push()), (false, true, 15, None));
    }

    #[test]
    fn the_indices_of_a_ring_wrap() {
        let mut ring = ring();
        for lap in 0..40 {
            assert_eq!((ring.push(), ring.push()), (Some(lap * 2 % 16), Some((lap * 2 + 1) % 16)));
            assert_eq!(ring.len(), 2);
            assert_eq!((ring.pop(), ring.pop()), (Some(lap * 2 % 16), Some((lap * 2 + 1) % 16)));
        }
        assert!(ring.is_empty());
    }

    #[test]
    fn a_tail_of_a_doorbell_covers_every_command_up_to_it() {
        let mut ring = ring();
        ring.set_tail(3).unwrap();
        assert_eq!([ring.pop(), ring.pop(), ring.pop(), ring.pop()], [Some(0), Some(1), Some(2), None]);
        assert_eq!(ring.set_tail(16), Err(RingError::OutOfRange));
        assert_eq!((ring.head(), ring.tail()), (3, 3));
    }

    #[test]
    fn a_head_of_a_completion_frees_only_what_was_written() {
        let mut ring = ring();
        ring.set_tail(14).unwrap();
        ring.set_head(14).unwrap();
        for _ in 0..4 {
            ring.push().unwrap();
        }
        assert_eq!((ring.head(), ring.tail()), (14, 2));
        let refused = [(16, RingError::OutOfRange), (3, RingError::HeadPastTail), (13, RingError::HeadPastTail)];
        for (head, error) in refused {
            assert_eq!(ring.set_head(head), Err(error), "{head}");
        }
        assert_eq!((ring.set_head(1), ring.len()), (Ok(()), 1));
        assert_eq!((ring.set_head(2), ring.is_empty()), (Ok(()), true));
    }

    #[test]
    fn the_phase_flips_on_each_lap_of_the_completion_ring() {
        let mut cursor = CqCursor::new(QueueDepth::new(16).unwrap());
        for phase in [PhaseBit::One, PhaseBit::Zero, PhaseBit::One] {
            for index in 0..16 {
                assert_eq!((cursor.index(), cursor.phase()), (index, phase));
                cursor.advance();
            }
        }
    }
}
