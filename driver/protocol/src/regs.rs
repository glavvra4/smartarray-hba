//! The registers of BAR0 and the values the two sides exchange through them.
//!
//! The offsets are properties of the PM8011 (`re/registers/pm8011-pcie-dma.md`, section 1.1); the values are of this
//! protocol.

use crate::MAX_QUEUES;

/// The offset of the inbound doorbell: the host sets bits, the firmware clears them.
pub const INBOUND_DOORBELL: u32 = 0x20;
/// The offset of the mask of outbound interrupts, [`INTR_UNMASK`] or [`INTR_MASK`].
pub const OUTBOUND_INTR_MASK: u32 = 0x34;
/// The offset of the inbound post queue: a write puts a [`DoorbellWord`] into the hardware queue 9 of the GSM.
pub const INBOUND_POST_Q: u32 = 0x40;
/// The offset of the outbound doorbell status, the source of INTx.
pub const OUTDB_STATUS: u32 = 0x9c;
/// The offset that clears the outbound doorbell by a write of [`OUTDB_PENDING`].
pub const OUTDB_CLEAR: u32 = 0xa0;
/// The offset of the scratchpad with the [`FwState`].
pub const SCRATCHPAD: u32 = 0xb0;
/// The offset of the register whose low 16 bits are the config-space offset of the BAR with the `CfgTable`.
pub const CTCFG_OFFSET: u32 = 0xb4;
/// The offset of the register with the offset of the `CfgTable` in its BAR.
pub const CTMEM_OFFSET: u32 = 0xb8;

/// The length of the register block; the `CfgTable` lies above it.
pub const REGS_SIZE: u32 = 0x250;
/// The bits of [`CTCFG_OFFSET`] that have the offset.
pub const CTCFG_MASK: u32 = 0xffff;
/// The only value of [`CTCFG_OFFSET`] in this protocol: BAR0.
pub const CTCFG_BAR0: u32 = 0x10;
/// The alignment of the `CfgTable` in BAR0.
pub const CFG_TABLE_ALIGN: u32 = 0x1000;

/// The bit of [`INBOUND_DOORBELL`] that asks the firmware to apply the host half of the `CfgTable`.
pub const DB_CFG_COMMIT: u32 = 0x01;
/// The bit of [`INBOUND_DOORBELL`] that asks the firmware to stop the queues and to return to [`FwState::Ready`].
pub const DB_SOFT_RESET: u32 = 0x04;
/// The bit of [`INBOUND_DOORBELL`] that asks the firmware to select the bank of
/// [`crate::cfg::CfgTable::emergency_bank`] for the next start. It works in every state and without DMA.
pub const DB_EMERGENCY_SWITCH_BANK: u32 = 0x08;

/// The value of [`OUTBOUND_INTR_MASK`] that lets interrupts through.
pub const INTR_UNMASK: u32 = 0x00;
/// The value of [`OUTBOUND_INTR_MASK`] that stops interrupts.
pub const INTR_MASK: u32 = 0x05;
/// The bit of [`OUTDB_STATUS`] of a pending completion interrupt.
pub const OUTDB_PENDING: u32 = 0x01;

/// What the hardware queue 9 returns when it is empty; it is never a [`DoorbellWord`].
pub const POST_Q_EMPTY: u32 = 0xffff_ffff;

/// The state of the firmware in [`SCRATCHPAD`].
///
/// `0xffff_0000`, the readiness of the stock firmware, is not among the values: `hpsa` must not take this firmware for
/// the stock one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwState {
    /// The boot or the POST failed at the stage, `0x009f_00xx`.
    BootFault9f(u8),
    /// The boot or the POST failed at the stage, `0x00c0_00xx`.
    BootFaultC0(u8),
    /// The firmware runs, the `CfgTable` is not valid yet.
    Booting,
    /// The `CfgTable` is valid, the queues are stopped.
    Ready,
    /// The queues work.
    Running,
    /// The firmware stopped with the error code; only [`DB_SOFT_RESET`] or a reset of the bus leaves the state.
    /// [`DB_EMERGENCY_SWITCH_BANK`] works in it and does not leave it.
    Fault(u8),
}

impl FwState {
    /// Returns the value of the register.
    pub const fn to_raw(self) -> u32 {
        u32::from_be_bytes(match self {
            Self::BootFault9f(stage) => [0x00, 0x9f, 0x00, stage],
            Self::BootFaultC0(stage) => [0x00, 0xc0, 0x00, stage],
            Self::Booting => [0x50, 0x4d, 0x00, 0x01],
            Self::Ready => [0x50, 0x4d, 0x00, 0x02],
            Self::Running => [0x50, 0x4d, 0x00, 0x03],
            Self::Fault(code) => [0x50, 0x4d, 0xe0, code],
        })
    }

    /// Returns the state of the value, `None` for a value that is not of this protocol.
    pub const fn from_raw(raw: u32) -> Option<Self> {
        match raw.to_be_bytes() {
            [0x00, 0x9f, 0x00, stage] => Some(Self::BootFault9f(stage)),
            [0x00, 0xc0, 0x00, stage] => Some(Self::BootFaultC0(stage)),
            [0x50, 0x4d, 0x00, 0x01] => Some(Self::Booting),
            [0x50, 0x4d, 0x00, 0x02] => Some(Self::Ready),
            [0x50, 0x4d, 0x00, 0x03] => Some(Self::Running),
            [0x50, 0x4d, 0xe0, code] => Some(Self::Fault(code)),
            _ => None,
        }
    }
}

/// The word of [`INBOUND_POST_Q`]: the queue `queue_id` has a new tail `sq_tail`.
///
/// The queue is below [`MAX_QUEUES`] and the tail is not `0xffff`, so the word is never [`POST_Q_EMPTY`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DoorbellWord {
    queue_id: u16,
    sq_tail: u16,
}

impl DoorbellWord {
    /// Returns the word, `None` when the queue or the tail is out of range.
    pub const fn encode(queue_id: u16, sq_tail: u16) -> Option<Self> {
        if queue_id < MAX_QUEUES && sq_tail != u16::MAX { Some(Self { queue_id, sq_tail }) } else { None }
    }

    /// Returns the word of a value read from the queue, `None` for [`POST_Q_EMPTY`] and other values out of range.
    pub const fn decode(raw: u32) -> Option<Self> {
        let [tail_low, tail_high, queue_low, queue_high] = raw.to_le_bytes();
        Self::encode(u16::from_le_bytes([queue_low, queue_high]), u16::from_le_bytes([tail_low, tail_high]))
    }

    /// Returns the value to write to the register.
    pub const fn raw(self) -> u32 {
        ((self.queue_id as u32) << 16) | self.sq_tail as u32
    }

    /// Returns the number of the queue.
    pub const fn queue_id(self) -> u16 {
        self.queue_id
    }

    /// Returns the new tail; whether it is below the depth of the queue is for the ring to check.
    pub const fn sq_tail(self) -> u16 {
        self.sq_tail
    }
}

#[cfg(test)]
mod tests {
    use super::{DoorbellWord, FwState, POST_Q_EMPTY};

    #[test]
    fn a_state_has_one_value_and_a_foreign_value_has_no_state() {
        for (raw, state) in [
            (0x009f_0012, FwState::BootFault9f(0x12)),
            (0x00c0_00ff, FwState::BootFaultC0(0xff)),
            (0x504d_0001, FwState::Booting),
            (0x504d_0002, FwState::Ready),
            (0x504d_0003, FwState::Running),
            (0x504d_e07f, FwState::Fault(0x7f)),
        ] {
            assert_eq!((state.to_raw(), FwState::from_raw(raw)), (raw, Some(state)));
        }
        for raw in [0, 0xffff_0000, 0xffff_ffff, 0x504d_0000, 0x504d_0004, 0x504d_e100, 0x009f_0100] {
            assert_eq!(FwState::from_raw(raw), None, "{raw:#010x}");
        }
    }

    #[test]
    fn a_doorbell_word_carries_the_queue_above_the_tail() {
        let word = DoorbellWord::encode(0x000a, 0x0123).unwrap();
        assert_eq!(word.raw(), 0x000a_0123);
        assert_eq!(DoorbellWord::decode(0x000a_0123), Some(word));
        assert_eq!((word.queue_id(), word.sq_tail()), (0x000a, 0x0123));
    }

    #[test]
    fn no_doorbell_word_is_the_mark_of_an_empty_queue() {
        assert_eq!(DoorbellWord::encode(15, 0xfffe).map(DoorbellWord::raw), Some(0x000f_fffe));
        for (queue_id, sq_tail) in [(15, 0xffff), (16, 0), (0xffff, 0xffff)] {
            assert_eq!(DoorbellWord::encode(queue_id, sq_tail), None, "{queue_id}, {sq_tail}");
        }
        for raw in [POST_Q_EMPTY, 0x0010_0000, 0x0000_ffff] {
            assert_eq!(DoorbellWord::decode(raw), None, "{raw:#010x}");
        }
    }
}
