//! The memory the DMA engine works with: static buffers in the DDR2 and the places in the shared SRAM.

// The buffers are a static that is handed out once.
#![allow(unsafe_code)]

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicBool, Ordering};

use pm8011_boot::handoff::SEEPROM_INITSTRING_SIZE;
use pm8011_proto::cfg::CfgTable;
use pm8011_proto::log::{DEFAULT_LOG_OFFSET, DEFAULT_LOG_SIZE};
use pm8011_proto::sas::MAX_PHYS;

use crate::command::{STAGING_SIZE, Staging};
use crate::sas::frame::NCQ_LOG_SIZE;
use crate::sas::sgl::{LIST_COUNT, LIST_SIZE};
use crate::sas::transport::SasMemory;

/// The alignment of a buffer the engine writes to: at least a line of the data cache, so that no other data shares one.
pub(super) const DMA_ALIGN: usize = 64;
/// The size of the buffer for data that is not aligned.
pub(super) const BOUNCE_SIZE: usize = 1024;
/// The size of the DDR buffer for indirect SMP request bodies (`SMP_MAX_REQUEST_LEN - 4`).
pub(super) const SMP_TX_BODY_SIZE: usize = 1024;
/// The number of words in the table of references to SG lists in the GSM: 64 entries of 8 bytes. Nothing uses it, but
/// the engine wants a base for each pool.
pub(super) const GSM_BST_WORDS: usize = 128;

/// The offset of the `CfgTable` in the GSM and in BAR0: the value `docs/protocol.md` recommends. The page is above the
/// registers and the start-up mailbox and below the vectors of the ILA.
pub(super) const GSM_CFG_TABLE: u32 = 0x1000;
/// The table of SG references in the GSM. This and the next offset are in what the stock firmware leaves free for this
/// core, `+0x50000..0x6e37f`.
pub(super) const GSM_BST: u32 = 0x5_0000;
/// The descriptors in the GSM.
pub(super) const GSM_DESCRIPTORS: u32 = 0x5_0400;
/// The table of the SAS devices in the GSM, 256 entries of 96 bytes. This and the next offset are in what the stock
/// firmware leaves to the core of the SAS stack, `+0x70000..0xfe37f`; the elements of [`crate::gsm_queues`] follow.
pub(super) const GSM_ITCT: u32 = 0x7_0000;
/// The IDENTIFY frames in the GSM, one of 32 bytes for each PHY.
pub(super) const GSM_IDENTIFY: u32 = 0x7_6000;

const _: () = assert!(GSM_IDENTIFY + 0x100 <= crate::gsm_queues::SAS_ELEMENTS);
// The log ring is between the table and the temporary vectors of the ILA at `+0x10180`.
const _: () = assert!(GSM_CFG_TABLE + CfgTable::SIZE as u32 <= DEFAULT_LOG_OFFSET);
const _: () = assert!(DEFAULT_LOG_OFFSET + DEFAULT_LOG_SIZE <= 0x1_0000);

const _: () = assert!(
    BOUNCE_SIZE.is_multiple_of(DMA_ALIGN)
        && STAGING_SIZE.is_multiple_of(DMA_ALIGN)
        && SMP_TX_BODY_SIZE.is_multiple_of(DMA_ALIGN)
);

/// A buffer that shares no cache line with other data.
#[repr(C, align(64))]
pub(super) struct Aligned<T>(pub(super) T);

const _: () = assert!(align_of::<Aligned<u8>>() == DMA_ALIGN);

/// The buffers in the DDR2: `.bss` of the payload is there.
pub(super) struct DmaMemory {
    pub(super) staging: Aligned<Staging>,
    pub(super) bounce: Aligned<[u8; BOUNCE_SIZE]>,
    /// The word that an interrupt copies to the MSI window.
    pub(super) msi_word: Aligned<u32>,
    pub(super) sas: SasBuffers,
}

/// The SG lists of the commands to the disks.
pub(super) struct ListTables {
    /// The table that turns the number of a list into its address (BST).
    pub(super) references: Aligned<[[u32; 2]; LIST_COUNT]>,
    pub(super) lists: Aligned<[[u32; LIST_SIZE / 4]; LIST_COUNT]>,
}

/// The logs of the errors of NCQ that the disks write, one for each PHY.
pub(super) type NcqLogs = Aligned<[[u8; NCQ_LOG_SIZE]; MAX_PHYS]>;

/// The memory that the SAS block works with.
pub(super) struct SasBuffers {
    pub(super) lists: ListTables,
    pub(super) logs: NcqLogs,
    pub(super) smp_tx: Aligned<[u8; SMP_TX_BODY_SIZE]>,
}

/// What the ILA has read from the SEEPROM of the board.
pub(super) type SeepromCopy = [u8; SEEPROM_INITSTRING_SIZE];

struct Shared<T>(UnsafeCell<T>);

// SAFETY: only `take` reaches the contents, and it gives them out once.
unsafe impl<T> Sync for Shared<T> {}

static MEMORY: Shared<DmaMemory> = Shared(UnsafeCell::new(DmaMemory {
    staging: Aligned([0; STAGING_SIZE]),
    bounce: Aligned([0; BOUNCE_SIZE]),
    msi_word: Aligned(0),
    sas: SasBuffers {
        lists: ListTables {
            references: Aligned([[0; 2]; LIST_COUNT]),
            lists: Aligned([[0; LIST_SIZE / 4]; LIST_COUNT]),
        },
        logs: Aligned([[0; NCQ_LOG_SIZE]; MAX_PHYS]),
        smp_tx: Aligned([0; SMP_TX_BODY_SIZE]),
    },
}));

/// The tables of the commands are apart from the DMA buffers; their empty state is all zero bytes, so they live in
/// `.bss` and do not take space in the flash slot.
static COMMANDS: Shared<SasMemory> = Shared(UnsafeCell::new(SasMemory::new()));

/// The copy of the SEEPROM outlives the reset of the GSM here. Only the CPU touches it, so it is apart from the DMA
/// buffers too.
static SEEPROM: Shared<SeepromCopy> = Shared(UnsafeCell::new([0; SEEPROM_INITSTRING_SIZE]));

/// Returns the buffers, the tables of the commands and the place for the copy of the SEEPROM to the first caller,
/// `None` to any other.
pub(super) fn take() -> Option<(&'static mut DmaMemory, &'static mut SasMemory, &'static mut SeepromCopy)> {
    static TAKEN: AtomicBool = AtomicBool::new(false);

    if TAKEN.swap(true, Ordering::Relaxed) {
        return None;
    }
    // SAFETY: the flag lets one call come here, so the references are the only ones.
    Some(unsafe { (&mut *MEMORY.0.get(), &mut *COMMANDS.0.get(), &mut *SEEPROM.0.get()) })
}
