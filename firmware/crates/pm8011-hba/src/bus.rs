//! The boundary between the protocol and the chip: what the engine asks of the hardware.
//!
//! The implementation for the PM8011 is in `hw`; the tests have one in memory. No method waits without a limit.

use core::fmt;
use core::mem::offset_of;

use pm8011_boot::line::LineBuf;
use pm8011_proto::cfg::CfgTable;

/// The offset of the half of the [`CfgTable`] that the host fills.
pub const HOST_HALF_OFFSET: usize = offset_of!(CfgTable, host_proto_major);
/// The size of the half of the [`CfgTable`] that the host fills.
pub const HOST_HALF_SIZE: usize = CfgTable::SIZE - HOST_HALF_OFFSET;

/// Why data did not get to or from the memory of the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmaError {
    /// The engine did not report the end of the transfer in time. It may still be running.
    Timeout,
    /// The engine reported an error; the value is its code of 9 bits.
    Engine(u16),
    /// The engine has no transfer of this length or between these memories.
    Invalid,
}

impl DmaError {
    /// Returns the value of the field `detail` of a completion: the code of the engine, bit 31 for a timeout or bit 30
    /// for a transfer the engine does not have.
    pub const fn detail(self) -> u32 {
        match self {
            Self::Timeout => 1 << 31,
            Self::Invalid => 1 << 30,
            Self::Engine(code) => code as u32,
        }
    }
}

impl DmaError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        match self {
            Self::Timeout => line.put_str("the DMA engine did not finish in time"),
            Self::Engine(code) => line.put_str("the DMA engine reported the error 0x").put_hex_u16(*code),
            Self::Invalid => line.put_str("the DMA engine has no such transfer"),
        };
    }
}

impl fmt::Display for DmaError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for DmaError {}

/// A buffer on the stack that starts at a cache line, so the DMA engine writes to it without a copy.
#[repr(C, align(64))]
pub struct AlignedBuf<const N: usize>(pub [u8; N]);

// The alignment is the one that a transfer without a copy needs: whole lines of the data cache.
const _: () = assert!(align_of::<AlignedBuf<64>>() == 64 && size_of::<AlignedBuf<64>>() == 64);

/// Transfers between the memory of the controller and that of the host. Each returns after it has ended.
pub trait DmaEngine {
    /// Fills `dst` from the memory of the host.
    ///
    /// # Errors
    ///
    /// [`DmaError`]; the contents of `dst` are not defined then.
    fn dma_read_host(&mut self, host_addr: u64, dst: &mut [u8]) -> Result<(), DmaError>;

    /// Writes `src` to the memory of the host.
    ///
    /// # Errors
    ///
    /// [`DmaError`]; a part of the data may have been written.
    fn dma_write_host(&mut self, host_addr: u64, src: &[u8]) -> Result<(), DmaError>;

    /// Makes sure that no transfer runs, even one that was given up after its time was over.
    ///
    /// # Errors
    ///
    /// [`DmaError`] when the engine does not stop: the memory of the host is still in danger.
    fn quiesce(&mut self) -> Result<(), DmaError>;
}

/// A field of the [`CfgTable`] that changes while the firmware runs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TableWord {
    /// [`CfgTable::heartbeat`].
    Heartbeat,
    /// [`CfgTable::active_state`].
    ActiveState,
    /// [`CfgTable::last_error`].
    LastError,
    /// The low half of [`CfgTable::capabilities`].
    CapabilitiesLo,
    /// The high half of [`CfgTable::capabilities`].
    CapabilitiesHi,
}

impl TableWord {
    /// Returns the offset in the table.
    pub const fn offset(self) -> usize {
        match self {
            Self::Heartbeat => offset_of!(CfgTable, heartbeat),
            Self::ActiveState => offset_of!(CfgTable, active_state),
            Self::LastError => offset_of!(CfgTable, last_error),
            Self::CapabilitiesLo => offset_of!(CfgTable, capabilities),
            Self::CapabilitiesHi => offset_of!(CfgTable, capabilities) + 4,
        }
    }
}

/// The registers and the shared memory that the host sees, and the clock.
pub trait HostBus: DmaEngine {
    /// Writes the whole table, then tells the host where it is and opens the port of the doorbell words.
    fn publish_table(&mut self, table: &CfgTable);

    /// Writes a word of the published table.
    fn write_table_word(&mut self, word: TableWord, value: u32);

    /// Reads the half of the published table that the host fills.
    fn read_host_half(&mut self) -> [u8; HOST_HALF_SIZE];

    /// Writes the register `SCRATCHPAD` of the host.
    fn write_scratchpad(&mut self, value: u32);

    /// Reads the bits of `INBOUND_DOORBELL` that the host has set.
    fn read_doorbell(&mut self) -> u32;

    /// Clears bits of `INBOUND_DOORBELL`.
    fn clear_doorbell(&mut self, bits: u32);

    /// Takes the next word that the host wrote to `INBOUND_POST_Q`, or `None` when there is none.
    fn pop_doorbell(&mut self) -> Option<u32>;

    /// Sends an interrupt vector to the host, by MSI-X, MSI or INTx, whichever the host has enabled.
    ///
    /// # Errors
    ///
    /// [`DmaError`]: the request goes through the DMA engine.
    fn raise_irq(&mut self, vector: u16) -> Result<(), DmaError>;

    /// Returns the milliseconds since some moment; the value does not go back.
    fn now_ms(&mut self) -> u64;

    /// Writes a line to the log that the host reads. A bus without a log drops it.
    fn log_event(&mut self, _line: &mut LineBuf) {}
}
