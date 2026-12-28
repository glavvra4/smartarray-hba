//! The [`HostBus`] of the PM8011: the registers of the PCIe wrapper, the table in the GSM and the queue 9.

use core::fmt;

use pm8011_boot::arch::mips;
use pm8011_boot::stopwatch::{COUNT_HZ, Stopwatch};
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::pcie::{MSI_ENABLED, MSIX_ENABLED, QUEUE_EMPTY, QueueFrame, QueueId, QueueOp};
use pm8011_pac::periph;
use pm8011_proto::cfg::CfgTable;

use super::bdma::Bdma;
use super::memory::GSM_CFG_TABLE;
use super::{log, pcie};
use crate::bus::{DmaEngine, DmaError, HOST_HALF_OFFSET, HOST_HALF_SIZE, HostBus, TableWord};

/// The ticks of `CP0 Count` in a millisecond.
const TICKS_PER_MS: u64 = COUNT_HZ as u64 / 1000;
/// The number of words in the table.
const TABLE_WORDS: usize = CfgTable::SIZE / 4;

/// The hardware behind the engine.
pub(super) struct PmBus {
    bdma: Bdma,
    clock: Stopwatch,
}

impl PmBus {
    pub(super) fn new(bdma: Bdma) -> Self {
        Self { bdma, clock: Stopwatch::start(mips::read_count()) }
    }
}

/// Returns the table in the GSM. The CPU sees it uncached, and the host uses words of 32 bits as well.
fn table() -> &'static [ReadWrite<u32>; TABLE_WORDS] {
    periph::gsm_words::<GSM_CFG_TABLE, TABLE_WORDS>()
}

impl DmaEngine for PmBus {
    fn dma_read_host(&mut self, host_addr: u64, dst: &mut [u8]) -> Result<(), DmaError> {
        self.bdma.dma_read_host(host_addr, dst)
    }

    fn dma_write_host(&mut self, host_addr: u64, src: &[u8]) -> Result<(), DmaError> {
        self.bdma.dma_write_host(host_addr, src)
    }

    fn quiesce(&mut self) -> Result<(), DmaError> {
        self.bdma.quiesce()
    }
}

impl HostBus for PmBus {
    fn publish_table(&mut self, contents: &CfgTable) {
        for (cell, word) in table().iter().zip(contents.to_bytes().as_chunks::<4>().0) {
            cell.write(u32::from_le_bytes(*word));
        }
        mips::sync();
        pcie::open_ports();
    }

    fn write_table_word(&mut self, word: TableWord, value: u32) {
        table()[word.offset() / 4].write(value);
        mips::sync();
    }

    fn read_host_half(&mut self) -> [u8; HOST_HALF_SIZE] {
        let mut half = [0; HOST_HALF_SIZE];
        for (word, cell) in half.as_chunks_mut::<4>().0.iter_mut().zip(&table()[HOST_HALF_OFFSET / 4..]) {
            *word = cell.read().to_le_bytes();
        }
        half
    }

    fn write_scratchpad(&mut self, value: u32) {
        periph::pcie_wrapper().scratchpad.write(value);
    }

    fn read_doorbell(&mut self) -> u32 {
        periph::pcie_wrapper().doorbell_pending.read()
    }

    fn clear_doorbell(&mut self, bits: u32) {
        // What the host waits for has to be visible before the bit goes away.
        mips::sync();
        periph::pcie_wrapper().doorbell_pending.write(bits);
    }

    fn pop_doorbell(&mut self) -> Option<u32> {
        let frame = QueueFrame::read_8_bytes(QueueId::HOST, QueueOp::Post);
        let port = periph::gsm_queue(QueueId::HOST, QueueOp::Post);
        periph::queue_frame().write(frame.begin);
        let word = port.read();
        // The high half of the element: the host writes 32 bits, so it means nothing, but it has to be taken.
        port.read();
        periph::queue_frame().write(frame.end);
        (word != QUEUE_EMPTY).then_some(word)
    }

    fn raise_irq(&mut self, vector: u16) -> Result<(), DmaError> {
        let dbi = periph::pcie_dbi();
        let has_msix = dbi.msix_capability.read() & MSIX_ENABLED != 0;
        let has_msi = dbi.msi_capability.read() & MSI_ENABLED != 0;
        // AAP1 sets the mask before each interrupt: the host may have changed the mode.
        let mask = if has_msix || has_msi { u32::MAX } else { 0 };
        periph::pcie_wrapper().outbound_doorbell_mask.write(mask);
        self.bdma.send_interrupt(vector)
    }

    fn now_ms(&mut self) -> u64 {
        self.clock.advance(mips::read_count()) / TICKS_PER_MS
    }

    fn log_event(&mut self, line: fmt::Arguments<'_>) {
        log::event(line);
    }
}
