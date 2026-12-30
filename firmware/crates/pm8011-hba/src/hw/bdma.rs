//! The BDMA engine: its setup and one transfer at a time, with a limit on every wait.
//!
//! The setup is the one of AAP1 (`re/registers/pm8011-pcie-dma.md`, 4.2). Unlike it, the descriptors do not come from
//! the free lists of the queues: they are our own words in the GSM, so nobody has to fill the lists. The queues
//! themselves have to be set up already, see [`super::gsm`]; [`Bdma::self_test`] tells whether they work.
//!
//! The memory in the DDR2 is cached. Before a transfer the lines of the buffer are written back and dropped, and after
//! a read from the host they are dropped once more.

// The cache lines of a buffer are dropped without a write-back.
#![allow(unsafe_code)]

use pm8011_boot::arch::mips;
use pm8011_boot::time;
use pm8011_pac::pcie::{
    BDMA_BUSY, BDMA_CONFIG_INTERRUPTS, BDMA_CONTROL_HOLD, BDMA_CONTROL_MODE, BDMA_CONTROL_MODE_MASK,
    BDMA_CONTROL_RESET, BDMA_GROUP_ENABLE, BDMA_SETUP_038, BDMA_SETUP_038_START, BDMA_STATUS3_ENABLE, QUEUE_EMPTY,
    QueueId, QueueOp,
};
use pm8011_pac::{addr, periph};

use super::memory::{Aligned, BOUNCE_SIZE, DMA_ALIGN, GSM_BST, GSM_BST_WORDS, GSM_DESCRIPTORS, ListTables};
use crate::bdma_desc::{
    BdmaDescriptor, Completion, Endpoint, MAX_DESCRIPTOR_BYTES, descriptor_index, fifo_words, group_masks, queue_for,
};
use crate::bus::{DmaEngine, DmaError};

/// The time limit of a descriptor: 1 MiB takes less than 5 ms on the slowest link the board has been seen with.
const TRANSFER_TIMEOUT_US: u32 = 100_000;
/// The time limit for the engine to become idle before a reset.
const STOP_TIMEOUT_US: u32 = 100_000;
/// The number of words in a descriptor.
const DESCRIPTOR_WORDS: usize = 8;
/// The number of descriptors. They are used in turn, so a late completion of a transfer that was given up is not taken
/// for the one of the next transfer.
const DESCRIPTORS: usize = 16;
/// The number of words of all descriptors.
const ALL_DESCRIPTOR_WORDS: usize = DESCRIPTORS * DESCRIPTOR_WORDS;
/// The queues whose completions this program takes.
const QUEUES: [QueueId; 3] = [QueueId::BDMA_DDR_TO_HOST, QueueId::BDMA_HOST_TO_DDR, QueueId::BDMA_DDR_TO_DDR];
/// The most old completions a reset takes out of a queue.
const MAX_OLD_COMPLETIONS: u32 = 4096;

/// The engine and the buffers it needs.
pub(super) struct Bdma {
    bounce: &'static mut Aligned<[u8; BOUNCE_SIZE]>,
    msi_word: u32,
    bst: u32,
    next_descriptor: usize,
    /// The engine is not set up, or a transfer that was given up may still be running.
    stalled: bool,
}

impl Bdma {
    /// Prepares the buffers. [`DmaEngine::quiesce`] sets the engine up, and every transfer before it fails.
    ///
    /// The engine gets the address of the references to the lists; the SAS block fills them later.
    pub(super) fn new(
        bounce: &'static mut Aligned<[u8; BOUNCE_SIZE]>,
        msi_word: &'static mut Aligned<u32>,
        tables: &ListTables,
    ) -> Self {
        // Volatile: no code reads the word, only the engine does.
        // SAFETY: the pointer comes from a live reference.
        unsafe { (&raw mut msi_word.0).write_volatile(1) };
        let references = &tables.references.0;
        let (msi_word, bst) = ((&raw mut msi_word.0) as usize as u32, references.as_ptr() as usize as u32);
        mips::dcache_writeback_invalidate_range(msi_word, size_of::<u32>() as u32);
        mips::dcache_writeback_invalidate_range(bst, size_of_val(references) as u32);
        for word in periph::gsm_words::<GSM_BST, GSM_BST_WORDS>() {
            word.write(0);
        }
        Self { bounce, msi_word, bst, next_descriptor: 0, stalled: true }
    }

    /// Copies a pattern from one half of a buffer in the DDR2 to the other: it works without a host.
    ///
    /// # Errors
    ///
    /// The error of the transfer, or [`DmaError::Invalid`] when the data did not arrive.
    pub(super) fn self_test(&mut self) -> Result<(), DmaError> {
        const HALF: usize = BOUNCE_SIZE / 2;

        let (source, destination) = self.bounce.0.split_at_mut(HALF);
        for (index, byte) in source.iter_mut().enumerate() {
            *byte = index as u8 ^ 0xa5;
        }
        destination.fill(0);
        let start = buffer_start(&mut self.bounce.0);
        // The engine reads the DDR2 past the cache; `read_lines` cares only for the destination.
        mips::dcache_writeback_invalidate_range(start, HALF as u32);
        self.read_lines(Endpoint::Ddr(start), start + HALF as u32, HALF as u32)?;
        let (source, destination) = self.bounce.0.split_at(HALF);
        if source == destination { Ok(()) } else { Err(DmaError::Invalid) }
    }

    /// Returns the registers `control` and `state` of the engine, for the message about a failure.
    pub(super) fn diagnostics(&self) -> (u32, u32) {
        let bdma = periph::bdma();
        (bdma.control.read(), bdma.state.read())
    }

    /// Writes 1 to the window of an interrupt vector.
    pub(super) fn send_interrupt(&mut self, vector: u16) -> Result<(), DmaError> {
        let descriptor = BdmaDescriptor::interrupt(Endpoint::Ddr(self.msi_word), vector, 0);
        self.run(QueueId::BDMA_DDR_TO_HOST, &descriptor)
    }

    /// Stops the engine, resets it and sets it up from the beginning, in the order of AAP1: the groups stop before the
    /// wait (`aap1.mem` `0x9c60ca5c..0x9c60ca94`), and the engine is held from the reset to the end of the setup
    /// (`0x9c614db0..0x9c614ef4`).
    fn reset(&mut self) -> Result<(), DmaError> {
        self.stalled = true;
        let bdma = periph::bdma();
        for group in &bdma.groups {
            group.weight.modify(|weight| weight & !BDMA_GROUP_ENABLE);
            group.fifo_mask.write(0);
            group.fifo_flags.write(0);
        }
        mips::sync();
        if !time::wait_until(STOP_TIMEOUT_US, || bdma.state.read() & BDMA_BUSY == 0) {
            return Err(DmaError::Timeout);
        }
        for value in [BDMA_CONTROL_RESET, 0, BDMA_CONTROL_HOLD] {
            bdma.control.write(value);
        }
        mips::sync();
        // The completions are polled.
        bdma.interrupt_enable.write(0);
        bdma.config.modify(|config| config & !BDMA_CONFIG_INTERRUPTS);

        // Drain stale posted descriptors and completions while BDMA_CONTROL_HOLD is asserted and groups are disabled,
        // before re-enabling BDMA_GROUP_ENABLE.
        for queue in QUEUES {
            for op in [QueueOp::Post, QueueOp::Complete] {
                let port = periph::gsm_queue(queue, op);
                for _ in 0..MAX_OLD_COMPLETIONS {
                    if port.read() == QUEUE_EMPTY {
                        break;
                    }
                }
            }
        }
        mips::sync();

        let pool0 = Endpoint::Ddr(self.bst).address() as u32;
        let pool2 = Endpoint::Gsm(addr::GSM + GSM_BST).address() as u32;
        for (pool, base) in [(&bdma.pool1, 0), (&bdma.pool0, pool0), (&bdma.pool2, pool2)] {
            pool.lo.write(base);
            pool.hi.write(0);
        }
        bdma.setup_038.write(BDMA_SETUP_038);
        mips::sync();

        // Weight 0 for every group, as AAP1 has it (`0x9c613f24`).
        for group in &bdma.groups {
            group.weight.write(BDMA_GROUP_ENABLE);
        }
        for (fifo, word) in bdma.fifos.iter().zip(fifo_words()) {
            if let Some(word) = word {
                fifo.write(word);
            }
        }
        for (group, masks) in bdma.groups.iter().zip(group_masks()) {
            group.fifo_mask.write(masks.fifos);
            group.fifo_flags.write(masks.flagged);
        }

        bdma.setup_038.modify(|setup| setup & !BDMA_SETUP_038_START);
        bdma.interrupts[3].status.modify(|status| status | BDMA_STATUS3_ENABLE);
        mips::sync();
        bdma.control.write(0);
        mips::sync();
        // Bit 0 of `spc.setup_028` has no part in it: AAP1 keeps that one in the memory of its driver (`aap1.mem`
        // `0x9c615bf4..0x9c615cd0`).
        bdma.control.modify(|control| (control & !BDMA_CONTROL_MODE_MASK) | BDMA_CONTROL_MODE);
        mips::sync();

        self.stalled = false;
        Ok(())
    }

    /// Moves data between two memories; the caller cares for the caches.
    fn transfer(&mut self, source: Endpoint, destination: Endpoint, length: u32) -> Result<(), DmaError> {
        let queue = queue_for(source, destination).ok_or(DmaError::Invalid)?;
        let descriptor = BdmaDescriptor::transfer(source, destination, length, 0).ok_or(DmaError::Invalid)?;
        self.run(queue, &descriptor)
    }

    /// Fills whole cache lines of the DDR2 that belong to one buffer.
    fn read_lines(&mut self, source: Endpoint, start: u32, length: u32) -> Result<(), DmaError> {
        mips::dcache_writeback_invalidate_range(start, length);
        let result = self.transfer(source, Endpoint::Ddr(start), length);
        // SAFETY: the lines hold nothing but the buffer, and the CPU has not written to it since the write-back.
        unsafe { mips::dcache_invalidate_range(start, length) };
        result
    }

    /// Gives a descriptor to the engine and waits for its completion.
    fn run(&mut self, queue: QueueId, descriptor: &BdmaDescriptor) -> Result<(), DmaError> {
        if self.stalled {
            // The engine has not stopped once already. `quiesce` tries again, after the PHYs have stopped.
            return Err(DmaError::Timeout);
        }
        let slot = self.next_descriptor;
        self.next_descriptor = (slot + 1) % DESCRIPTORS;
        let all = periph::gsm_words::<GSM_DESCRIPTORS, ALL_DESCRIPTOR_WORDS>();
        for (cell, word) in all[slot * DESCRIPTOR_WORDS..].iter().zip(descriptor.words()) {
            cell.write(*word);
        }
        mips::sync();
        let index = descriptor_index(addr::GSM + GSM_DESCRIPTORS + (slot * size_of::<BdmaDescriptor>()) as u32);
        periph::gsm_queue(queue, QueueOp::Post).write(index);

        match wait_for(queue, index) {
            Some(completion) => completion.result.map_err(DmaError::Engine),
            None => {
                // One lost transfer must not end all later ones. The transfers of the disks in the same engine are
                // lost with it, and their commands end by the timeout or the reset of the host. When the engine does
                // not stop, it stays stalled until `quiesce` succeeds.
                let _ = self.reset();
                Err(DmaError::Timeout)
            }
        }
    }
}

impl DmaEngine for Bdma {
    fn dma_read_host(&mut self, host_addr: u64, dst: &mut [u8]) -> Result<(), DmaError> {
        // Whole lines go straight to an aligned buffer, everything else through our own one.
        let is_aligned = (buffer_start(dst) as usize).is_multiple_of(DMA_ALIGN);
        let direct = if is_aligned { dst.len() & !(DMA_ALIGN - 1) } else { 0 };
        let (lines, rest) = dst.split_at_mut(direct);
        let mut source = host_addr;
        for piece in lines.chunks_mut(MAX_DESCRIPTOR_BYTES as usize) {
            self.read_lines(Endpoint::Host(source), buffer_start(piece), piece.len() as u32)?;
            source += piece.len() as u64;
        }
        for piece in rest.chunks_mut(BOUNCE_SIZE) {
            let start = buffer_start(&mut self.bounce.0);
            self.read_lines(Endpoint::Host(source), start, piece.len() as u32)?;
            piece.copy_from_slice(&self.bounce.0[..piece.len()]);
            source += piece.len() as u64;
        }
        Ok(())
    }

    fn dma_write_host(&mut self, host_addr: u64, src: &[u8]) -> Result<(), DmaError> {
        let mut destination = host_addr;
        for piece in src.chunks(MAX_DESCRIPTOR_BYTES as usize) {
            let (start, length) = (piece.as_ptr() as usize as u32, piece.len() as u32);
            mips::dcache_writeback_invalidate_range(start, length);
            self.transfer(Endpoint::Ddr(start), Endpoint::Host(destination), length)?;
            destination += u64::from(length);
        }
        Ok(())
    }

    fn quiesce(&mut self) -> Result<(), DmaError> {
        // Every transfer is waited for or ended by a reset, so only one whose reset has failed can run.
        if self.stalled { self.reset() } else { Ok(()) }
    }
}

/// Returns the address of a buffer that the engine writes to.
fn buffer_start(buffer: &mut [u8]) -> u32 {
    buffer.as_mut_ptr() as usize as u32
}

/// Takes completions from a queue until the one of the descriptor comes; `None` when it does not come in time.
fn wait_for(queue: QueueId, index: u32) -> Option<Completion> {
    let port = periph::gsm_queue(queue, QueueOp::Complete);
    let mut found = None;
    // The result only repeats whether `found` is set.
    let _ = time::wait_until(TRANSFER_TIMEOUT_US, || {
        let element = port.read();
        if element != QUEUE_EMPTY {
            found = Some(Completion::from_element(element)).filter(|completion| completion.index == index);
        }
        found.is_some()
    });
    found
}
