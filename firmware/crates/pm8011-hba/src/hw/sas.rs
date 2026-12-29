//! The SAS block behind [`SasHw`]: its setup, the PHYs, the microcode and the queues of the sequencer.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 5.7 to 5.12 and 7. Every wait has a limit. What the stock firmware does
//! and this module does not: the adaptation of the receiver (DFE), ports of more than one PHY and the write to
//! `sspa_setup_20a0`, whose value is not known.

// The place of the microcode is read as the debugger leaves it, and the lines of a buffer are dropped without a
// write-back.
#![allow(unsafe_code)]

use pm8011_boot::arch::mips;
use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::{KEY_SAS, TABLE_OFFSET, for_each_streamed_register_write};
use pm8011_boot::{flash, time};
use pm8011_pac::addr::{GSM_DEVICE_OFFSET, GSM_IOST};
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::pcie::{QUEUE_EMPTY, QueueId, QueueOp, SG_COMMAND_BUSY, queue_axi_lo};
use pm8011_pac::periph;
use pm8011_pac::sas::{
    BDMA_IN_FLIGHT, BDMA_PAUSE, EVENT_DFE, EVENT_HOTPLUG_TIMEOUT, EVENT_LINK_LOST, EVENT_SIGNAL, IOST_FLUSH,
    LINK_READY, PHY_HOLD, PHY_RATES_SHIFT, PHY_RESET, PhyId, PhyRegisters, SERDES_POWER_DOWN, SSPA_BROADCAST,
    SSPA_STATUS2_OTHER, WCS_BUSY, WCS_MODE_LOAD, WCS_MODE_RUN,
};
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::flash::FlashBank;
use pm8011_proto::flash_wcs::{FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FlashWcsError, extract_flash_wcs};
use pm8011_proto::sas::LinkRate;
#[cfg(feature = "embedded-wcs")]
use pm8011_proto::sas::WCS_SIZE;

use super::log;
use super::memory::{GSM_IDENTIFY, GSM_ITCT, ListTables, NcqLogs, SasBuffers};
use crate::gsm_queues::{ELEMENT_MASK, QueuePlan, read_descriptor_queue, sas_element_offset};
use crate::sas::frame::{FrameHeader, IDENTIFY_SIZE, NCQ_LOG_SIZE, ReceivedFrame, Slot, identify};
use crate::sas::iost::{IOST_COUNT, IOST_STRIDE, IostEntry, IostTag, SPACE_MASK, SPACE_WORD, TRANSFERRED_WORD};
use crate::sas::itct::{ITCT_COUNT, ItctEntry, ItctTag, RECOVERY};
use crate::sas::phy::{LinkEvents, PhyCounters, SasHw, SasHwError, StuckSlot};
use crate::sas::sgl::{SglList, bst_entry};
use crate::sas::wcs::{WcsError, WcsImage};

/// The place of the microcode in the payload. The owner of the board can fill it with the debugger before the start
/// (`docs/recovery-runbook.md`); the zeros here mean that the host has to load it. It takes 2 KiB of the image, so only
/// a build for the debugger has it.
#[cfg(feature = "embedded-wcs")]
// SAFETY: no other symbol of the program has this name, and the section is part of `.data` in the linker script.
#[unsafe(no_mangle)]
#[unsafe(link_section = ".data.wcs")]
static PM8011_WCS: [u8; WCS_SIZE] = [0; WCS_SIZE];

/// The limit for a register to follow a command.
const COMMAND_TIMEOUT_US: u32 = 10_000;
/// The limit for the transfers of a PHY to end after it was stopped.
const STOP_TIMEOUT_US: u32 = 50_000;
/// The limit for the transfers of a PHY that go on after a pause.
const PAUSE_TIMEOUT_US: u32 = 5_000;
/// How long the link may stay up after a HARD_RESET.
const HARD_RESET_TIMEOUT_US: u32 = 10_000;
/// The number of data descriptors of a PHY: the depth of its rings `0x63 + phy` and `0x6b + phy`. The stock firmware
/// writes two numbers; here they are the same.
const DESCRIPTORS_PER_PHY: u32 = 0x20;
/// The number of slots in the ring of the frames to send.
const SEND_SLOTS: usize = 0x20;
/// The number of words in an entry of the ITCT.
const ITCT_WORDS: usize = size_of::<ItctEntry>() / 4;
/// The number of words in the slot of a data descriptor.
const DESCRIPTOR_WORDS: usize = 8;
/// The number of the word with the tag of the command in the slot of a data descriptor.
const DESCRIPTOR_TAG_WORD: usize = 6;

/// Where the microcode loaded at startup came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WcsSource {
    /// Supplied in the ELF `.data.wcs` symbol (`--features embedded-wcs`, debugger use).
    #[cfg(feature = "embedded-wcs")]
    Embedded,
    /// Read and CRC-32-verified from the active flash bank at `bank_base + FLASH_WCS_OFFSET`.
    Flash(u32),
}

/// Why startup microcode could not be loaded automatically.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum StartupWcsError {
    /// Table validation failed (ASIC revision, length, or empty table).
    Wcs(WcsError),
    /// Flash WCS package at `offset` failed validation.
    Flash { offset: u32, error: FlashWcsError },
}

impl StartupWcsError {
    /// Appends the specific error reason to a console line.
    pub(super) fn describe(&self, line: &mut LineBuf) {
        match *self {
            Self::Wcs(error) => error.describe(line),
            Self::Flash { offset, error } => {
                let reason = match error {
                    FlashWcsError::NotPresent => "not present",
                    FlashWcsError::BadHeader => "bad header",
                    FlashWcsError::MissingRevision => "missing revision",
                    FlashWcsError::BadChecksum => "bad CRC-32 checksum",
                };
                line.put_str("flash WCS at 0x").put_hex_u32(offset).put_str(": ").put_str(reason);
            }
        }
    }
}

/// Checks and returns startup microcode: first from the debugger's `PM8011_WCS` (when built with `embedded-wcs`),
/// then from the flash-resident `PM8011WC` package in the running bank.
///
/// # Errors
///
/// Returns the specific [`StartupWcsError`] describing why neither source supplied a valid table.
pub(super) fn supplied_wcs(
    revision: Option<AsicRevision>,
    booted_bank: Option<FlashBank>,
) -> Result<(WcsImage, WcsSource), StartupWcsError> {
    #[cfg(feature = "embedded-wcs")]
    {
        // SAFETY: the pointer comes from a static. The read is volatile, so the zeros of the program are not taken for it.
        let supplied = unsafe { (&raw const PM8011_WCS).read_volatile() };
        if let Ok(image) = WcsImage::parse(&supplied, revision) {
            return Ok((image, WcsSource::Embedded));
        }
    }

    let rev_num = match revision {
        Some(AsicRevision::RevB) => 1u8,
        Some(AsicRevision::RevC) => 2u8,
        Some(AsicRevision::RevA) | None => return Err(StartupWcsError::Wcs(WcsError::Revision)),
    };
    let bank_base = booted_bank.map_or(0, FlashBank::base);
    let flash_offset = bank_base + FLASH_WCS_OFFSET;
    let mut pkg = [0u8; FLASH_WCS_PACKAGE_SIZE];
    flash::read(flash_offset, &mut pkg);
    match extract_flash_wcs(&pkg, rev_num) {
        Ok(table) => WcsImage::parse(table, revision)
            .map(|image| (image, WcsSource::Flash(flash_offset)))
            .map_err(StartupWcsError::Wcs),
        Err(error) => Err(StartupWcsError::Flash { offset: flash_offset, error }),
    }
}

/// The SAS block and the memory in the DDR2 that it works with.
pub(super) struct Pm8011SasHw {
    plan: QueuePlan,
    lists: &'static mut ListTables,
    logs: &'static mut NcqLogs,
}

impl Pm8011SasHw {
    /// Returns the block after [`Pm8011SasHw::set_up`] has succeeded with the same buffers.
    pub(super) const fn new(plan: QueuePlan, buffers: &'static mut SasBuffers) -> Self {
        let SasBuffers { lists, logs } = buffers;
        Self { plan, lists, logs }
    }

    /// Sets the block up and starts the sequencers; the PHYs stay in reset. The queues of the GSM are set up already.
    /// The analog parameters come from the `boot_cfg` at the offset in the flash.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when the memory of a sequencer does not take the microcode. The setup can be repeated.
    pub(super) fn set_up(
        buffers: &SasBuffers,
        wcs: &WcsImage,
        sas_address: u64,
        boot_cfg_offset: u32,
    ) -> Result<(), SasHwError> {
        let logs = &buffers.logs.0;
        // The device writes to the logs: no dirty line may fall on them later.
        mips::dcache_writeback_invalidate_range(start_of(logs), size_of_val(logs) as u32);
        apply_initstring(boot_cfg_offset);

        let (global, hsst) = (periph::sas(), periph::hsst());
        global.setup.write(0x1000_0000);
        clear(GSM_ITCT, ITCT_COUNT * ITCT_WORDS);
        clear(GSM_IOST, IOST_COUNT * IOST_STRIDE as usize / 4);
        for phy in PhyId::ALL {
            let registers = periph::sas_phy(phy);
            // The first bits have `PHY_HOLD` and `PHY_RESET`.
            registers.control.modify(|control| control | 0x7280);
            registers.setup_1004.modify(|setup| setup | 0x0100_0008);
            registers.sspa_setup_209c.modify(|setup| setup | 0x1fe0_0000);
        }
        hsst.queue_040.write(queue_axi_lo(QueueId::sas_send(PhyId::ALL[0]), QueueOp::Free) >> 3);
        hsst.itct_base.write(device_index(GSM_ITCT));
        hsst.iost_base.write(device_index(GSM_IOST));
        for port in &hsst.phy_port {
            port.write(0);
        }
        global.setup_008.write(0x0020_0020);
        global.setup_0b8.write(0x1_0000);
        global.setup_010.modify(|setup| (setup & !0x00ff_0000) | 0x0032_0000);
        for phy in PhyId::ALL {
            set_transport_up(phy, sas_address);
        }
        global.setup.write(0);
        for phy in PhyId::ALL {
            load_wcs(periph::sas_phy(phy), wcs)?;
        }
        for phy in PhyId::ALL {
            let registers = periph::sas_phy(phy);
            registers.sspa_status2.write(0x1_0000);
            registers.setup_1070.modify(|setup| setup | 1);
        }
        Ok(())
    }

    /// Returns the offset in the GSM of an element that a queue has given out. One that is not of this queue is logged
    /// and must not get into any queue: the hardware would write to memory that is not its own.
    fn element_offset(&self, queue: QueueId, element: u32) -> Option<u32> {
        let offset = sas_element_offset(&self.plan, queue, element);
        if offset.is_none() {
            let mut line = LineBuf::new();
            line.put_str("GSM: the queue 0x").put_hex_u8(queue.number()).put_str(" has no element 0x").put_hex(element);
            log::event(&mut line);
        }
        offset
    }
}

/// Writes the records of the `boot_cfg` for the analog part of the PHYs. The filter of the addresses is in the PAC.
fn apply_initstring(boot_cfg_offset: u32) {
    let base = boot_cfg_offset + TABLE_OFFSET;
    for_each_streamed_register_write(|offset, dst| flash::read(base + offset, dst), KEY_SAS, &mut |write| {
        if let Some(register) = periph::sas_parameter(write.address) {
            register.write(write.value);
        }
    });
}

/// Sets up the transport of a PHY and the frame it introduces itself with.
fn set_transport_up(phy: PhyId, sas_address: u64) {
    let frame_offset = GSM_IDENTIFY + u32::from(phy.number()) * IDENTIFY_SIZE as u32;
    for (cell, word) in cells(frame_offset, IDENTIFY_SIZE / 4).iter().zip(words(&identify(sas_address, phy))) {
        cell.write(word);
    }
    let registers = periph::sas_phy(phy);
    registers.transport_setup_304c.modify(|setup| setup | 0x101b);
    registers.transport_setup_3010.write(u32::MAX);
    registers.transport_setup_3014.write(9);
    registers.identify_address.write(device_index(frame_offset));
    registers.sas_address_lo.write(sas_address as u32);
    registers.sas_address_hi.write((sas_address >> 32) as u32);
    registers.transport_setup_3004.write(0x7_0000);
    registers.descriptor_layout.write((DESCRIPTORS_PER_PHY << 24) | (DESCRIPTORS_PER_PHY << 8));
    registers.descriptor_count.write(DESCRIPTORS_PER_PHY);
    registers.transport_setup_3054.write(4);
    registers.transport_setup_302c.write(1);
    registers.transport_setup_3034.write(0x00ff_ffff);
    registers.transport_setup_30b8.write(5);
    registers.sspa_setup_209c.modify(|setup| setup | 0x5_0000);
    registers.transport_setup_30bc.modify(|setup| setup | 0x8304_0080);
    registers.transport_setup_3058.write(0);
    registers.sata_itct.write(0);
    registers.transport_setup_30b4.write(0x19);
}

/// Loads the microcode of a PHY and starts its sequencer.
fn load_wcs(registers: &PhyRegisters, wcs: &WcsImage) -> Result<(), SasHwError> {
    let set_address = |address: u32| {
        registers.wcs_address.write(WCS_BUSY | address);
        wait("the address of the microcode", COMMAND_TIMEOUT_US, || registers.wcs_address.read() & WCS_BUSY == 0)
    };
    registers.transport_control.write(0);
    registers.wcs_mode.write(WCS_MODE_LOAD);
    for (address, word) in (0..).zip(wcs.words()) {
        set_address(address)?;
        registers.wcs_data.write(WCS_BUSY | word);
        wait("a word of the microcode", COMMAND_TIMEOUT_US, || registers.wcs_data.read() & WCS_BUSY == 0)?;
    }
    registers.transport_control.write(0);
    set_address(0)?;
    registers.wcs_mode.write(WCS_MODE_RUN);
    Ok(())
}

impl SasHw for Pm8011SasHw {
    fn start_phy(&mut self, phy: PhyId, rates: u8) {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD | PHY_RESET);
        periph::serdes(phy).power.modify(|power| power & !SERDES_POWER_DOWN);
        registers.event_mask.write(0);
        registers.sspa_mask1.write(0);
        registers.sspa_setup_2024.write(0);
        registers.sspa_mask2.write(0);
        // The events from before the start.
        registers.event_status.write(0x8000_040c);
        registers.event_status.write(0x4000_0600);
        let rates = u32::from(rates & 0x7) << PHY_RATES_SHIFT;
        registers.control.modify(|control| (control & !(0x7 << PHY_RATES_SHIFT)) | rates);
        registers.event_mask.write(0x404);
        registers.event_mask.modify(|mask| mask | 0x4000_0600);
        registers.control.modify(|control| control & !PHY_HOLD);
    }

    fn stop_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD);
        // The write is posted: without the barrier the state below may still be the one from before the reset.
        mips::sync();
        // The frames that were not sent yet: their commands end now.
        let queue = QueueId::sas_send(phy);
        for _ in 0..SEND_SLOTS {
            let element = periph::gsm_queue(queue, QueueOp::Post).read();
            if element == QUEUE_EMPTY {
                break;
            }
            periph::gsm_queue(queue, QueueOp::Free).write(element);
        }
        wait("the transfers of a PHY", STOP_TIMEOUT_US, || registers.bdma_state.read() & BDMA_IN_FLIGHT == 0)
    }

    fn poll_stop_phy(&mut self, phy: PhyId) -> bool {
        periph::sas_phy(phy).bdma_state.read() & BDMA_IN_FLIGHT == 0
    }

    fn is_bdma_idle(&mut self, phy: PhyId) -> bool {
        periph::sas_phy(phy).bdma_state.read() & BDMA_IN_FLIGHT == 0
    }

    fn pause_phy_bdma(&mut self, phy: PhyId) -> bool {
        let state = &periph::sas_phy(phy).bdma_state;
        state.modify(|value| value | BDMA_PAUSE);
        mips::sync();
        time::wait_until(PAUSE_TIMEOUT_US, || state.read() & BDMA_IN_FLIGHT == 0)
    }

    fn resume_phy_bdma(&mut self, phy: PhyId) {
        periph::sas_phy(phy).bdma_state.modify(|value| value & !BDMA_PAUSE);
        mips::sync();
    }

    fn send_hard_reset(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.sspa_send.modify(|send| send | 0x401);
        registers.sspa_send.modify(|send| send | 0x100);
        // The PHY is stopped next, whether the link has gone down or not.
        let _ = time::wait_until(HARD_RESET_TIMEOUT_US, || registers.link_status.read() & LINK_READY == 0);
    }

    fn take_link_events(&mut self, phy: PhyId) -> LinkEvents {
        let registers = periph::sas_phy(phy);
        // Nobody adapts the receiver, but its events are cleared as well: they are in the mask and would stay for ever.
        let seen = registers.event_status.read() & (EVENT_LINK_LOST | EVENT_SIGNAL | EVENT_HOTPLUG_TIMEOUT | EVENT_DFE);
        if seen != 0 {
            registers.event_status.write(seen);
        }
        let sspa2 = registers.sspa_status2.read() & (SSPA_BROADCAST | SSPA_STATUS2_OTHER);
        if sspa2 != 0 {
            registers.sspa_status2.write(sspa2);
        }
        LinkEvents {
            is_lost: seen & EVENT_LINK_LOST != 0,
            has_signal: seen & EVENT_SIGNAL != 0,
            has_broadcast: sspa2 & SSPA_BROADCAST != 0,
        }
    }

    fn accept_link(&mut self, phy: PhyId) -> Option<LinkRate> {
        use pm8011_pac::sas::LinkRate as Negotiated;

        let registers = periph::sas_phy(phy);
        if registers.link_status.read() & LINK_READY == 0 {
            return None;
        }
        let rate = match Negotiated::from_register(registers.link_rate.read())? {
            Negotiated::Gen1 => LinkRate::Gen1,
            Negotiated::Gen2 => LinkRate::Gen2,
            Negotiated::Gen3 => LinkRate::Gen3,
        };
        registers.event_status.write(EVENT_LINK_LOST);
        registers.link_timer.modify(|timer| (timer & 0xffff) | (0x12c << 16));
        registers.sspa_mask2.write(0x9_0000);
        registers.control.modify(|control| control & !PHY_RESET);
        Some(rate)
    }

    fn counters(&mut self, phy: PhyId) -> Result<PhyCounters, SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.counter_latch.write(0);
        latch_counters(registers)?;
        Ok(PhyCounters {
            invalid_dwords: registers.invalid_dword_count.read(),
            disparity_errors: registers.disparity_error_count.read(),
            sync_losses: registers.loss_of_sync_count.read(),
            failed_resets: registers.reset_failed_count.read(),
        })
    }

    fn clear_counters(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.counter_latch.write(2);
        // Counters that were not cleared are seen in the next `PHY_INFO`.
        let _ = latch_counters(registers);
    }

    fn attach(&mut self, phy: PhyId, tag: ItctTag, entry: &ItctEntry) {
        let place = itct_cells(tag);
        for (cell, word) in place.iter().zip(entry.words()).rev() {
            // The first word comes last: it makes the entry valid.
            cell.write(*word);
        }
        mips::sync();
        let sata_tag = if entry.is_sata() { u32::from(tag.raw()) } else { 0 };
        periph::sas_phy(phy).sata_itct.write(sata_tag);
        periph::hsst().phy_port[usize::from(phy.number())].write(1 << phy.number());
    }

    fn detach(&mut self, phy: PhyId, tag: ItctTag) {
        self.release_connection(phy);
        periph::hsst().phy_port[usize::from(phy.number())].write(0);
        periph::sas_phy(phy).sata_itct.write(0);
        for cell in itct_cells(tag) {
            cell.write(0);
        }
        mips::sync();
    }

    fn set_recovery(&mut self, tag: ItctTag, is_on: bool) {
        if let Some(cell) = itct_cells(tag).get(ItctEntry::QUEUE_WORD) {
            cell.write(if is_on { RECOVERY } else { 0 });
        }
        mips::sync();
    }

    fn release_connection(&mut self, phy: PhyId) {
        periph::sas_phy(phy).current_itct.write(1);
    }

    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError> {
        flush_iost(index)?;
        for (cell, word) in iost_cells(index).iter().zip(entry.words()) {
            cell.write(*word);
        }
        mips::sync();
        Ok(())
    }

    fn take_iost(&mut self, index: u16) -> Result<u32, SasHwError> {
        flush_iost(index)?;
        Ok(iost_cells(index).get(TRANSFERRED_WORD).map_or(0, ReadWrite::read))
    }

    fn write_list(&mut self, slot: u16, list: &SglList<'_>) -> Result<u16, SasHwError> {
        let ListTables { references, lists } = &mut *self.lists;
        let place = &mut lists.0[usize::from(slot)];
        for (place, word) in place.iter_mut().zip(list.words()) {
            *place = word;
        }
        let reference = &mut references.0[usize::from(slot)];
        *reference = bst_entry(start_of(place));
        mips::dcache_writeback_invalidate_range(start_of(place), size_of_val(place) as u32);
        mips::dcache_writeback_invalidate_range(start_of(reference), size_of_val(reference) as u32);
        let command = &periph::bdma().sg_command;
        command.write(SG_COMMAND_BUSY | u32::from(slot));
        wait("the reference to a list", COMMAND_TIMEOUT_US, || command.read() & SG_COMMAND_BUSY == 0)?;
        Ok(slot)
    }

    fn send(&mut self, phy: PhyId, frame: &Slot) -> Result<(), SasHwError> {
        let queue = QueueId::sas_send(phy);
        let element = periph::gsm_queue(queue, QueueOp::Free).read();
        if element == QUEUE_EMPTY {
            return Err(SasHwError::NoSlot);
        }
        let offset = self.element_offset(queue, element).ok_or(SasHwError::NoSlot)?;
        for (cell, word) in cells(offset, frame.bytes().len() / 4).iter().zip(frame.words()) {
            cell.write(word);
        }
        mips::sync();
        periph::gsm_queue(queue, QueueOp::Post).write(element);
        Ok(())
    }

    fn next_event(&mut self) -> Option<[u32; 4]> {
        for queue in QueueId::SAS_EVENTS {
            // A ring has no more elements than it is deep, so the loop ends even when none of them is ours.
            for _ in 0..self.plan.descriptor(queue).depth() {
                let element = periph::gsm_queue(queue, QueueOp::Post).read();
                if element == QUEUE_EMPTY {
                    break;
                }
                let Some(offset) = self.element_offset(queue, element) else { continue };
                let mut event = [0; 4];
                for (word, cell) in event.iter_mut().zip(cells(offset, 4)) {
                    *word = cell.read();
                }
                // The core does not wait for the data of a load by itself: the posted write below would overtake it on
                // the bus, and the sequencer would write the next event over this one.
                mips::complete_load(event[3]);
                periph::gsm_queue(queue, QueueOp::Free).write(element);
                return Some(event);
            }
        }
        None
    }

    fn take_frame(&mut self, header: u32, frame: &mut ReceivedFrame) -> bool {
        // An address that is not ours must not get into the free list.
        let header = header & ELEMENT_MASK;
        let Some(offset) = self.element_offset(QueueId::SAS_HEADERS, header) else { return false };
        let head = cells(offset, 2);
        let mut parts = [0; 2];
        for (word, cell) in parts.iter_mut().zip(head) {
            *word = cell.read();
        }
        let parsed = FrameHeader::parse(parts);
        let source = match parsed.buffer {
            Some(buffer) => self.element_offset(QueueId::SAS_BUFFERS, buffer),
            None => Some(offset + FrameHeader::INLINE),
        };
        let mut last = parts[1];
        if let Some(source) = source {
            let bytes = frame.start(&parsed);
            let source = cells(source, bytes.len().div_ceil(4));
            for (place, cell) in bytes.chunks_mut(4).zip(source) {
                last = cell.read();
                place.copy_from_slice(&last.to_le_bytes()[..place.len()]);
            }
        }
        // As in `next_event`: the memory is given back only after it has been read.
        mips::complete_load(last);
        if source.is_some()
            && let Some(buffer) = parsed.buffer
        {
            periph::gsm_queue(QueueId::SAS_BUFFERS, QueueOp::Free).write(buffer);
        }
        periph::gsm_queue(QueueId::SAS_HEADERS, QueueOp::Free).write(header);
        source.is_some()
    }

    fn log_address(&self, phy: PhyId) -> u32 {
        let [address, _] = bst_entry(start_of(&self.logs.0[usize::from(phy.number())]));
        address
    }

    fn read_log(&mut self, phy: PhyId, log: &mut [u8; NCQ_LOG_SIZE]) {
        let source = &mut self.logs.0[usize::from(phy.number())];
        // SAFETY: the lines hold nothing but the logs, and the CPU does not write to them after the setup.
        unsafe { mips::dcache_invalidate_range(start_of(source), NCQ_LOG_SIZE as u32) };
        // SAFETY: the pointer comes from a live reference. Volatile: the device has written the bytes, not the program.
        *log = unsafe { (&raw const *source).read_volatile() };
    }

    fn stuck_slot(&mut self, element: u32) -> Option<StuckSlot> {
        (0..=2).find_map(|space| {
            let offset = sas_element_offset(&self.plan, read_descriptor_queue(space)?, element)?;
            let tag = cells(offset, DESCRIPTOR_WORDS).get(DESCRIPTOR_TAG_WORD)?.read();
            // The slot is given back next.
            mips::complete_load(tag);
            Some(StuckSlot { space, iost: IostTag::from_raw(tag as u16) })
        })
    }

    fn free_stuck_slot(&mut self, element: u32, space: u8) {
        if let Some(queue) = read_descriptor_queue(space) {
            periph::gsm_queue(queue, QueueOp::Free).write(element);
        }
    }

    fn data_space(&mut self, index: u16) -> u8 {
        iost_cells(index).get(SPACE_WORD).map_or(0, |cell| (cell.read() & SPACE_MASK) as u8)
    }

    fn log_event(&mut self, line: &mut LineBuf) {
        log::event(line);
    }
}

/// Waits for a register with a limit.
fn wait(what: &'static str, timeout_us: u32, done: impl FnMut() -> bool) -> Result<(), SasHwError> {
    if time::wait_until(timeout_us, done) { Ok(()) } else { Err(SasHwError::Timeout(what)) }
}

/// Makes the counters of a PHY readable, or clears them after a 2 in the same register.
fn latch_counters(registers: &PhyRegisters) -> Result<(), SasHwError> {
    let latch = &registers.counter_latch;
    latch.write(1);
    wait("the counters of a PHY", COMMAND_TIMEOUT_US, || latch.read() & 1 == 0)
}

/// Takes the copy of an entry out of the cache of the hardware.
fn flush_iost(index: u16) -> Result<(), SasHwError> {
    let flush = &periph::hsst().iost_flush;
    flush.write(IOST_FLUSH | u32::from(index));
    wait("the flush of a command", COMMAND_TIMEOUT_US, || flush.read() & IOST_FLUSH == 0)
}

/// Returns words of the GSM; there are none for a range outside of it, which only broken elements have.
fn cells(offset: u32, count: usize) -> &'static [ReadWrite<u32>] {
    periph::gsm_range(offset, count).unwrap_or(&[])
}

fn itct_cells(tag: ItctTag) -> &'static [ReadWrite<u32>] {
    cells(GSM_ITCT + u32::from(tag.index()) * size_of::<ItctEntry>() as u32, ITCT_WORDS)
}

fn iost_cells(index: u16) -> &'static [ReadWrite<u32>] {
    cells(GSM_IOST + u32::from(index) * IOST_STRIDE, size_of::<IostEntry>() / 4)
}

fn clear(offset: u32, count: usize) {
    for cell in cells(offset, count) {
        cell.write(0);
    }
}

/// Returns the address of an offset in the GSM as the devices take it, in units of 8 bytes.
const fn device_index(offset: u32) -> u32 {
    (GSM_DEVICE_OFFSET + offset) >> 3
}

/// Returns the address of a buffer in the DDR2 as the CPU sees it.
fn start_of<T>(buffer: &T) -> u32 {
    (&raw const *buffer) as usize as u32
}

/// Returns the little-endian words of whole bytes.
fn words(bytes: &[u8]) -> impl Iterator<Item = u32> {
    bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word))
}
