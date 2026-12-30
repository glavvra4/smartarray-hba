//! The SAS block behind [`SasHw`]: the PHYs and the queues of the sequencer. `setup` brings the block up, `cells` has
//! its tables in the GSM, `dfe` the registers of the receivers and `dump` writes what the block holds to the log.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 5.7 to 5.13 and 7. Every wait has a limit.

// The place of the microcode is read as the debugger leaves it, and the lines of a buffer are dropped without a
// write-back.
#![allow(unsafe_code)]

mod cells;
mod dfe;
mod dump;
mod setup;

use pm8011_boot::arch::mips;
use pm8011_boot::line::LineBuf;
use pm8011_boot::time;
use pm8011_pac::addr::GSM_IOST_STRIDE;
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::pcie::{QUEUE_EMPTY, QueueId, QueueOp, SG_COMMAND_BUSY};
use pm8011_pac::periph;
use pm8011_pac::sas::{
    BDMA_IN_FLIGHT, BDMA_PAUSE, CURRENT_ITCT_ACTIVE, CURRENT_ITCT_RELEASE, EVENT_ACCEPT_CLEAR, EVENT_DFE_SNW_STEP,
    EVENT_HOTPLUG_TIMEOUT, EVENT_LINK_LOST, EVENT_SIGNAL, LINK_READY, PHY_CMD_RESET_SHIFT, PHY_HOLD, PHY_RATES_SHIFT,
    PHY_RESET, PhyId, PhyRegisters, PortId, SERDES_POWER_DOWN, SNW_CAP_6G, SSPA_BROADCAST, SSPA_CTRL_NOTIFY_SPINUP,
    SSPA_CTRL_PAUSE, SSPA_SAS_EVENTS, SSPA_STATE_MASK, SSPA_STATE_SHIFT, SSPA_STATUS2_OTHER,
};
use pm8011_proto::sas::LinkRate;

use self::cells::{IOST_HARDWARE_SIZE, cells, flush_iost, fresh_iost_entry, iost_entry, itct_cells, zero_cells};
use self::dfe::{DfeRegisters, log_failure};
use self::dump::{log_entry, log_hex_words, log_pair};
use super::log;
use super::memory::{Aligned, ListTables, NcqLogs, SMP_TX_BODY_SIZE, SasBuffers};
use crate::gsm_queues::{ELEMENT_MASK, QueuePlan, read_descriptor_queue, sas_element_offset};
use crate::sas::dfe::{DfeController, DfeStatus};
use crate::sas::frame::{FrameHeader, FramePayload, NCQ_LOG_SIZE, ReceivedFrame, RxFrameKind, Slot};
use crate::sas::iost::{IostEntry, IostTag, SPACE_MASK, SPACE_WORD, TRANSFERRED_WORD};
use crate::sas::itct::{ItctEntry, ItctTag, RECOVERY};
use crate::sas::phy::{LinkEvents, PhyCounters, SasHw, SasHwError, StuckSlot};
use crate::sas::sgl::{SglList, bst_entry};

pub(super) use self::setup::{WcsSource, supplied_wcs};

/// The limit for a register to follow a command.
const COMMAND_TIMEOUT_US: u32 = 10_000;
/// The limit for the transfers of a PHY to end after it was stopped.
const STOP_TIMEOUT_US: u32 = 50_000;
/// The limit for the transfers of a PHY that go on after a pause.
const PAUSE_TIMEOUT_US: u32 = 5_000;
/// How long the link may stay up after a HARD_RESET.
const HARD_RESET_TIMEOUT_US: u32 = 10_000;
/// The bit of `sequencer_index` that starts a read of a state machine and is set while it runs.
const SEQUENCER_READ: u32 = 1 << 8;
/// The number of slots in the ring of the frames to send.
const SEND_SLOTS: usize = 0x20;
/// The number of words in the slot of a data descriptor.
const DESCRIPTOR_WORDS: usize = 8;
/// The number of the word with the tag of the command in the slot of a data descriptor.
const DESCRIPTOR_TAG_WORD: usize = 6;

/// The SAS block and the memory in the DDR2 that it works with.
pub(super) struct Pm8011SasHw {
    plan: QueuePlan,
    lists: &'static mut ListTables,
    logs: &'static mut NcqLogs,
    smp_tx: &'static mut Aligned<[u8; SMP_TX_BODY_SIZE]>,
    asic_rev: u8,
    receivers: DfeController,
    receiver_hw: DfeRegisters,
}

impl Pm8011SasHw {
    /// Returns the block after [`Pm8011SasHw::set_up`] has succeeded with the same buffers, and prepares the receivers
    /// of the PHYs in the mask `phys`.
    ///
    /// It has to run once and before the first PHY starts: the receivers are measured while all PHYs are in reset.
    pub(super) fn new(plan: QueuePlan, buffers: &'static mut SasBuffers, asic_rev: u8, phys: u8) -> Self {
        let SasBuffers { lists, logs, smp_tx } = buffers;
        let (mut receivers, mut receiver_hw) = (DfeController::new(), DfeRegisters::new());
        for phy in PhyId::ALL {
            if phys & (1 << phy.number()) != 0 {
                periph::serdes(phy).power.modify(|power| power & !SERDES_POWER_DOWN);
                log_failure(phy, receivers.init_phy(&mut receiver_hw, phy));
            }
        }
        receiver_hw.set_up_timer();
        Self { plan, lists, logs, smp_tx, asic_rev, receivers, receiver_hw }
    }

    /// Returns the offset in the GSM of an element that a queue has given out. One that is not of this queue is logged
    /// and must not get into any queue: the hardware would write to memory that is not its own.
    fn element_offset(&self, queue: QueueId, element: u32) -> Option<u32> {
        let offset = sas_element_offset(&self.plan, queue, element);
        if offset.is_none() {
            log_pair("GSM: foreign element, q=0x", u32::from(queue.number()), " el=0x", element);
        }
        offset
    }
}

impl SasHw for Pm8011SasHw {
    fn start_phy(&mut self, phy: PhyId, rates: u8) {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD | PHY_RESET);
        let power = &periph::serdes(phy).power;
        if power.read() & SERDES_POWER_DOWN != 0 {
            power.modify(|power| power & !SERDES_POWER_DOWN);
            log_failure(phy, self.receivers.wake_phy(&mut self.receiver_hw, phy));
        }
        self.receivers.reset_link(&mut self.receiver_hw, phy);
        registers.event_mask.write(0);
        registers.sspa_mask1.write(0);
        registers.sspa_setup_2024.write(0);
        registers.sspa_mask2.write(0);
        // The events from before the start.
        registers.event_status.write(0x8000_040c);
        let rates = u32::from(rates & 0x7) << PHY_RATES_SHIFT;
        registers.control.modify(|control| (control & !(0x7 << PHY_RATES_SHIFT)) | rates);
        registers.event_mask.write(0x404);
        self.receivers.enable_events(&mut self.receiver_hw, phy);
        registers.control.modify(|control| control & !PHY_HOLD);
    }

    fn restart_oob(&mut self, phy: PhyId, rates: u8) {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD);
        let rates = u32::from(rates & 0x7) << PHY_RATES_SHIFT;
        registers.control.modify(|control| (control & !(0x7 << PHY_RATES_SHIFT)) | rates);
        self.receivers.reset_link(&mut self.receiver_hw, phy);
        registers.event_status.write(0x404);
        self.receivers.enable_events(&mut self.receiver_hw, phy);
        registers.control.modify(|control| control & !PHY_HOLD);
    }

    fn stop_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD);
        // The write is posted: without the barrier the state below may still be the one from before the reset.
        mips::sync();
        self.receivers.reset_link(&mut self.receiver_hw, phy);
        wait("phy stop", STOP_TIMEOUT_US, &mut || registers.bdma_state.read() & BDMA_IN_FLIGHT == 0)
    }

    fn is_bdma_idle(&mut self, phy: PhyId) -> bool {
        periph::sas_phy(phy).bdma_state.read() & BDMA_IN_FLIGHT == 0
    }

    fn reset_phy_transport(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        let command = &periph::hsst().phy_command;
        let reset = 1 << (PHY_CMD_RESET_SHIFT + u32::from(phy.number()));
        command.write(reset);
        wait("phy transport", COMMAND_TIMEOUT_US, &mut || command.read() & reset == 0)
    }

    fn drain_expander_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.sspa_control.modify(|control| control | SSPA_CTRL_PAUSE);
        mips::sync();
        let result = wait("phy drain", COMMAND_TIMEOUT_US, &mut || {
            let state = (registers.sspa_state.read() >> SSPA_STATE_SHIFT) & SSPA_STATE_MASK;
            // The states of an open connection.
            !matches!(state, 3 | 4 | 7) && registers.bdma_state.read() & BDMA_IN_FLIGHT == 0
        });
        registers.sspa_control.modify(|control| control & !SSPA_CTRL_PAUSE);
        mips::sync();
        result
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

    fn send_notify_enable_spinup(&mut self, phy: PhyId) {
        periph::sas_phy(phy).sspa_control.modify(|control| control | SSPA_CTRL_NOTIFY_SPINUP);
        mips::sync();
    }

    fn take_link_events(&mut self, phy: PhyId) -> LinkEvents {
        let registers = periph::sas_phy(phy);
        // One reading for the receiver and for the link: an event that comes in between stays for the next look.
        let events = registers.event_status.read();
        self.receivers.handle_phy_events(&mut self.receiver_hw, phy, events);
        // The receiver has cleared its own events. Bit 31 stays up to the next `accept_link`: its meaning is not
        // established, and the diagnosis shows it.
        let seen = events & (EVENT_LINK_LOST | EVENT_HOTPLUG_TIMEOUT | EVENT_SIGNAL);
        if seen != 0 {
            registers.event_status.write(seen);
        }
        let sspa1 = registers.sspa_status1.read() & SSPA_SAS_EVENTS;
        if sspa1 != 0 {
            registers.sspa_status1.write(sspa1);
        }
        let sspa2 = registers.sspa_status2.read() & (SSPA_BROADCAST | SSPA_STATUS2_OTHER);
        if sspa2 != 0 {
            registers.sspa_status2.write(sspa2);
        }
        // The rates of both sides are valid at a step of the speed negotiation.
        let tries_6g = events & EVENT_DFE_SNW_STEP != 0
            && registers.snw_local_cap.read() & registers.snw_remote_cap.read() & SNW_CAP_6G != 0;
        LinkEvents {
            is_lost: seen & EVENT_LINK_LOST != 0,
            has_signal: seen & EVENT_SIGNAL != 0,
            tries_6g,
            has_broadcast: sspa2 & SSPA_BROADCAST != 0,
        }
    }

    fn poll_receivers(&mut self) {
        self.receivers.poll_timer(&mut self.receiver_hw);
    }

    fn receiver_status(&self, phy: PhyId) -> DfeStatus {
        self.receivers.status(phy)
    }

    fn recalibrate_receiver(&mut self, phy: PhyId) {
        log_failure(phy, self.receivers.recalibrate(&mut self.receiver_hw, phy));
    }

    fn poll_link_rate(&mut self, phy: PhyId) -> Option<LinkRate> {
        use pm8011_pac::sas::LinkRate as Negotiated;

        let registers = periph::sas_phy(phy);
        if registers.link_status.read() & LINK_READY == 0 {
            return None;
        }
        Some(match Negotiated::from_register(registers.link_rate.read())? {
            Negotiated::Gen1 => LinkRate::Gen1,
            Negotiated::Gen2 => LinkRate::Gen2,
            Negotiated::Gen3 => LinkRate::Gen3,
        })
    }

    fn accept_link(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.event_status.write(EVENT_ACCEPT_CLEAR);
        registers.link_timer.modify(|timer| (timer & 0xffff) | (0x12c << 16));
        // Both events that were cleared, not the loss of the link alone (in `aap2.mem` `0x80346e70..0x803470a4`).
        registers.event_mask.modify(|mask| (mask & !EVENT_HOTPLUG_TIMEOUT) | EVENT_ACCEPT_CLEAR);
        registers.sspa_mask2.write(0x9_0000);
        registers.control.modify(|control| control & !PHY_RESET);
    }

    fn enable_sas_events(&mut self, phy: PhyId) {
        if self.asic_rev >= 2 {
            let registers = periph::sas_phy(phy);
            registers.sspa_status1.write(SSPA_SAS_EVENTS);
            registers.sspa_mask1.write(SSPA_SAS_EVENTS);
        }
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

    fn install_itct(&mut self, tag: ItctTag, entry: &ItctEntry) {
        let place = itct_cells(tag);
        for (cell, word) in place.iter().zip(entry.words()).rev() {
            // The first word comes last: it makes the entry valid.
            cell.write(*word);
        }
        mips::sync();
    }

    fn remove_itct(&mut self, tag: ItctTag) {
        for cell in itct_cells(tag) {
            cell.write(0);
        }
        mips::sync();
    }

    fn bind_phy_port(&mut self, phy: PhyId, port: PortId, sata_itct: Option<ItctTag>) {
        let sata_tag = sata_itct.map_or(0, |tag| u32::from(tag.raw()));
        periph::sas_phy(phy).sata_itct.write(sata_tag);
        periph::hsst().phy_port[usize::from(phy.number())].write(1 << port.number());
        mips::sync();
    }

    fn unbind_phy_port(&mut self, phy: PhyId) {
        // Whoever holds the connection: the PHY serves nobody from here on.
        periph::sas_phy(phy).current_itct.write(CURRENT_ITCT_RELEASE);
        periph::hsst().phy_port[usize::from(phy.number())].write(0);
        periph::sas_phy(phy).sata_itct.write(0);
        mips::sync();
    }

    fn drain_port_queue(&mut self, port: PortId) {
        let queue = QueueId::sas_send(port);
        for _ in 0..SEND_SLOTS {
            let element = periph::gsm_queue(queue, QueueOp::Post).read();
            if element == QUEUE_EMPTY {
                break;
            }
            periph::gsm_queue(queue, QueueOp::Free).write(element);
        }
    }

    fn set_recovery(&mut self, tag: ItctTag, is_on: bool) {
        if let Some(cell) = itct_cells(tag).get(ItctEntry::QUEUE_WORD) {
            cell.write(if is_on { RECOVERY } else { 0 });
        }
        mips::sync();
    }

    fn release_target_connection(&mut self, phy: PhyId, target: ItctTag) {
        let registers = periph::sas_phy(phy);
        let is_target = registers.active_itct.read() & 0xffff == u32::from(target.raw());
        if is_target && registers.current_itct.read() & CURRENT_ITCT_ACTIVE != 0 {
            registers.current_itct.write(CURRENT_ITCT_RELEASE);
        }
    }

    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError> {
        let (address, cells) = iost_entry(index).ok_or(SasHwError::NoSlot)?;
        for (cell, &word) in cells.iter().zip(entry.words()) {
            cell.write(word);
        }
        // The second half is zeroed as well (`aap2.mem` `0x9c841918..0x9c841924`, `0x9c8605ac..0x9c8605b8`).
        zero_cells(&cells[entry.words().len()..]);
        mips::dcache_writeback_invalidate_range(address, GSM_IOST_STRIDE);
        Ok(())
    }

    fn take_iost(&mut self, index: u16) -> Result<u32, SasHwError> {
        let Some((address, cells)) = fresh_iost_entry(index) else { return Ok(0) };
        let transferred = cells[TRANSFERRED_WORD].read();
        cells[0].write(0);
        mips::dcache_writeback_invalidate_range(address, IOST_HARDWARE_SIZE);
        flush_iost(index)?;
        Ok(transferred)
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
        wait("sgl ref", COMMAND_TIMEOUT_US, &mut || command.read() & SG_COMMAND_BUSY == 0)?;
        Ok(slot)
    }

    fn write_smp_body(&mut self, body: &[u8]) -> u32 {
        let len = body.len().min(SMP_TX_BODY_SIZE);
        self.smp_tx.0[..len].copy_from_slice(&body[..len]);
        mips::dcache_writeback_invalidate_range(start_of(&self.smp_tx.0), SMP_TX_BODY_SIZE as u32);
        let [address, _] = bst_entry(start_of(&self.smp_tx.0));
        address
    }

    fn send(&mut self, port: PortId, frame: &Slot) -> Result<(), SasHwError> {
        let queue = QueueId::sas_send(port);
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

    fn take_frame(&mut self, header: u32, kind: RxFrameKind, frame: &mut ReceivedFrame) -> bool {
        // An address that is not ours must not get into the free list.
        let header = header & ELEMENT_MASK;
        let Some(offset) = self.element_offset(QueueId::SAS_HEADERS, header) else { return false };
        let read_word = |at: u32| cells(offset + at, 1).first().map_or(0, ReadWrite::read);
        let parsed = FrameHeader::parse([read_word(0), read_word(4)], kind);
        let mut last = read_word(FrameHeader::PREFIX);
        let buffer =
            parsed.buffer.and_then(|element| Some((element, self.element_offset(QueueId::SAS_BUFFERS, element)?)));
        let source = match parsed.payload {
            FramePayload::Inline => Some(offset + FrameHeader::INLINE),
            FramePayload::Buffer => buffer.map(|(_, place)| place),
            FramePayload::None => None,
        };
        let is_whole = source.is_some() || parsed.payload == FramePayload::None;
        let payload = frame.start(&parsed, last.to_le_bytes());
        if let Some(source) = source {
            let words = cells(source, payload.len().div_ceil(4));
            for (place, cell) in payload.chunks_mut(4).zip(words) {
                last = cell.read();
                place.copy_from_slice(&last.to_le_bytes()[..place.len()]);
            }
        }
        // As in `next_event`: the memory is given back only after it has been read. Whenever `hdr[1]` bit 31 is set,
        // the attached `0x7f` buffer is always returned to queue `0x7f` (even if bit 30 is 0 or the frame is IDENTIFY).
        mips::complete_load(last);
        if let Some((element, _)) = buffer {
            periph::gsm_queue(QueueId::SAS_BUFFERS, QueueOp::Free).write(element);
        }
        periph::gsm_queue(QueueId::SAS_HEADERS, QueueOp::Free).write(header);
        is_whole
    }

    fn log_address(&self, slot: u8) -> u32 {
        let Some(buf) = self.logs.0.get(usize::from(slot)) else { return 0 };
        let [address, _] = bst_entry(start_of(buf));
        address
    }

    fn read_log(&mut self, slot: u8, log: &mut [u8; NCQ_LOG_SIZE]) {
        let Some(source) = self.logs.0.get_mut(usize::from(slot)) else { return };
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
        fresh_iost_entry(index).map_or(0, |(_, cells)| (cells[SPACE_WORD].read() & SPACE_MASK) as u8)
    }

    fn diagnose_timeout(&mut self, _port: PortId, phy: Option<PhyId>, itct: ItctTag, iost: IostTag) {
        // The command still belongs to the hardware, so its copy of the entry is not flushed.
        if let Some((_, cells)) = fresh_iost_entry(iost.index()) {
            log_entry("IOST ", iost.index(), cells, 4);
        }
        log_entry("ITCT ", itct.index(), itct_cells(itct), 5);
        let Some(phy) = phy else { return };
        let regs = periph::sas_phy(phy);
        let state =
            [regs.current_iost.read(), regs.current_itct.read(), regs.sspa_state.read(), regs.event_status.read()];
        log_hex_words("PHY", u32::from(phy.number()), &state);
        for base in [0u32, 3] {
            let mut sm = [0u32; 6];
            for i in 0..3u32 {
                let m = base + i;
                // `aap2.mem` `0x80347730..0x80347748`, `firmware.stp` `0x8087a590..0x8087a5ac`.
                regs.sequencer_index.write(m);
                regs.sequencer_index.write(SEQUENCER_READ | m);
                let _ = time::wait_until(COMMAND_TIMEOUT_US, || regs.sequencer_index.read() & SEQUENCER_READ == 0);
                sm[(i * 2) as usize] = regs.sequencer_data[0].read();
                sm[(i * 2 + 1) as usize] = regs.sequencer_data[1].read();
            }
            log_hex_words("SM", base, &sm);
        }
    }

    fn log_event(&mut self, line: &mut LineBuf) {
        log::event(line);
    }
}

/// Waits for a register with a limit.
#[inline(never)]
fn wait(what: &'static str, timeout_us: u32, done: &mut dyn FnMut() -> bool) -> Result<(), SasHwError> {
    if time::wait_until(timeout_us, done) { Ok(()) } else { Err(SasHwError::Timeout(what)) }
}

/// Makes the counters of a PHY readable, or clears them after a 2 in the same register.
fn latch_counters(registers: &PhyRegisters) -> Result<(), SasHwError> {
    let latch = &registers.counter_latch;
    latch.write(1);
    wait("counters", COMMAND_TIMEOUT_US, &mut || latch.read() & 1 == 0)
}

/// Returns the address of a buffer in the DDR2 as the CPU sees it.
fn start_of<T>(buffer: &T) -> u32 {
    (&raw const *buffer) as usize as u32
}
