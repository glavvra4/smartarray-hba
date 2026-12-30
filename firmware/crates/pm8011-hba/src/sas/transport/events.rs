//! The events of the IMQ: what each means for its command, its device and its PHY.

use pm8011_boot::line::LineBuf;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::PhyProtocol;

use super::{ATA_FAILED, EVENTS_IN_CHIP, SasTransport, index, port_index};
use crate::bus::DmaEngine;
use crate::sas::frame::{Event, EventKind, FIS_SET_DEVICE_BITS, RxFrameKind, device_fis};
use crate::sas::iost::{ActiveCommand, CommandKind};
use crate::sas::itct::ItctTag;
use crate::sas::phy::{PhyState, SasHw};
use crate::transport::TransportOutcome;

/// The status of the event of a stuck slot that the stock firmware handles.
const SLOT_IS_STUCK: u32 = 1;

impl<H: SasHw> SasTransport<'_, H> {
    pub(super) fn handle(&mut self, words: [u32; 4], now_ms: u64, dma: &mut impl DmaEngine) {
        let event = Event::parse(words);
        let has_frame = self.take_frame(&event);
        if let Some(name) = event.kind.error_name() {
            if event.kind == EventKind::Unknown {
                self.log_unknown_error(event.phy, words[0], event.raw_status);
            } else {
                self.log_error(name, event.phy, event.detail);
            }
        }
        match event.kind {
            // Non-terminal/informational event (`aap2.mem` `0x803496c0`, `0x8034b9a4`): `0x7e`/`0x7f` slots have
            // already been freed above; keep waiting for the final completion event.
            EventKind::Ignored => self.note_ignored(&event, words, has_frame),
            EventKind::Received if has_frame => {
                if !self.frame.is_identify() && self.is_any_discovery_active() {
                    self.log_stray("IMQ: rx? phy=", &event, has_frame);
                }
                self.receive(&event, now_ms, dma);
            }
            EventKind::Received => {}
            EventKind::Deferred => self.defer(&event),
            EventKind::ProtocolError { is_ata } => {
                if self.command_of(&event).is_some_and(|command| command.is_ata() == is_ata) {
                    self.complete_as(EventKind::TransferError, &event, has_frame, now_ms, dma);
                } else {
                    self.note_ignored(&event, words, has_frame);
                }
            }
            EventKind::PhyAborted => self.reset_phy_transport(event.phy),
            EventKind::RecoveryAborted => {
                self.clear_recovery_mark(&event);
                self.reset_phy_transport(event.phy);
            }
            EventKind::RecoveryFailed { continues } => {
                self.clear_recovery_mark(&event);
                let reads_log =
                    self.command_of(&event).is_some_and(|command| matches!(command.kind, CommandKind::ReadLog));
                // The recovery cannot go on without its log, whatever the sequencer still says about the read.
                if continues && !reads_log {
                    self.defer(&event);
                } else {
                    self.complete_as(EventKind::TransferError, &event, has_frame, now_ms, dma);
                }
            }
            EventKind::DeviceBits { is_error } => {
                if has_frame && self.frame.bytes().first() == Some(&FIS_SET_DEVICE_BITS) {
                    self.receive(&event, now_ms, dma);
                } else if is_error {
                    self.complete_as(EventKind::AtaError, &event, has_frame, now_ms, dma);
                } else {
                    self.note_ignored(&event, words, has_frame);
                }
            }
            EventKind::SequencerFault => self.restart(event.phy, StatusCode::Aborted, None, now_ms),
            EventKind::StuckSlot { element, status } => self.free_stuck_slot(element, status, event.detail, now_ms),
            EventKind::Good
            | EventKind::Response
            | EventKind::SmpResponse
            | EventKind::AtaError
            | EventKind::TransferError
            | EventKind::Unknown => self.complete(&event, has_frame, now_ms, dma),
        }
    }

    /// Copies the frame of an event, if it has one, and gives its memory back.
    fn take_frame(&mut self, event: &Event) -> bool {
        let kind = self.rx_frame_kind(event);
        event.header.is_some_and(|header| self.hw.take_frame(header, kind, &mut self.frame))
    }

    /// Returns how the frame of an event is laid out. When the event itself does not tell, its command or its device
    /// does: the header of a FIS from behind an expander looks like that of an SSP response.
    fn rx_frame_kind(&self, event: &Event) -> RxFrameKind {
        match event.kind {
            EventKind::SmpResponse => RxFrameKind::SmpResponse,
            EventKind::Received => RxFrameKind::Unsolicited,
            EventKind::AtaError | EventKind::DeviceBits { .. } => RxFrameKind::SataFis,
            EventKind::Response => RxFrameKind::SspResponse,
            EventKind::Good
            | EventKind::TransferError
            | EventKind::Deferred
            | EventKind::ProtocolError { .. }
            | EventKind::PhyAborted
            | EventKind::RecoveryAborted
            | EventKind::RecoveryFailed { .. }
            | EventKind::SequencerFault
            | EventKind::StuckSlot { .. }
            | EventKind::Ignored
            | EventKind::Unknown => {
                let target = event.itct.and_then(|tag| self.memory.targets.get_by_tag(tag));
                let is_ata = self.command_of(event).is_some_and(ActiveCommand::is_ata)
                    || target.is_some_and(|target| target.protocol == PhyProtocol::Sata);
                if is_ata { RxFrameKind::SataFis } else { RxFrameKind::SspResponse }
            }
        }
    }

    /// Ends the command of an event whose meaning came from the command or from the frame.
    fn complete_as(&mut self, kind: EventKind, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        if let Some(name) = kind.error_name() {
            self.log_error(name, event.phy, event.detail);
        }
        self.complete(&Event { kind, ..*event }, has_frame, now_ms, dma);
    }

    /// Returns the command of an event, `None` when it has ended already.
    fn command_of(&self, event: &Event) -> Option<&ActiveCommand> {
        event.iost.and_then(|tag| self.memory.iost.get(tag))
    }

    /// Remembers an error whose command the sequencer has not ended yet. The first one says what has happened.
    fn defer(&mut self, event: &Event) {
        if let Some(command) = event.iost.and_then(|tag| self.memory.iost.get_mut(tag)) {
            command.deferred_error.get_or_insert(event.detail);
        }
    }

    /// Takes the mark of the recovery off the device of an event, if the firmware has set it.
    fn clear_recovery_mark(&mut self, event: &Event) {
        let target = event.itct.and_then(|tag| self.memory.targets.get_by_tag(tag));
        if let Some(target) = target.filter(|target| target.recovery_slot.is_some()).copied() {
            self.hw.set_recovery(target.tag, false);
        }
    }

    /// Gives the slot of a data descriptor back and ends its command.
    fn free_stuck_slot(&mut self, element: u32, status: u32, detail: u32, now_ms: u64) {
        let mut line = LineBuf::new();
        line.put_hex_field("IMQ: slot 0x", element);
        let Some(slot) = self.hw.stuck_slot(element) else {
            self.hw.log_event(line.put_str(" has no queue"));
            return;
        };
        let command = self.memory.iost.get(slot.iost).copied();
        let Some(command) = command.filter(|_| status == SLOT_IS_STUCK) else {
            line.put_hex_field(" tag 0x", u32::from(slot.iost.raw())).put_str(" has no command");
            self.hw.log_event(&mut line);
            self.hw.free_stuck_slot(element, slot.space);
            return;
        };
        let space = self.hw.data_space(slot.iost.index());
        self.hw.free_stuck_slot(element, space);
        let outcome = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail };
        // The read of the log has no result: the command whose error it is about has one.
        let outcome = (!matches!(command.kind, CommandKind::ReadLog)).then_some(outcome);
        if self.port_is_expander(command.port_id) {
            let _ = self.end_behind_expander(command.port_id, slot.iost, outcome, now_ms);
        } else {
            let failed = outcome.map(|outcome| (slot.iost, outcome));
            self.teardown_all_phys_of_port(command.port_id, StatusCode::Aborted, failed, now_ms);
        }
    }

    /// Takes a frame that no command has asked for: IDENTIFY, initial D2H FIS, or unsolicited Set Device Bits.
    fn receive(&mut self, event: &Event, now_ms: u64, dma: &mut impl DmaEngine) {
        let phy = event.phy;
        let target_tag = self.resolve_unsolicited_target(event);
        let is_sata = target_tag
            .and_then(|tag| self.memory.targets.get_by_tag(tag))
            .is_some_and(|t| t.protocol == PhyProtocol::Sata);
        let fis = if self.frame.is_identify() { None } else { device_fis(self.frame.bytes()) };
        let Some((target_tag, fis)) = target_tag.zip(fis).filter(|(_, fis)| is_sata && fis[0] == FIS_SET_DEVICE_BITS)
        else {
            return self.attach(phy, now_ms);
        };
        let has_failed = fis[2] & ATA_FAILED != 0;
        let name = if has_failed { "AtaError" } else { "SetDeviceBits" };
        self.log_error(name, phy, u32::from(u16::from_le_bytes([fis[2], fis[3]])));
        if has_failed {
            if matches!(event.kind, EventKind::DeviceBits { .. }) {
                self.reset_phy_transport(phy);
            }
            self.fail_queue(target_tag, phy, None, fis, now_ms, dma);
        }
    }

    pub(super) fn resolve_unsolicited_target(&self, event: &Event) -> Option<ItctTag> {
        if let Some(tag) = event.itct
            && self.memory.targets.get_by_tag(tag).is_some()
        {
            return Some(tag);
        }
        let port_id = self.phys[index(event.phy)].port()?;
        Some(self.ports[port_index(port_id)]?.root_itct)
    }

    /// Drains the events that are left in IMQ without handling commands, and returns their frames and stuck slots.
    ///
    /// Returns the bitmask of `Down` PHYs whose frame was dropped: no device sends its initial frame twice, so the
    /// caller restarts those PHYs after draining.
    pub(super) fn drop_events(&mut self) -> u8 {
        let mut dropped_down = 0_u8;
        for _ in 0..EVENTS_IN_CHIP {
            let Some(words) = self.hw.next_event() else { break };
            let event = Event::parse(words);
            let has_frame = self.take_frame(&event);
            if let EventKind::StuckSlot { element, .. } = event.kind
                && let Some(slot) = self.hw.stuck_slot(element)
            {
                self.hw.free_stuck_slot(element, slot.space);
            }
            if has_frame && self.phys[index(event.phy)].state == PhyState::Down {
                dropped_down |= 1_u8 << event.phy.number();
            }
        }
        dropped_down
    }
}
