//! The errors of NCQ: the whole queue of a device ends, and its log names the command that has failed.

use pm8011_pac::sas::PhyId;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{FIS_SIZE, PhyProtocol};

use super::completion::{Dropped, fis_outcome, pass_fis};
use super::launch::Outgoing;
use super::{OK, SasTransport, index, port_index};
use crate::bus::DmaEngine;
use crate::sas::frame::{Event, NCQ_LOG_SIZE, blamed_command, device_fis};
use crate::sas::iost::{Access, ActiveCommand, CommandKind, Data, IostKind, IostTag, Place};
use crate::sas::itct::ItctTag;
use crate::sas::phy::{Recovery, SasHw};

/// How long a device may take to send the log of the errors of NCQ.
const READ_LOG_TIMEOUT_MS: u64 = 5000;

impl<H: SasHw> SasTransport<'_, H> {
    pub(super) fn clear_target_ncq_state(&mut self, tag: ItctTag) {
        if let Some(target) = self.memory.targets.get_mut(tag.index()) {
            target.ncq_error_pending = false;
            if let Some(slot) = target.recovery_slot.take() {
                self.recoveries[usize::from(slot)] = None;
            }
        }
        self.hw.set_recovery(tag, false);
    }

    pub(super) fn direct_recovery_target(&self, phy: PhyId) -> Option<ItctTag> {
        let port_id = self.phys[index(phy)].port()?;
        let port = self.ports[port_index(port_id)]?;
        if port.protocol == PhyProtocol::SasExpander {
            return None;
        }
        let target = self.memory.targets.get(port.root_itct.index())?;
        target.recovery_slot.map(|_| target.tag)
    }

    /// Handles an error of a SATA/STP device that names no command: it concerns the whole queue.
    pub(super) fn fail_unnamed(&mut self, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let Some(target_tag) = self.resolve_unsolicited_target(event) else { return };
        let fis = if has_frame { device_fis(self.frame.bytes()) } else { None };
        if let Some(fis) = fis {
            self.fail_queue(target_tag, event.phy, None, fis, now_ms, dma);
        } else if event.opcode() != 3
            // The stock firmware drops an error of the opcode 3 with neither a frame nor a command (`0x8034af3c`).
            && self.queued(target_tag).next().is_some()
            && let Some(target) = self.memory.targets.get(target_tag.index()).copied()
        {
            if self.port_is_expander(target.port_id) {
                let _ = self.abort_target(target.port_id, target_tag, &Dropped::Queue, None, &[], now_ms);
                self.clear_target_ncq_state(target_tag);
            } else {
                self.restart(event.phy, StatusCode::Aborted, None, now_ms);
            }
        }
    }

    /// Handles an error of NCQ for one SATA/STP target (direct or behind an expander).
    pub(super) fn fail_queue(
        &mut self,
        target_tag: ItctTag,
        phy: PhyId,
        named: Option<(IostTag, u32)>,
        fis: [u8; FIS_SIZE],
        now_ms: u64,
        dma: &mut impl DmaEngine,
    ) {
        let command = named.and_then(|(tag, residual)| Some((tag, residual, *self.memory.iost.get(tag)?)));
        let Some((first, _)) = self.queued(target_tag).next() else { return };
        let recovers = match &command {
            Some((_, _, command)) => command.recovers(),
            None => self.queued(target_tag).any(|(_, command)| command.recovers()),
        };
        let Some(target) = self.memory.targets.get(target_tag.index()).copied() else { return };
        if target.recovery_slot.is_some() {
            return;
        }
        for phy in PhyId::ALL {
            // Any lane of a wide port may have the connection, not only the one of the event.
            if self.is_active_on(target.port_id, phy) {
                self.hw.release_target_connection(phy, target_tag);
            }
        }
        if !recovers {
            if let Some(t) = self.memory.targets.get_mut(target_tag.index()) {
                t.ncq_error_pending = true;
            }
            let aborted = match command {
                Some((tag, residual, command)) => {
                    let outcome = pass_fis(&command, StatusCode::DeviceError, residual, &fis, dma);
                    self.abort_target(target.port_id, target_tag, &Dropped::Queue, Some((tag, outcome)), &[tag], now_ms)
                }
                None => {
                    let outcome = fis_outcome(&fis, StatusCode::DeviceError, 0, 0);
                    self.abort_target(target.port_id, target_tag, &Dropped::Queue, Some((first, outcome)), &[], now_ms)
                }
            };
            if aborted {
                self.hw.set_recovery(target_tag, false);
            }
            return;
        }
        let Some(slot) = self.recoveries.iter().position(Option::is_none).map(|i| i as u8) else {
            return self.give_recovery_up(target_tag, StatusCode::Aborted, now_ms, dma);
        };
        let named = command.map(|(tag, residual, _)| (tag, fis_outcome(&fis, StatusCode::DeviceError, residual, 0)));
        self.recoveries[usize::from(slot)] = Some(Recovery { target: target_tag, fis, named });
        if let Some(t) = self.memory.targets.get_mut(target_tag.index()) {
            t.recovery_slot = Some(slot);
        }
        self.log_recovery(phy, "start");
        self.hw.set_recovery(target_tag, true);
        let place = Place::Ddr(self.hw.log_address(slot));
        let data = Data::Transfer { access: Access::Read, length: NCQ_LOG_SIZE as u32, place };
        let read_log = ActiveCommand {
            deadline_ms: Some(now_ms + READ_LOG_TIMEOUT_MS),
            ..ActiveCommand::new(target.port_id, target_tag, CommandKind::ReadLog)
        };
        if self.launch(target_tag, read_log, IostKind::Stp, data, &Outgoing::ReadLog).is_err() {
            self.give_recovery_up(target_tag, StatusCode::Aborted, now_ms, dma);
        }
    }

    /// Ends the queue of a device by its log: one command has failed, the host has to send the others again.
    pub(super) fn end_recovery(
        &mut self,
        target_tag: ItctTag,
        phy: PhyId,
        tag: IostTag,
        detail: u32,
        now_ms: u64,
        dma: &mut impl DmaEngine,
    ) {
        let Some(target) = self.memory.targets.get(target_tag.index()).copied() else { return };
        let Some(slot) = target.recovery_slot else { return };
        let mut log = [0; NCQ_LOG_SIZE];
        self.hw.read_log(slot, &mut log);
        let blamed = blamed_command(&log).and_then(|(ncq_tag, fis)| {
            let (tag, command) = self.queued(target_tag).find(|(_, command)| command.ncq_tag() == Some(ncq_tag))?;
            Some((tag, *command, fis))
        });
        let Some((blamed, command, fis)) = blamed else {
            return self.give_recovery_up(target_tag, StatusCode::Aborted, now_ms, dma);
        };
        let named = self.recoveries[usize::from(slot)].and_then(|r| r.named);
        let residual = match named {
            Some((named_tag, outcome)) if named_tag == blamed => Ok(outcome.residual),
            _ => self.take_residual(blamed, &command, detail),
        };
        let outcome = match residual {
            Ok(residual) => pass_fis(&command, StatusCode::DeviceError, residual, &fis, dma),
            Err(outcome) => {
                if self.port_is_expander(target.port_id) {
                    let _ = self.abort_target(
                        target.port_id,
                        target_tag,
                        &Dropped::Queue,
                        Some((blamed, outcome)),
                        &[blamed],
                        now_ms,
                    );
                    self.clear_target_ncq_state(target_tag);
                } else {
                    self.restart(phy, StatusCode::Aborted, Some((blamed, outcome)), now_ms);
                }
                return;
            }
        };
        self.finish(tag, OK);
        let taken = [blamed, named.map_or(blamed, |(t, _)| t)];
        if self.abort_target(target.port_id, target_tag, &Dropped::Queue, Some((blamed, outcome)), &taken, now_ms) {
            self.clear_target_ncq_state(target_tag);
            self.log_recovery(phy, "ok");
        }
    }

    /// Gives up NCQ recovery for `target_tag`: on direct SATA restarts the PHY, on expander STP aborts only this
    /// target's queue without disturbing sibling drives.
    pub(super) fn give_recovery_up(
        &mut self,
        target_tag: ItctTag,
        status: StatusCode,
        now_ms: u64,
        dma: &mut impl DmaEngine,
    ) {
        let Some(target) = self.memory.targets.get(target_tag.index()).copied() else { return };
        let recovery = target.recovery_slot.and_then(|slot| self.recoveries[usize::from(slot)]);
        let failed = recovery.and_then(|Recovery { fis, named, .. }| {
            let (tag, outcome) = named?;
            let command = self.memory.iost.get(tag)?;
            Some((tag, pass_fis(command, outcome.status, outcome.residual, &fis, dma)))
        });
        if self.port_is_expander(target.port_id) {
            let _ = self.abort_target(target.port_id, target_tag, &Dropped::All, failed, &[], now_ms);
            self.clear_target_ncq_state(target_tag);
        } else {
            self.teardown_all_phys_of_port(target.port_id, status, failed, now_ms);
        }
    }
}
