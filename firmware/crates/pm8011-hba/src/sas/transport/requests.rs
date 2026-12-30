//! The commands of the host: what each may ask for and how it starts.

use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::queue::{Direction, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::{
    MAX_PHYS, PhyAction, PhyControlCmd, PhyInfoTable, PhyProtocol, SMP_MAX_INLINE_REQUEST, SMP_MAX_REQUEST_LEN,
    SMP_MIN_REQUEST_LEN, SmpExecCmd, SspExecCmd, SspTmfCmd, StpExecCmd, StpProtocol, TargetEntry, TargetListDetail,
    TargetListHeader, TargetResetAction, TargetResetCmd, TmfFunction, TmfResponse,
};

use super::completion::Dropped;
use super::launch::Outgoing;
use super::{BUSY, INVALID, LINK_DOWN, OK, SasTransport, Started, index, port_index, require};
use crate::bus::DmaEngine;
use crate::command::bare;
use crate::sas::expander::{TargetRecord, smp_phy_control_request};
use crate::sas::frame::READ_LOG_EXT;
use crate::sas::iost::{Access, ActiveCommand, AnswerBuffer, CommandKind, Data, FisReturn, IostKind, Place};
use crate::sas::itct::ItctTag;
use crate::sas::phy::{PhyState, SasHw, StopReason};
use crate::transport::{CommandId, Finished, Request, TransportOutcome};

/// Number of `TargetEntry` records batched into one DMA write during `TARGET_LIST` (512 bytes on stack).
const TARGET_LIST_CHUNK_ENTRIES: usize = 16;

impl<H: SasHw> SasTransport<'_, H> {
    /// Writes the state of all PHYs to the host.
    pub(super) fn phy_info(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let length = PhyInfoTable::SIZE as u32;
        let allowed = Sqe { data_len: length, sgl_addr: sqe.sgl_addr, ..bare(sqe, Direction::FromDevice) };
        require(*sqe == allowed && request.limit.reaches(sqe.sgl_addr, u64::from(length)))?;
        let mut table = PhyInfoTable::zeroed();
        for (phy, entry) in PhyId::ALL.into_iter().zip(&mut table.entries) {
            // Counters that cannot be read are shown as 0: the state of the other PHYs is worth more.
            let counters = self.hw.counters(phy).unwrap_or_default();
            let runtime = &self.phys[index(phy)];
            let port = runtime.port().and_then(|port_id| self.ports[port_index(port_id)].as_ref());
            let is_present = self.present & (1 << phy.number()) != 0;
            *entry = runtime.info(phy, is_present, counters, port, self.hw.receiver_status(phy));
        }
        dma.dma_write_host(sqe.sgl_addr, &table.to_bytes())?;
        Ok(Started::Ended(OK))
    }

    /// Resets, switches or clears a PHY. The commands it drops are reported before this one.
    pub(super) fn phy_control(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = PhyControlCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe { target_id: sqe.target_id, cmd: sqe.cmd, ..bare(sqe, Direction::None) };
        require(*sqe == allowed && command.is_valid())?;
        let action = PhyAction::from_raw(command.action).ok_or(INVALID)?;
        let phy = u8::try_from(sqe.target_id).ok().and_then(PhyId::new).ok_or(INVALID)?;

        let runtime = &mut self.phys[index(phy)];
        let is_disabled = runtime.is_disabled();
        // The PHY has stopped already, and the calibration that it waits for takes the new wish of the host with it.
        let is_held = runtime.pending_recal.is_some() && runtime.stopping.is_none();
        let has_new_rates = command.rate_mask != 0 && command.rate_mask != runtime.rates;
        let restarts = match action {
            PhyAction::ClearCounters => {
                self.hw.clear_counters(phy);
                return Ok(Started::Ended(OK));
            }
            PhyAction::Enable => {
                runtime.failed_6g = 0;
                if has_new_rates {
                    runtime.rates = command.rate_mask;
                }
                // The rates of a PHY that works change only with a new link.
                if has_new_rates && !is_disabled && !is_held && runtime.stopping.is_none() {
                    true
                } else {
                    if let Some(reason) = &mut runtime.stopping {
                        reason.restarts = true;
                    } else if let Some(recal) = &mut runtime.pending_recal {
                        recal.restarts = true;
                    } else if is_disabled {
                        self.start_phy(phy, request.now_ms);
                    }
                    return Ok(Started::Ended(OK));
                }
            }
            PhyAction::LinkReset | PhyAction::HardReset if is_disabled => return Err(LINK_DOWN),
            PhyAction::LinkReset => {
                runtime.failed_6g = 0;
                if has_new_rates {
                    runtime.rates = command.rate_mask;
                }
                true
            }
            PhyAction::HardReset => {
                runtime.failed_6g = 0;
                if has_new_rates {
                    runtime.rates = command.rate_mask;
                }
                let is_sata = runtime
                    .port()
                    .and_then(|port| self.ports[port_index(port)])
                    .is_some_and(|port| port.protocol == PhyProtocol::Sata);
                if !is_sata && matches!(runtime.state, PhyState::Up(_) | PhyState::Attached(..)) {
                    self.hw.send_hard_reset(phy);
                }
                true
            }
            PhyAction::Disable => false,
        };
        if let Some(recal) = self.phys[index(phy)].pending_recal.as_mut().filter(|_| is_held) {
            recal.restarts = restarts;
            self.memory.finished.push(Finished { id: request.id, outcome: OK });
            return Ok(Started::Runs);
        }
        let reason = StopReason { status: StatusCode::Aborted, failed: None, restarts };
        let outcome = match self.stop(phy, reason, request.now_ms) {
            Ok(()) => OK,
            Err(_) => TransportOutcome::from_status(StatusCode::Timeout),
        };
        self.memory.finished.push(Finished { id: request.id, outcome });
        Ok(Started::Runs)
    }

    /// Writes `TargetListHeader` followed by active `TargetEntry` records to the host buffer.
    pub(super) fn target_list(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let allowed = Sqe { data_len: sqe.data_len, sgl_addr: sqe.sgl_addr, ..bare(sqe, Direction::FromDevice) };
        require(
            *sqe == allowed
                && sqe.data_len >= TargetListHeader::SIZE as u32
                && request.limit.reaches(sqe.sgl_addr, u64::from(sqe.data_len)),
        )?;

        let total_targets = self.memory.targets.iter().count();
        let max_entries = (sqe.data_len as usize - TargetListHeader::SIZE) / TargetEntry::SIZE;
        let count = total_targets.min(max_entries);
        let flags = if self.is_any_discovery_active() { TargetListHeader::DISCOVERY_IN_PROGRESS } else { 0 };
        let header = TargetListHeader {
            count: count as u16,
            total_targets: total_targets as u16,
            generation: self.topology_generation,
            flags,
            reserved: 0,
        };
        dma.dma_write_host(sqe.sgl_addr, &header.to_bytes())?;

        let mut chunk = [0_u8; TARGET_LIST_CHUNK_ENTRIES * TargetEntry::SIZE];
        let mut chunk_len = 0_usize;
        let mut offset = TargetListHeader::SIZE as u64;
        for record in self.memory.targets.iter().take(count) {
            let entry = self.target_entry(record);
            chunk[chunk_len..chunk_len + TargetEntry::SIZE].copy_from_slice(&entry.to_bytes());
            chunk_len += TargetEntry::SIZE;
            if chunk_len == chunk.len() {
                dma.dma_write_host(sqe.sgl_addr + offset, &chunk)?;
                offset += chunk_len as u64;
                chunk_len = 0;
            }
        }
        if chunk_len != 0 {
            dma.dma_write_host(sqe.sgl_addr + offset, &chunk[..chunk_len])?;
        }

        let bytes_written = (TargetListHeader::SIZE + count * TargetEntry::SIZE) as u32;
        let detail = TargetListDetail { count: count as u16, total_targets: total_targets as u16 }.to_raw();
        Ok(Started::Ended(TransportOutcome { status: StatusCode::Ok, residual: sqe.data_len - bytes_written, detail }))
    }

    /// Resets one target by ITCT handle (or direct PHY `0..7`) without resetting an expander uplink port.
    ///
    /// A SATA device behind an expander always gets HARD RESET. LINK RESET keeps the STP affiliation of its expander
    /// PHY (SAS-2 10.4.3.10), and the next commands hang; HARD RESET clears it and sends the same COMRESET.
    pub(super) fn target_reset(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = TargetResetCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe { target_id: sqe.target_id, cmd: sqe.cmd, ..bare(sqe, Direction::None) };
        require(*sqe == allowed && command.is_valid())?;
        let action = TargetResetAction::from_raw(command.action).ok_or(INVALID)?;
        let target = self.target(sqe.target_id)?;

        if target.is_direct {
            let Some(port) = self.ports[port_index(target.port_id)] else {
                return Err(LINK_DOWN);
            };
            let mut outcome = OK;
            for phy in PhyId::ALL {
                if port.phy_mask & (1 << phy.number()) == 0 {
                    continue;
                }
                if action == TargetResetAction::HardReset && target.protocol != PhyProtocol::Sata {
                    self.hw.send_hard_reset(phy);
                }
                let reason = StopReason { status: StatusCode::Aborted, failed: None, restarts: true };
                if self.stop(phy, reason, request.now_ms).is_err() {
                    outcome = TransportOutcome::from_status(StatusCode::Timeout);
                }
            }
            self.memory.finished.push(Finished { id: request.id, outcome });
            return Ok(Started::Runs);
        }

        // Expander-attached target: abort ONLY this target's commands while port BDMA is paused, clear NCQ recovery
        // state for this target, then issue inline `SMP PHY CONTROL` to its parent expander.
        let parent = *self.memory.targets.get(target.parent_handle).ok_or(LINK_DOWN)?;
        let Ok(paused_mask) = self.pause_port_bdma(target.port_id) else {
            return Err(TransportOutcome::from_status(StatusCode::Timeout));
        };
        self.end_dropped(target.tag, &Dropped::All, None, &[]);
        self.clear_target_ncq_state(target.tag);
        self.resume_port_bdma(paused_mask);

        let action = if target.protocol == PhyProtocol::Sata { TargetResetAction::HardReset } else { action };
        let smp_req = smp_phy_control_request(target.expander_phy_id, action);
        let active = new_command(request, parent.port_id, parent.tag, CommandKind::ResetSmp { target: target.tag });
        match self.launch(parent.tag, active, IostKind::Management, Data::None, &Outgoing::SmpInline(&smp_req)) {
            Ok(started) => Ok(started),
            Err(outcome) => {
                // Keep aborted commands strictly ordered before the failed TARGET_RESET completion.
                self.memory.finished.push(Finished { id: request.id, outcome });
                Ok(Started::Runs)
            }
        }
    }

    /// Sends a FIS to a SATA/STP device (direct-attach or behind an expander).
    pub(super) fn stp_exec(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = StpExecCmd::from_bytes(&sqe.cmd);
        require(command.is_valid())?;
        let protocol = StpProtocol::from_raw(command.protocol).ok_or(INVALID)?;
        let flags = SqeFlags::from_raw(sqe.flags).ok_or(INVALID)?;
        let has_data = matches!(protocol, StpProtocol::Pio | StpProtocol::Dma | StpProtocol::Ncq);
        let ncq_tag = (protocol == StpProtocol::Ncq).then_some(command.ncq_tag);
        require(has_data || flags.direction() == Direction::None)?;
        require(flags.is_ncq() == ncq_tag.is_some() && ncq_tag.is_none_or(|tag| command.fis[12] >> 3 == tag))?;
        let answer = answer_buffer(request, u32::from(command.aux_len))?;

        let target = self.target(sqe.target_id)?;
        require(target.protocol == PhyProtocol::Sata)?;
        require(ncq_tag.is_none() || self.queued(target.tag).all(|(_, other)| other.ncq_tag() != ncq_tag))?;
        if !is_ata_reset(protocol) && !self.accepts_ata(target.tag, ncq_tag.is_some()) {
            return Err(BUSY);
        }
        let (data, list) = self.place_data(request, dma)?;
        let fis_return = if command.stp_flags & StpExecCmd::RETURN_D2H_ALWAYS == 0 {
            FisReturn::OnError
        } else if protocol == StpProtocol::Pio && flags.direction() == Direction::FromDevice {
            // SATA 3.x §11.7: PIO Data-In ends with PIO Setup + Data FIS and no trailing Register D2H FIS on success.
            FisReturn::BestEffort
        } else {
            FisReturn::Required
        };
        let recovers = command.stp_flags & StpExecCmd::READ_LOG_EXT_RECOVERY != 0;
        // Without the bit C the FIS carries the control register, not a command.
        let is_read_log = command.fis[1] & 0x80 != 0 && command.fis[2] == READ_LOG_EXT;
        let reads_error_log = target.ncq_error_pending && has_data && is_read_log;
        let is_srst = matches!(protocol, StpProtocol::SrstAssert | StpProtocol::SrstDeassert);
        let ncq_recovery = reads_error_log || (target.ncq_error_pending && is_srst);
        let resets_device = matches!(protocol, StpProtocol::DeviceReset | StpProtocol::SrstDeassert);
        let kind = CommandKind::Stp { ncq_tag, fis_return, recovers, reads_error_log, resets_device };
        let iost_kind = if fis_return != FisReturn::OnError { IostKind::StpWithFis } else { IostKind::Stp };
        let active = ActiveCommand { list, answer, ..new_command(request, target.port_id, target.tag, kind) };
        self.launch(target.tag, active, iost_kind, data, &Outgoing::Stp { command: &command, protocol, ncq_recovery })
    }

    /// Sends a SCSI command to a SAS device (direct-attach or behind an expander).
    pub(super) fn ssp_exec(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = SspExecCmd::from_bytes(&sqe.cmd);
        let flags = SqeFlags::from_raw(sqe.flags).ok_or(INVALID)?;
        require(command.is_valid() && !flags.is_ncq())?;
        let answer = answer_buffer(request, u32::from(command.aux_len))?;

        let target = self.target(sqe.target_id)?;
        require(target.protocol == PhyProtocol::SasSsp)?;
        let (data, list) = self.place_data(request, dma)?;
        let kind = CommandKind::Ssp { lun: command.lun };
        let active = ActiveCommand { list, answer, ..new_command(request, target.port_id, target.tag, kind) };
        self.launch(target.tag, active, IostKind::Ssp, data, &Outgoing::Ssp(&command))
    }

    /// Sends a task management function to a SAS device (direct-attach or behind an expander).
    pub(super) fn ssp_tmf(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = SspTmfCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe { target_id: sqe.target_id, cmd: sqe.cmd, ..bare(sqe, Direction::None) };
        require(*sqe == allowed && command.is_valid())?;
        let function = TmfFunction::from_raw(command.function).ok_or(INVALID)?;

        let target = self.target(sqe.target_id)?;
        require(target.protocol == PhyProtocol::SasSsp)?;
        let id = function.has_managed_tag().then_some(CommandId { tag: command.managed_tag, ..request.id });
        let is_managed = |other: &ActiveCommand| id.is_some() && other.id == id && other.itct == target.tag;
        let managed = self.memory.iost.iter().find(|(_, other)| is_managed(other)).map(|(tag, _)| tag);
        if id.is_some() && managed.is_none() {
            // The command has ended while the host was asking: there is nothing left to manage.
            return Ok(Started::Ended(TransportOutcome { detail: TmfResponse::Complete as u32, ..OK }));
        }
        let kind = CommandKind::Tmf { function, lun: command.lun, managed };
        let active = new_command(request, target.port_id, target.tag, kind);
        let frame = Outgoing::Task { lun: &command.lun, function, managed };
        self.launch(target.tag, active, IostKind::Management, Data::None, &frame)
    }

    /// Sends an inline (`4..=52` B) or indirect DDR (`53..=1028` B) SMP request to a root or cascaded expander.
    pub(super) fn smp_exec(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = SmpExecCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe {
            target_id: sqe.target_id,
            data_len: sqe.data_len,
            sgl_addr: sqe.sgl_addr,
            aux_addr: sqe.aux_addr,
            cmd: sqe.cmd,
            ..bare(sqe, Direction::Bidirectional)
        };
        let req_len = sqe.data_len as usize;
        require(
            *sqe == allowed
                && command.is_valid()
                && (SMP_MIN_REQUEST_LEN..=SMP_MAX_REQUEST_LEN).contains(&req_len)
                && request.limit.reaches(sqe.sgl_addr, u64::from(sqe.data_len)),
        )?;
        let answer = answer_buffer(request, command.resp_len)?;

        let target = self.target(sqe.target_id)?;
        require(target.protocol == PhyProtocol::SasExpander)?;
        let is_indirect = req_len > SMP_MAX_INLINE_REQUEST;
        if is_indirect && self.has_indirect_smp() {
            return Err(BUSY);
        }

        let mut buffer = [0_u8; SMP_MAX_REQUEST_LEN];
        let body = &mut buffer[..req_len];
        dma.dma_read_host(sqe.sgl_addr, body)?;

        let active = ActiveCommand {
            answer,
            ..new_command(request, target.port_id, target.tag, CommandKind::Smp { is_indirect })
        };
        if !is_indirect {
            self.launch(target.tag, active, IostKind::Management, Data::None, &Outgoing::SmpInline(body))
        } else {
            let ddr_phys = self.hw.write_smp_body(&body[4..]);
            let data =
                Data::Transfer { access: Access::Write, length: (req_len - 4) as u32, place: Place::Ddr(ddr_phys) };
            let header = [body[0], body[1], body[2], body[3]];
            self.launch(
                target.tag,
                active,
                IostKind::Management,
                data,
                &Outgoing::SmpIndirect { header, total_len: req_len },
            )
        }
    }

    /// Resolves `target_id`: `0..8` maps to a direct HBA PHY's port root target, `>= 8` maps to any active ITCT handle
    /// (both direct-attach and expander-attached).
    fn target(&self, target_id: u16) -> Result<TargetRecord, TransportOutcome> {
        let record = if target_id < MAX_PHYS as u16 {
            let phy = PhyId::ALL[usize::from(target_id)];
            let port_id = self.phys[index(phy)].port().ok_or(LINK_DOWN)?;
            let port = self.ports[port_index(port_id)].ok_or(LINK_DOWN)?;
            *self.memory.targets.get(port.root_itct.index()).ok_or(LINK_DOWN)?
        } else {
            *self.memory.targets.get(target_id).ok_or(LINK_DOWN)?
        };
        let is_busy = !self.port_has_active_phy(record.port_id) || record.recovery_slot.is_some();
        if is_busy { Err(BUSY) } else { Ok(record) }
    }

    /// Builds a wire [`TargetEntry`] from an internal [`TargetRecord`].
    fn target_entry(&self, record: &TargetRecord) -> TargetEntry {
        let parent_phy_mask = self.ports[port_index(record.port_id)].map_or(0, |port| port.phy_mask);
        let mut flags = if record.is_direct { TargetEntry::DIRECT_ATTACH } else { TargetEntry::BEHIND_EXPANDER };
        if record.protocol == PhyProtocol::Sata {
            flags |= TargetEntry::NCQ_CAPABLE;
        }
        TargetEntry {
            itct_handle: record.tag.index(),
            protocol: record.protocol as u8,
            link_rate: record.link_rate as u8,
            port_id: record.port_id.number(),
            parent_phy_mask,
            expander_phy_id: record.expander_phy_id,
            flags,
            sas_addr: record.sas_addr,
            parent_sas_addr: record.parent_sas_addr,
            parent_handle: record.parent_handle,
            reserved: [0; 6],
        }
    }

    fn has_indirect_smp(&self) -> bool {
        self.memory.iost.iter().any(|(_, cmd)| matches!(cmd.kind, CommandKind::Smp { is_indirect: true }))
    }

    /// Returns whether a SATA/STP target may get one more command: either queued or one non-queued command at a time.
    fn accepts_ata(&self, itct: ItctTag, is_queued: bool) -> bool {
        let mut others = self.memory.iost.iter().filter(|(_, command)| command.itct == itct);
        others.all(|(_, command)| is_queued && command.ncq_tag().is_some())
    }
}

/// Returns whether a protocol resets the device: such a frame goes out whatever the device works on.
const fn is_ata_reset(protocol: StpProtocol) -> bool {
    match protocol {
        StpProtocol::SrstAssert | StpProtocol::SrstDeassert | StpProtocol::DeviceReset => true,
        StpProtocol::NonData | StpProtocol::Pio | StpProtocol::Dma | StpProtocol::Ncq => false,
    }
}

/// Returns the second buffer of a command.
fn answer_buffer(request: &Request<'_>, length: u32) -> Result<AnswerBuffer, TransportOutcome> {
    let address = request.sqe.aux_addr;
    require(length == 0 || request.limit.reaches(address, u64::from(length)))?;
    Ok(AnswerBuffer { address, length })
}

/// Returns a command of the host without data.
fn new_command(request: &Request<'_>, port_id: PortId, itct: ItctTag, kind: CommandKind) -> ActiveCommand {
    let has_limit = request.timeout_ms != 0;
    ActiveCommand {
        id: Some(request.id),
        deadline_ms: has_limit.then(|| request.now_ms + u64::from(request.timeout_ms)),
        ..ActiveCommand::new(port_id, itct, kind)
    }
}
