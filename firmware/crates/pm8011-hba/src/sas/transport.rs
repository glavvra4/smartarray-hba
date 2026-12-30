//! The transport of the disks: `PHY_INFO`, `PHY_CONTROL`, `TARGET_LIST`, `TARGET_RESET`, `STP_EXEC`, `SSP_EXEC`,
//! `SSP_TMF` and `SMP_EXEC` (`docs/protocol.md`) over a [`SasHw`].
//!
//! Supports direct-attach SATA/SAS devices, multi-PHY wide ports (`port_id` `0..7`), built-in asynchronous SAS
//! expander discovery (up to `MAX_TARGETS = 248` targets), inline and indirect DDR SMP frames, and per-target resets
//! without disturbing sibling drives on the same wide port.

use core::mem;

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Direction, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::{
    DataPresent, FIS_REG_D2H, FIS_SIZE, LinkRate, MAX_PHYS, NO_HANDLE, PhyAction, PhyControlCmd, PhyInfoTable,
    PhyProtocol, SMP_MAX_INLINE_REQUEST, SMP_MAX_REQUEST_LEN, SMP_MIN_REQUEST_LEN, SmpExecCmd, SspDetail, SspExecCmd,
    SspTmfCmd, StpDetail, StpExecCmd, StpProtocol, TargetEntry, TargetListDetail, TargetListHeader, TargetResetAction,
    TargetResetCmd, TmfFunction, TmfResponse,
};

use super::expander::{
    CONFIGURING_RETRY_MS, DISCOVERY_SMP_TIMEOUT_MS, DiscoverResult, DiscoveredDevice, DiscoveryPhase, DiscoveryStep,
    ExpanderNode, MAX_CONFIGURING_RETRIES, MAX_ROOT_RG_RETRIES, PortDiscovery, ROOT_RG_RETRY_MS, SMP_REPORT_GENERAL,
    TargetRecord, TargetTable, is_discover_valid, max_link_rate, min_link_rate, parse_discover, parse_report_general,
    smp_discover_request, smp_phy_control_request,
};
use super::frame::{
    Event, EventKind, FIS_SET_DEVICE_BITS, IdentifiedDevice, NCQ_LOG_SIZE, READ_LOG_EXT, ReceivedFrame, Slot,
    SspResponse, Tags, blamed_command, device_fis,
};
use super::iost::{
    Access, ActiveCommand, AnswerBuffer, CommandKind, Data, IOST_COUNT, IostEntry, IostKind, IostPool, IostTag, Place,
};
use super::itct::{ItctDevice, ItctEntry, ItctPool, ItctTag};
use super::phy::{DEFAULT_RATES, PhyRuntime, PhyState, PortRuntime, Recovery, SasHw, SasHwError, StopReason};
use super::sgl::{LIST_SIZE, ListPool, SglList};
use crate::bus::{AlignedBuf, DmaEngine, DmaError};
use crate::command::bare;
use crate::identity::{MAX_DEPTH, MAX_QUEUE_PAIRS, MAX_TRANSFER_BYTES};
use crate::transport::{CommandId, Finished, PhyEvents, Request, Transport, TransportOutcome};

/// How long a PHY may be without a link before it is started again; the first of the hot-plug times of the stock
/// firmware.
const LINK_RETRY_MS: u64 = 2000;
/// How long a device may take to name itself after its link is ready: a disk may send its first FIS only after it has
/// spun up.
const IDENTIFY_TIMEOUT_MS: u64 = 35_000;
/// How long a device may take to send the log of the errors of NCQ.
const READ_LOG_TIMEOUT_MS: u64 = 5000;
/// The most events that are handled in a row.
const MAX_EVENTS: usize = 64;
/// The most events that wait in the chip: the sizes of its two queues for them.
const EVENTS_IN_CHIP: usize = 0x400 + 0x20;
/// The bits ERR and DF of the status of a SATA device.
const ATA_FAILED: u8 = 0x21;
/// The status of the event of a stuck slot that the stock firmware handles.
const SLOT_IS_STUCK: u32 = 1;
/// The most results that wait for the host: one for each command it may have unfinished.
const FINISHED_COUNT: usize = MAX_QUEUE_PAIRS as usize * MAX_DEPTH as usize;
/// Number of `TargetEntry` records batched into one DMA write during `TARGET_LIST` (512 bytes on stack).
const TARGET_LIST_CHUNK_ENTRIES: usize = 16;

/// An entry of [`FinishedQueue`] whose empty state is all zero bytes, so [`SasMemory`] lives in `.bss`.
#[derive(Clone, Copy)]
#[repr(u8)]
enum FinishedSlot {
    Empty = 0,
    Ready(Finished) = 1,
}

impl FinishedSlot {
    fn take(&mut self) -> Option<Finished> {
        match mem::replace(self, Self::Empty) {
            Self::Empty => None,
            Self::Ready(finished) => Some(finished),
        }
    }
}

/// The results that the engine has not taken yet, in the order they came.
struct FinishedQueue {
    items: [FinishedSlot; FINISHED_COUNT],
    head: usize,
    length: usize,
}

impl FinishedQueue {
    const fn new() -> Self {
        Self { items: [FinishedSlot::Empty; FINISHED_COUNT], head: 0, length: 0 }
    }

    /// Adds a result. Only a host that breaks the rule of the rings (8) can fill the queue; it loses the result.
    fn push(&mut self, finished: Finished) {
        if self.length < FINISHED_COUNT {
            self.items[(self.head + self.length) % FINISHED_COUNT] = FinishedSlot::Ready(finished);
            self.length += 1;
        }
    }

    fn pop(&mut self) -> Option<Finished> {
        let finished = self.items[self.head].take()?;
        self.head = (self.head + 1) % FINISHED_COUNT;
        self.length -= 1;
        Some(finished)
    }

    fn clear(&mut self) {
        while self.pop().is_some() {}
    }
}

/// The large tables of a [`SasTransport`]: all-zero empty state so they live in DDR2 `.bss` with zero flash footprint.
pub struct SasMemory {
    iost: IostPool,
    finished: FinishedQueue,
    targets: TargetTable,
    discovery: [PortDiscovery; MAX_PHYS],
}

impl SasMemory {
    /// Returns empty tables.
    pub const fn new() -> Self {
        Self {
            iost: IostPool::new(),
            finished: FinishedQueue::new(),
            targets: TargetTable::new(),
            discovery: [PortDiscovery::new(); MAX_PHYS],
        }
    }
}

impl Default for SasMemory {
    fn default() -> Self {
        Self::new()
    }
}

/// The transport over the SAS block `H`, which has to be set up already.
pub struct SasTransport<'a, H> {
    hw: H,
    present: u8,
    local_sas_addr: u64,
    /// Bits 15:0 of the second word of every ITCT entry ([`super::SasBootConfig::itct_word1_lo`]).
    itct_word1_lo: u16,
    phys: [PhyRuntime; MAX_PHYS],
    ports: [Option<PortRuntime>; MAX_PHYS],
    recoveries: [Option<Recovery>; MAX_PHYS],
    itct: ItctPool,
    lists: ListPool,
    memory: &'a mut SasMemory,
    frame: ReceivedFrame,
    last_tick_ms: u64,
    topology_generation: u32,
    /// The PHYs whose state has changed since [`Transport::take_phy_events`], one bit for each.
    pending_phy_events: u16,
    /// The PHYs that have received a SAS BROADCAST or finished topology discovery since [`Transport::take_phy_events`].
    pending_broadcast_events: u16,
    /// Whether [`SasHw::diagnose_timeout`] has run since the start or the last [`Transport::reset`]: the log is small,
    /// and the first timeout tells the most.
    logged_timeout_diag: bool,
}

impl<'a, H: SasHw> SasTransport<'a, H> {
    /// Starts the PHYs of the mask, or all of them when it is 0, that is not known. `itct_word1_lo` is
    /// [`super::SasBootConfig::itct_word1_lo`] of the board.
    pub fn new(
        mut hw: H,
        memory: &'a mut SasMemory,
        present_mask: u8,
        local_sas_addr: u64,
        itct_word1_lo: u16,
    ) -> Self {
        let present = if present_mask == 0 { 0xff } else { present_mask };
        let mut phys = [const { PhyRuntime::new() }; MAX_PHYS];
        for (phy, runtime) in PhyId::ALL.into_iter().zip(&mut phys) {
            if present & (1 << phy.number()) != 0 {
                hw.start_phy(phy, runtime.rates);
                runtime.state = PhyState::Down;
            }
        }
        Self {
            hw,
            present,
            local_sas_addr,
            itct_word1_lo,
            phys,
            ports: [None; MAX_PHYS],
            recoveries: [None; MAX_PHYS],
            itct: ItctPool::new(),
            lists: ListPool::default(),
            memory,
            frame: ReceivedFrame::new(),
            last_tick_ms: 0,
            topology_generation: 0,
            pending_phy_events: 0,
            pending_broadcast_events: 0,
            logged_timeout_diag: false,
        }
    }

    /// Writes the state of all PHYs to the host.
    fn phy_info(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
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
            *entry = runtime.info(phy, self.present & (1 << phy.number()) != 0, counters, port);
        }
        dma.dma_write_host(sqe.sgl_addr, &table.to_bytes())?;
        Ok(Started::Ended(OK))
    }

    /// Resets, switches or clears a PHY. The commands it drops are reported before this one.
    fn phy_control(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = PhyControlCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe { target_id: sqe.target_id, cmd: sqe.cmd, ..bare(sqe, Direction::None) };
        require(*sqe == allowed && command.is_valid())?;
        let action = PhyAction::from_raw(command.action).ok_or(INVALID)?;
        let phy = u8::try_from(sqe.target_id).ok().and_then(PhyId::new).ok_or(INVALID)?;

        let runtime = &mut self.phys[index(phy)];
        let is_disabled = runtime.state == PhyState::Disabled;
        let has_new_rates = command.rate_mask != 0 && command.rate_mask != runtime.rates;
        let restarts = match action {
            PhyAction::ClearCounters => {
                self.hw.clear_counters(phy);
                return Ok(Started::Ended(OK));
            }
            PhyAction::Enable => {
                if has_new_rates {
                    runtime.rates = command.rate_mask;
                }
                // The rates of a PHY that works change only with a new link.
                if has_new_rates && !is_disabled && runtime.stopping.is_none() {
                    true
                } else {
                    if let Some(reason) = &mut runtime.stopping {
                        reason.restarts = true;
                    } else if is_disabled {
                        self.start_phy(phy, request.now_ms);
                    }
                    return Ok(Started::Ended(OK));
                }
            }
            PhyAction::LinkReset | PhyAction::HardReset if is_disabled => return Err(LINK_DOWN),
            PhyAction::LinkReset => {
                if has_new_rates {
                    runtime.rates = command.rate_mask;
                }
                true
            }
            PhyAction::HardReset => {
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
        let reason = StopReason { status: StatusCode::Aborted, failed: None, restarts };
        let outcome = match self.stop(phy, reason, request.now_ms) {
            Ok(()) => OK,
            Err(_) => TransportOutcome::from_status(StatusCode::Timeout),
        };
        self.memory.finished.push(Finished { id: request.id, outcome });
        Ok(Started::Runs)
    }

    /// Writes `TargetListHeader` followed by active `TargetEntry` records to the host buffer.
    fn target_list(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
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
    fn target_reset(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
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
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, cmd)) = self.memory.iost.at(number) else { continue };
            if cmd.itct == target.tag {
                let _ = self.hw.take_iost(tag.index());
                self.finish(tag, ABORTED);
            }
        }
        self.clear_target_ncq_state(target.tag);
        self.resume_port_bdma(paused_mask);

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
    fn stp_exec(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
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
        let returns_fis = command.stp_flags & StpExecCmd::RETURN_D2H_ALWAYS != 0;
        let recovers = command.stp_flags & StpExecCmd::READ_LOG_EXT_RECOVERY != 0;
        // Without the bit C the FIS carries the control register, not a command.
        let is_read_log = command.fis[1] & 0x80 != 0 && command.fis[2] == READ_LOG_EXT;
        let reads_error_log = target.ncq_error_pending && has_data && is_read_log;
        let ncq_recovery = reads_error_log || (target.ncq_error_pending && protocol == StpProtocol::SrstDeassert);
        let resets_device = matches!(protocol, StpProtocol::DeviceReset | StpProtocol::SrstDeassert);
        let kind = CommandKind::Stp { ncq_tag, returns_fis, recovers, reads_error_log, resets_device };
        let iost_kind = if returns_fis { IostKind::StpWithFis } else { IostKind::Stp };
        let active = ActiveCommand { list, answer, ..new_command(request, target.port_id, target.tag, kind) };
        self.launch(target.tag, active, iost_kind, data, &Outgoing::Stp { command: &command, protocol, ncq_recovery })
    }

    /// Sends a SCSI command to a SAS device (direct-attach or behind an expander).
    fn ssp_exec(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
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
    fn ssp_tmf(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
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
    fn smp_exec(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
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

    /// Checks the data of a command and copies its list; the second value is the place of the copy.
    fn place_data(
        &mut self,
        request: &Request<'_>,
        dma: &mut impl DmaEngine,
    ) -> Result<(Data, Option<u16>), TransportOutcome> {
        let (sqe, limit) = (request.sqe, request.limit);
        let flags = SqeFlags::from_raw(sqe.flags).ok_or(INVALID)?;
        let access = match flags.direction() {
            Direction::None => {
                let is_empty = sqe.data_len == 0 && sqe.sgl_addr == 0 && sqe.sgl_count == 0;
                require(is_empty && !flags.is_sgl_indirect())?;
                return Ok((Data::None, None));
            }
            Direction::ToDevice => Access::Write,
            Direction::FromDevice => Access::Read,
            Direction::Bidirectional => return Err(INVALID),
        };
        let length = sqe.data_len;
        require((1..=MAX_TRANSFER_BYTES).contains(&length))?;
        let transfer = |place| Data::Transfer { access, length, place };
        if !flags.is_sgl_indirect() {
            require(sqe.sgl_count == 0 && limit.reaches(sqe.sgl_addr, u64::from(length)))?;
            return Ok((transfer(Place::Host(sqe.sgl_addr)), None));
        }

        let mut raw = AlignedBuf([0; LIST_SIZE]);
        let raw = raw.0.get_mut(..usize::from(sqe.sgl_count) * 16).ok_or(INVALID)?;
        require(sqe.sgl_addr.is_multiple_of(16) && limit.reaches(sqe.sgl_addr, raw.len() as u64))?;
        require(!raw.is_empty())?;
        dma.dma_read_host(sqe.sgl_addr, raw)?;
        let list = SglList::parse(raw, length, limit).ok_or(INVALID)?;
        if let Some(address) = list.single() {
            return Ok((transfer(Place::Host(address)), None));
        }
        let slot = self.lists.allocate().ok_or(BUSY)?;
        match self.hw.write_list(slot, &list) {
            Ok(reference) => Ok((transfer(Place::HostList(reference)), Some(slot))),
            Err(error) => {
                self.lists.free(slot);
                Err(error.into())
            }
        }
    }

    /// Gives a command to the hardware via `QueueId::sas_send(command.port_id)`. Nothing stays on failure.
    fn launch_tag(
        &mut self,
        itct: ItctTag,
        command: ActiveCommand,
        kind: IostKind,
        data: Data,
        frame: &Outgoing<'_>,
    ) -> Result<IostTag, TransportOutcome> {
        let Some(tag) = self.memory.iost.allocate(ActiveCommand { data_len: data.length(), ..command }) else {
            if let Some(slot) = command.list {
                self.lists.free(slot);
            }
            return Err(BUSY);
        };
        let Some(slot) = frame.slot(Tags { itct, iost: tag }) else {
            self.release(tag);
            return Err(INVALID);
        };
        let written = self.hw.write_iost(tag.index(), &IostEntry::new(kind, itct, tag, data));
        if let Err(error) = written.and_then(|()| self.hw.send(command.port_id, &slot)) {
            self.release(tag);
            return Err(error.into());
        }
        Ok(tag)
    }

    fn launch(
        &mut self,
        itct: ItctTag,
        command: ActiveCommand,
        kind: IostKind,
        data: Data,
        frame: &Outgoing<'_>,
    ) -> Result<Started, TransportOutcome> {
        self.launch_tag(itct, command, kind, data, frame).map(|_| Started::Runs)
    }

    fn launch_discovery_smp(
        &mut self,
        port_id: PortId,
        itct: ItctTag,
        req: &[u8],
        now_ms: u64,
    ) -> Result<IostTag, TransportOutcome> {
        let active = ActiveCommand {
            deadline_ms: Some(now_ms + DISCOVERY_SMP_TIMEOUT_MS),
            ..ActiveCommand::new(port_id, itct, CommandKind::DiscoverySmp)
        };
        self.launch_tag(itct, active, IostKind::Management, Data::None, &Outgoing::SmpInline(req))
    }

    fn has_indirect_smp(&self) -> bool {
        self.memory.iost.iter().any(|(_, cmd)| matches!(cmd.kind, CommandKind::Smp { is_indirect: true }))
    }

    fn has_commands_on_port(&self, port_id: PortId) -> bool {
        self.memory.iost.iter().any(|(_, command)| command.port_id == port_id)
    }

    fn queued(&self, itct: ItctTag) -> impl Iterator<Item = (IostTag, &ActiveCommand)> {
        self.memory.iost.iter().filter(move |(_, command)| command.itct == itct && command.ncq_tag().is_some())
    }

    /// Returns whether a SATA/STP target may get one more command: either queued or one non-queued command at a time.
    fn accepts_ata(&self, itct: ItctTag, is_queued: bool) -> bool {
        let mut others = self.memory.iost.iter().filter(|(_, command)| command.itct == itct);
        others.all(|(_, command)| is_queued && command.ncq_tag().is_some())
    }

    fn port_contains_phy(&self, port_id: PortId, phy: PhyId) -> bool {
        self.ports[port_index(port_id)].is_some_and(|port| port.phy_mask & (1 << phy.number()) != 0)
    }

    fn port_has_active_phy(&self, port_id: PortId) -> bool {
        let Some(port) = self.ports[port_index(port_id)] else { return false };
        PhyId::ALL
            .into_iter()
            .any(|phy| port.phy_mask & (1 << phy.number()) != 0 && self.phys[index(phy)].stopping.is_none())
    }

    fn port_is_expander(&self, port_id: PortId) -> bool {
        self.ports[port_index(port_id)].is_some_and(|port| port.protocol == PhyProtocol::SasExpander)
    }

    fn allocate_port(&self, preferred: PhyId) -> Option<PortId> {
        let pref_idx = index(preferred);
        if self.ports[pref_idx].is_none() {
            return Some(PortId::ALL[pref_idx]);
        }
        PortId::ALL.into_iter().find(|port| self.ports[port_index(*port)].is_none())
    }

    fn is_any_discovery_active(&self) -> bool {
        self.memory.discovery.iter().any(PortDiscovery::is_active)
    }

    fn pause_port_bdma(&mut self, port_id: PortId) -> Result<u8, ()> {
        let Some(port) = self.ports[port_index(port_id)] else { return Ok(0) };
        let mut paused = 0_u8;
        for phy in PhyId::ALL {
            let bit = 1_u8 << phy.number();
            if port.phy_mask & bit != 0 && self.phys[index(phy)].stopping.is_none() {
                if !self.hw.pause_phy_bdma(phy) {
                    self.hw.resume_phy_bdma(phy);
                    self.resume_port_bdma(paused);
                    return Err(());
                }
                paused |= bit;
            }
        }
        Ok(paused)
    }

    fn resume_port_bdma(&mut self, paused_mask: u8) {
        for phy in PhyId::ALL {
            if paused_mask & (1_u8 << phy.number()) != 0 {
                self.hw.resume_phy_bdma(phy);
            }
        }
    }

    fn clear_target_ncq_state(&mut self, tag: ItctTag) {
        if let Some(target) = self.memory.targets.get_mut(tag.index()) {
            target.ncq_error_pending = false;
            if let Some(slot) = target.recovery_slot.take() {
                self.recoveries[usize::from(slot)] = None;
            }
        }
        self.hw.set_recovery(tag, false);
    }

    /// Frees everything that a command has.
    fn release(&mut self, tag: IostTag) -> Option<ActiveCommand> {
        let command = self.memory.iost.free(tag)?;
        if let Some(slot) = command.list {
            self.lists.free(slot);
        }
        Some(command)
    }

    /// Ends a command; one of the firmware itself has nobody to tell.
    fn finish(&mut self, tag: IostTag, outcome: TransportOutcome) {
        if let Some(id) = self.release(tag).and_then(|command| command.id) {
            self.memory.finished.push(Finished { id, outcome });
        }
    }

    /// Pauses BDMA across the port's active PHYs, aborts matching commands for `target_itct`, finishes `failed` (if
    /// any), and resumes BDMA. If BDMA fails to pause, tears down the port and returns `false`.
    fn abort_target(
        &mut self,
        port_id: PortId,
        target_itct: ItctTag,
        dropped: &Dropped,
        failed: Option<(IostTag, TransportOutcome)>,
        taken: &[IostTag],
        now_ms: u64,
    ) -> bool {
        let Ok(paused) = self.pause_port_bdma(port_id) else {
            self.teardown_all_phys_of_port(port_id, StatusCode::Aborted, failed, now_ms);
            return false;
        };
        let abort_outcome = TransportOutcome::from_status(dropped.status());
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, command)) = self.memory.iost.at(number) else { continue };
            if command.itct == target_itct
                && failed.is_none_or(|(other, _)| tag != other)
                && dropped.contains(tag, command)
            {
                self.take_back(tag, taken);
                self.finish(tag, abort_outcome);
            }
        }
        if let Some((ftag, outcome)) = failed {
            self.take_back(ftag, taken);
            self.finish(ftag, outcome);
        }
        self.resume_port_bdma(paused);
        true
    }

    /// Ends one command on the port of an expander without disturbing its other devices. `None` drops a command that
    /// has no result. If BDMA fails to pause, tears down the port and returns `false`.
    fn end_behind_expander(
        &mut self,
        port_id: PortId,
        tag: IostTag,
        outcome: Option<TransportOutcome>,
        now_ms: u64,
    ) -> bool {
        let Ok(paused) = self.pause_port_bdma(port_id) else {
            let failed = outcome.map(|outcome| (tag, outcome));
            self.teardown_all_phys_of_port(port_id, StatusCode::Aborted, failed, now_ms);
            return false;
        };
        self.take_back(tag, &[]);
        if let Some(outcome) = outcome {
            self.finish(tag, outcome);
        } else {
            self.release(tag);
        }
        self.resume_port_bdma(paused);
        true
    }

    /// Takes the entry of a command back from the hardware unless it is one of those in `taken`.
    fn take_back(&mut self, tag: IostTag, taken: &[IostTag]) {
        if !taken.contains(&tag) {
            // An entry that the hardware does not give back is refused at its next use.
            let _ = self.hw.take_iost(tag.index());
        }
    }

    /// Changes the state of a PHY and remembers it for the host. The same state again is no news.
    fn set_state(&mut self, phy: PhyId, state: PhyState) {
        let runtime = &mut self.phys[index(phy)];
        if runtime.state != state {
            runtime.state = state;
            self.pending_phy_events |= 1 << phy.number();
        }
    }

    fn start_phy(&mut self, phy: PhyId, now_ms: u64) {
        self.set_state(phy, PhyState::Down);
        let runtime = &mut self.phys[index(phy)];
        self.hw.start_phy(phy, runtime.rates);
        (runtime.started_ms, runtime.saw_signal) = (Some(now_ms), false);
    }

    /// Stops a PHY. When its transfers do not end, the PHY stays in `stopping` and [`SasTransport::tick`] polls it.
    fn stop(&mut self, phy: PhyId, mut reason: StopReason, now_ms: u64) -> Result<(), SasHwError> {
        if reason.failed.is_none()
            && let Some(prev) = self.phys[index(phy)].stopping
        {
            reason.failed = prev.failed;
        }
        if let Err(error) = self.hw.stop_phy(phy) {
            self.phys[index(phy)].stopping = Some(reason);
            return Err(error);
        }
        self.end_stop(phy, reason, now_ms);
        Ok(())
    }

    /// Completes the stop of `phy` once its transfers have ended. On a wide port with remaining active PHYs, only
    /// `phy` is unbound and removed from `port.phy_mask`; the port and its targets stay alive until the last PHY drops.
    fn end_stop(&mut self, phy: PhyId, reason: StopReason, now_ms: u64) {
        let port_id = self.phys[index(phy)].port();
        self.phys[index(phy)].stopping = None;
        self.phys[index(phy)].sata_sig_fis = [0; FIS_SIZE];
        self.set_state(phy, PhyState::Disabled);

        let news = if reason.restarts && reason.status != StatusCode::LinkDown { "reset" } else { "down" };

        if let Some(port_id) = port_id {
            self.hw.unbind_phy_port(phy);
            let remaining = if let Some(port) = &mut self.ports[port_index(port_id)] {
                port.phy_mask &= !(1_u8 << phy.number());
                port.phy_mask
            } else {
                0
            };
            if remaining != 0 {
                self.recompute_port_rate(port_id);
                self.pending_phy_events |= u16::from(remaining);
                self.log_phy(phy, news);
            } else {
                self.teardown_port(port_id, phy, reason, news, now_ms);
            }
        } else {
            self.log_phy(phy, news);
        }
        if reason.restarts {
            self.start_phy(phy, now_ms);
        }
    }

    fn recompute_port_rate(&mut self, port_id: PortId) {
        let mut best = LinkRate::Unknown;
        for phy in PhyId::ALL {
            if let PhyState::Attached(rate, p) = self.phys[index(phy)].state
                && p == port_id
            {
                best = max_link_rate(best, rate);
            }
        }
        if let Some(port) = &mut self.ports[port_index(port_id)] {
            port.link_rate = best;
            let root = port.root_itct.index();
            if let Some(target) = self.memory.targets.get_mut(root) {
                target.link_rate = best;
            }
        }
    }

    /// Tears down a port whose last PHY has stopped: drains the port send queue, removes all targets and ITCTs behind
    /// the port, cancels discovery, and completes all in-flight commands on the port. `news` is what the log says about
    /// the PHY.
    fn teardown_port(&mut self, port_id: PortId, last_phy: PhyId, reason: StopReason, news: &str, now_ms: u64) {
        self.hw.drain_port_queue(port_id);
        self.memory.discovery[port_index(port_id)].cancel();

        let mut recovery_named = None;
        let mut had_recovery = false;
        for handle in (MAX_PHYS as u16)..(MAX_PHYS + pm8011_proto::sas::MAX_TARGETS) as u16 {
            let Some(target) = self.memory.targets.get(handle).copied() else { continue };
            if target.port_id == port_id {
                self.memory.targets.clear(handle);
                if let Some(slot) = target.recovery_slot
                    && let Some(rec) = self.recoveries[usize::from(slot)].take()
                {
                    had_recovery = true;
                    if recovery_named.is_none() {
                        recovery_named = rec.named;
                    }
                }
                self.hw.remove_itct(target.tag);
                self.itct.free(target.tag);
            }
        }
        if had_recovery {
            self.log_recovery(last_phy, "fail");
        }
        self.log_phy(last_phy, news);
        self.ports[port_index(port_id)] = None;
        self.topology_generation = self.topology_generation.wrapping_add(1);

        let failed = reason.failed.or(recovery_named);
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, command)) = self.memory.iost.at(number) else { continue };
            if command.port_id == port_id && failed.is_none_or(|(other, _)| other != tag) {
                let status = if command.is_expired(now_ms) { StatusCode::Timeout } else { reason.status };
                self.finish(tag, TransportOutcome::from_status(status));
            }
        }
        if let Some((tag, outcome)) = failed {
            self.finish(tag, outcome);
        }
    }

    /// Restarts one PHY after an error, unless it is stopping already.
    fn restart(&mut self, phy: PhyId, status: StatusCode, failed: Option<(IostTag, TransportOutcome)>, now_ms: u64) {
        if self.phys[index(phy)].stopping.is_none() {
            // A PHY that does not stop is kept for the next tick.
            let _ = self.stop(phy, StopReason { status, failed, restarts: true }, now_ms);
        }
    }

    /// Tears down and restarts every PHY belonging to `port_id` (used when BDMA pause fails or on direct-port error).
    fn teardown_all_phys_of_port(
        &mut self,
        port_id: PortId,
        status: StatusCode,
        failed: Option<(IostTag, TransportOutcome)>,
        now_ms: u64,
    ) {
        let mask = self.ports[port_index(port_id)].map_or(0, |port| port.phy_mask);
        for phy in PhyId::ALL {
            if mask & (1_u8 << phy.number()) != 0 {
                self.restart(phy, status, failed, now_ms);
            }
        }
    }

    /// Looks after the links, timeouts, and debounced/active expander discovery.
    fn tick(&mut self, now_ms: u64, dma: &mut impl DmaEngine) {
        for phy in PhyId::ALL {
            let runtime = &self.phys[index(phy)];
            if let Some(reason) = runtime.stopping {
                // Without a wait: the other PHYs and the host must not stand still because of this one.
                if self.hw.poll_stop_phy(phy) {
                    self.end_stop(phy, reason, now_ms);
                }
                continue;
            }
            let is_up = match runtime.state {
                PhyState::Disabled => continue,
                PhyState::Down => {
                    self.wait_for_link(phy, now_ms);
                    continue;
                }
                PhyState::Up(_) => true,
                PhyState::Attached(..) => false,
            };
            let is_silent = is_up && now_ms.saturating_sub(runtime.up_since_ms) >= IDENTIFY_TIMEOUT_MS;
            let events = self.hw.take_link_events(phy);
            // The hardware watches a link only from `accept_link` on: an event from before may be one of the OOB.
            let is_lost = if is_up { self.hw.poll_link_rate(phy).is_none() } else { events.is_lost };
            if is_lost || is_silent {
                let direct_recovery = self.direct_recovery_target(phy);
                if let Some(target_tag) = direct_recovery {
                    self.give_recovery_up(target_tag, StatusCode::LinkDown, now_ms, dma);
                } else {
                    self.restart(phy, StatusCode::LinkDown, None, now_ms);
                }
            } else if events.has_broadcast {
                if let Some(port_id) = self.phys[index(phy)].port()
                    && self.port_is_expander(port_id)
                {
                    self.log_exp(port_id, "broadcast");
                    self.memory.discovery[port_index(port_id)].on_broadcast(now_ms);
                } else {
                    self.pending_broadcast_events |= 1 << phy.number();
                }
            }
        }
        self.check_timeouts(now_ms, dma);
        self.drive_discovery(now_ms);
    }

    fn direct_recovery_target(&self, phy: PhyId) -> Option<ItctTag> {
        let port_id = self.phys[index(phy)].port()?;
        let port = self.ports[port_index(port_id)]?;
        if port.protocol == PhyProtocol::SasExpander {
            return None;
        }
        let target = self.memory.targets.get(port.root_itct.index())?;
        target.recovery_slot.map(|_| target.tag)
    }

    fn check_timeouts(&mut self, now_ms: u64, dma: &mut impl DmaEngine) {
        let mut direct_expired_ports = 0_u8;
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, command)) = self.memory.iost.at(number).map(|(t, c)| (t, *c)) else { continue };
            if !command.is_expired(now_ms) {
                continue;
            }
            // The commands of a port that is stopping stay here until its transfers end: they are in the log already.
            if self.port_has_active_phy(command.port_id) {
                self.log_io_timeout(&command);
                self.diagnose_first_timeout(tag, &command);
            }
            if !self.port_is_expander(command.port_id) {
                direct_expired_ports |= 1_u8 << command.port_id.number();
                continue;
            }
            match command.kind {
                CommandKind::DiscoverySmp => {
                    self.log_exp(command.port_id, "SMP tmo");
                    if self.end_behind_expander(command.port_id, tag, None, now_ms) {
                        self.on_discovery_smp_failed(command.port_id, tag, now_ms);
                    }
                }
                CommandKind::ReadLog => {
                    self.give_recovery_up(command.itct, StatusCode::Aborted, now_ms, dma);
                }
                _ => {
                    let outcome = TransportOutcome::from_status(StatusCode::Timeout);
                    let _ = self.end_behind_expander(command.port_id, tag, Some(outcome), now_ms);
                }
            }
        }
        for port_id in PortId::ALL {
            if direct_expired_ports & (1_u8 << port_id.number()) == 0 {
                continue;
            }
            let Some(port) = self.ports[port_index(port_id)] else { continue };
            let in_recovery =
                self.memory.targets.get(port.root_itct.index()).is_some_and(|t| t.recovery_slot.is_some());
            if in_recovery {
                self.give_recovery_up(port.root_itct, StatusCode::Aborted, now_ms, dma);
            } else {
                self.teardown_all_phys_of_port(port_id, StatusCode::Aborted, None, now_ms);
            }
        }
    }

    /// Notices a link that is ready, or restarts OOB once on `EVENT_SIGNAL` (without `PHY_RESET`) and does a full
    /// `start_phy` each time the retry limit elapses. [`SasTransport::attach`] accepts the link once its device is
    /// known.
    fn wait_for_link(&mut self, phy: PhyId, now_ms: u64) {
        if let Some(rate) = self.hw.poll_link_rate(phy) {
            self.set_state(phy, PhyState::Up(rate));
            self.phys[index(phy)].up_since_ms = now_ms;
            self.hw.log_event(phy_line(phy).put_str("up ").put_str(rate_name(rate)));
            return;
        }
        let runtime = &mut self.phys[index(phy)];
        // The stack may start long after the clock, and the start itself does not know the time.
        let started_ms = *runtime.started_ms.get_or_insert(now_ms);
        let has_new_signal = self.hw.take_link_events(phy).has_signal && !runtime.saw_signal;
        if has_new_signal {
            let rates = runtime.rates;
            runtime.started_ms = Some(now_ms);
            runtime.saw_signal = true;
            self.hw.restart_oob(phy, rates);
        } else if now_ms.saturating_sub(started_ms) >= LINK_RETRY_MS {
            self.start_phy(phy, now_ms);
        }
    }

    fn handle(&mut self, words: [u32; 4], now_ms: u64, dma: &mut impl DmaEngine) {
        let event = Event::parse(words);
        let has_frame =
            event.header.is_some_and(|header| self.hw.take_frame(header, event.rx_frame_kind(), &mut self.frame));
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
            EventKind::Received => {
                let is_smp_cmd =
                    event.iost.and_then(|tag| self.memory.iost.get(tag)).is_some_and(ActiveCommand::is_smp);
                if event.is_smp_response || (is_smp_cmd && !(has_frame && self.frame.is_identify())) {
                    self.complete(&event, has_frame, now_ms, dma);
                } else if has_frame {
                    if !self.frame.is_identify() && self.is_any_discovery_active() {
                        self.log_stray("IMQ: rx? phy=", &event, has_frame);
                    }
                    self.receive(&event, now_ms, dma);
                }
            }
            EventKind::SequencerFault => self.restart(event.phy, StatusCode::Aborted, None, now_ms),
            EventKind::StuckSlot { element, status } => self.free_stuck_slot(element, status, event.detail, now_ms),
            EventKind::Good
            | EventKind::Response
            | EventKind::AtaError
            | EventKind::TransferError
            | EventKind::Unknown => self.complete(&event, has_frame, now_ms, dma),
        }
    }

    #[inline(never)]
    fn log_error(&mut self, name: &str, phy: PhyId, detail: u32) {
        let mut line = LineBuf::with("IMQ: ");
        line.put_str(name).put_dec_field(" phy=", u32::from(phy.number())).put_hex_field(" detail=0x", detail);
        self.hw.log_event(&mut line);
    }

    fn log_unknown_error(&mut self, phy: PhyId, head: u32, raw_status: u32) {
        let mut line = LineBuf::new();
        line.put_dec_field("IMQ: Unknown phy=", u32::from(phy.number()));
        line.put_hex_field(" w0=0x", head).put_hex_field(" st=0x", raw_status);
        self.hw.log_event(&mut line);
    }

    /// Logs an event that no command and no device has taken. `label` ends with the name of the first field, the PHY.
    #[inline(never)]
    fn log_stray(&mut self, label: &str, event: &Event, has_frame: bool) {
        let mut line = LineBuf::new();
        line.put_dec_field(label, u32::from(event.phy.number())).put_hex_field(" det=0x", event.detail);
        line.put_hex_field(" iost=0x", event.iost.map_or(0, |tag| u32::from(tag.raw())));
        line.put_dec_field(" len=", if has_frame { self.frame.bytes().len() as u32 } else { 0 });
        self.hw.log_event(&mut line);
    }

    /// Lets the hardware log what it knows about the first command that has timed out, while nothing has changed its
    /// state yet. The queries of the discovery do not count: an expander that is starting drops them.
    fn diagnose_first_timeout(&mut self, tag: IostTag, command: &ActiveCommand) {
        if self.logged_timeout_diag || matches!(command.kind, CommandKind::DiscoverySmp) {
            return;
        }
        self.logged_timeout_diag = true;
        let is_active =
            |phy: PhyId| self.port_contains_phy(command.port_id, phy) && self.phys[index(phy)].stopping.is_none();
        // The lane of the last event of the command tells more than another one of a wide port.
        let mut phy = None;
        if command.ignored_count != 0 {
            let last = PhyId::ALL[((command.last_ignored_head >> 8) & 0x7) as usize];
            if is_active(last) {
                phy = Some(last);
            }
        }
        if phy.is_none() {
            for candidate in PhyId::ALL {
                if is_active(candidate) {
                    phy = Some(candidate);
                    break;
                }
            }
        }
        self.hw.diagnose_timeout(command.port_id, phy, command.itct, tag);
    }

    /// Records an event that does not end its command, in case the command later times out. Only the first one of a
    /// command goes to the log.
    fn note_ignored(&mut self, event: &Event, words: [u32; 4], has_frame: bool) {
        let Some(command) = event.iost.and_then(|tag| self.memory.iost.get_mut(tag)) else { return };
        let [head, tags, status, header] = words;
        let frame_len = if has_frame { self.frame.bytes().len() as u16 } else { 0 };
        let is_first = command.ignored_count == 0;
        command.last_ignored_head = head;
        command.last_ignored_status = status;
        command.last_ignored_frame_len = frame_len;
        command.ignored_count = command.ignored_count.saturating_add(1);
        if is_first {
            let mut line = LineBuf::new();
            line.put_dec_field("IMQ ign h=", u32::from(command.itct.index()));
            line.put_hex_field(" w=", head).put_hex_field("/", tags);
            line.put_hex_field("/", status).put_hex_field("/", header);
            line.put_dec_field(" fl=", u32::from(frame_len));
            self.hw.log_event(&mut line);
        }
    }

    fn log_io_timeout(&mut self, command: &ActiveCommand) {
        let mut line = LineBuf::new();
        line.put_dec_field("IO tmo h=", u32::from(command.itct.index()));
        line.put_hex_field(" ign=0x", command.last_ignored_status);
        line.put_dec_field(" n=", u32::from(command.ignored_count));
        line.put_dec_field(" fl=", u32::from(command.last_ignored_frame_len));
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    fn log_recovery(&mut self, phy: PhyId, step: &str) {
        let mut line = LineBuf::new();
        line.put_dec_field("NCQ recovery phy=", u32::from(phy.number())).put_byte(b' ').put_str(step);
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    fn log_phy(&mut self, phy: PhyId, text: &str) {
        self.hw.log_event(phy_line(phy).put_str(text));
    }

    fn log_identify_reject(&mut self, phy: PhyId) {
        let bytes = self.frame.bytes();
        let mut line = phy_line(phy);
        line.put_dec_field("ID rej len=", bytes.len() as u32).put_str(" b=");
        for &byte in bytes.iter().take(4) {
            line.put_hex_u8(byte);
        }
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    fn log_exp(&mut self, port_id: PortId, text: &str) {
        self.hw.log_event(exp_line(port_id).put_str(text));
    }

    #[inline(never)]
    fn log_io_err(&mut self, itct: ItctTag, outcome: TransportOutcome) {
        let mut line = LineBuf::new();
        line.put_dec_field("IO err h=", u32::from(itct.index()));
        line.put_dec_field(" sc=", outcome.status as u32).put_hex_field("/0x", outcome.detail);
        self.hw.log_event(&mut line);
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
            self.fail_queue(target_tag, phy, None, fis, now_ms, dma);
        }
    }

    fn resolve_unsolicited_target(&self, event: &Event) -> Option<ItctTag> {
        if let Some(tag) = event.itct
            && self.memory.targets.get_by_tag(tag).is_some()
        {
            return Some(tag);
        }
        let port_id = self.phys[index(event.phy)].port()?;
        Some(self.ports[port_index(port_id)]?.root_itct)
    }

    /// Attaches a device from IDENTIFY or initial D2H FIS, forming or joining a wide port for SAS devices.
    ///
    /// The order is that of the stock firmware (`aap2.mem` `0x80349070..0x80349090`): the entry of the device, the
    /// port of the PHY and only then the end of `PHY_RESET`, so that no frame meets a PHY without a port.
    fn attach(&mut self, phy: PhyId, now_ms: u64) {
        if self.phys[index(phy)].state == PhyState::Down {
            // The frame may be faster than the look at the link.
            self.wait_for_link(phy, now_ms);
        }
        let PhyState::Up(_) = self.phys[index(phy)].state else { return };
        // The link may be gone since the frame, or have come back with another rate; the next tick starts it again.
        let Some(rate) = self.hw.poll_link_rate(phy) else { return };
        if self.frame.is_identify() {
            let Some(identified) = IdentifiedDevice::parse(self.frame.bytes()) else {
                self.log_identify_reject(phy);
                return;
            };
            let protocol = if identified.is_expander { PhyProtocol::SasExpander } else { PhyProtocol::SasSsp };
            let sas_addr = identified.sas_address;
            let joined = self.join_port(phy, rate, protocol, sas_addr);
            let Some(port_id) = joined.or_else(|| self.attach_root(phy, rate, protocol, sas_addr)) else { return };
            self.phys[index(phy)].sata_sig_fis = [0; FIS_SIZE];
            self.set_state(phy, PhyState::Attached(rate, port_id));
            if joined.is_none() && identified.is_expander {
                self.memory.discovery[port_index(port_id)].schedule_initial(now_ms);
            }
        } else {
            let Some(fis) = self.frame.fis().filter(|fis| fis[0] == FIS_REG_D2H).copied() else { return };
            let Some(port_id) = self.attach_root(phy, rate, PhyProtocol::Sata, 0) else { return };
            self.phys[index(phy)].sata_sig_fis = fis;
            self.set_state(phy, PhyState::Attached(rate, port_id));
        }
    }

    /// Adds a PHY to the active SAS port with the same remote SAS address (wide port), if there is one.
    fn join_port(&mut self, phy: PhyId, rate: LinkRate, protocol: PhyProtocol, sas_addr: u64) -> Option<PortId> {
        let (port_id, port) = PortId::ALL.into_iter().zip(&mut self.ports).find_map(|(port_id, port)| {
            let port = port.as_mut()?;
            let is_same = port.phy_mask != 0 && port.remote_sas_addr == sas_addr && port.protocol == protocol;
            is_same.then_some((port_id, port))
        })?;
        port.phy_mask |= 1_u8 << phy.number();
        port.link_rate = max_link_rate(port.link_rate, rate);
        let (phy_mask, root) = (port.phy_mask, port.root_itct);
        if let Some(root) = self.memory.targets.get_mut(root.index()) {
            root.link_rate = max_link_rate(root.link_rate, rate);
        }
        self.open_lane(phy, port_id, protocol, root);
        self.pending_phy_events |= u16::from(phy_mask);
        let mut line = phy_line(phy);
        line.put_dec_field("joined port ", u32::from(port_id.number())).put_dec_field(" h=", u32::from(root.index()));
        self.hw.log_event(&mut line);
        Some(port_id)
    }

    /// Forms a port of one PHY with the device at its other end. The address is 0 for a SATA device, which has none.
    fn attach_root(&mut self, phy: PhyId, rate: LinkRate, protocol: PhyProtocol, sas_addr: u64) -> Option<PortId> {
        let port_id = self.allocate_port(phy)?;
        let tag = self.install_device(protocol, rate, sas_addr)?;
        self.open_lane(phy, port_id, protocol, tag);
        self.ports[port_index(port_id)] = Some(PortRuntime {
            phy_mask: 1_u8 << phy.number(),
            remote_sas_addr: sas_addr,
            protocol,
            root_itct: tag,
            link_rate: rate,
        });
        self.memory.targets.insert(TargetRecord {
            tag,
            port_id,
            protocol,
            link_rate: rate,
            is_direct: true,
            expander_phy_id: phy.number(),
            seen_in_pass: true,
            ncq_error_pending: false,
            recovery_slot: None,
            parent_handle: NO_HANDLE,
            sas_addr,
            parent_sas_addr: 0,
        });
        self.topology_generation = self.topology_generation.wrapping_add(1);
        let mut line = phy_line(phy);
        line.put_str("attached ").put_str(protocol_name(protocol)).put_dec_field(" P", u32::from(port_id.number()));
        line.put_dec_field(" h=", u32::from(tag.index()));
        if protocol != PhyProtocol::Sata {
            line.put_byte(b' ').put_hex_u64(sas_addr);
        }
        self.hw.log_event(&mut line);
        Some(port_id)
    }

    /// Gives the hardware the entry of a new device and returns its tag. There is none for a PHY without a device or
    /// when all entries are in use.
    fn install_device(&mut self, protocol: PhyProtocol, rate: LinkRate, sas_addr: u64) -> Option<ItctTag> {
        let device = match protocol {
            PhyProtocol::None => return None,
            PhyProtocol::Sata => ItctDevice::Sata(sas_addr),
            PhyProtocol::SasSsp | PhyProtocol::SasExpander => ItctDevice::Sas(sas_addr),
        };
        let tag = self.itct.allocate()?;
        self.hw.install_itct(tag, &ItctEntry::new(device, rate, tag, self.itct_word1_lo));
        Some(tag)
    }

    /// Binds a PHY to its port and only then lets frames through. The entry of the device `root` is in place already.
    fn open_lane(&mut self, phy: PhyId, port_id: PortId, protocol: PhyProtocol, root: ItctTag) {
        // Both direct modes name the device, only an expander leaves 0 (`aap2.mem` `0x80342d6c..0x80342d9c`).
        self.hw.bind_phy_port(phy, port_id, (protocol != PhyProtocol::SasExpander).then_some(root));
        self.hw.accept_link(phy);
        if protocol == PhyProtocol::SasExpander {
            self.hw.enable_expander_events(phy);
        }
    }

    // -------------------------------------------------------------------------
    // Built-in asynchronous expander discovery state machine
    // -------------------------------------------------------------------------

    fn start_discovery_pass(&mut self, port_id: PortId, from_broadcast: bool) {
        let Some(port) = self.ports[port_index(port_id)] else { return };
        if port.protocol != PhyProtocol::SasExpander {
            return;
        }
        for target in self.memory.targets.iter_mut() {
            if !target.is_direct && target.port_id == port_id {
                target.seen_in_pass = false;
            }
        }
        let root = ExpanderNode { sas_addr: port.remote_sas_addr, handle: port.root_itct, rate: port.link_rate };
        self.memory.discovery[port_index(port_id)].start_immediate(root, from_broadcast);
        self.hw.log_event(exp_line(port_id).put_str("start wwn=").put_hex_u64(self.local_sas_addr));
    }

    fn count_remote_targets(&self, port_id: PortId) -> u32 {
        self.memory.targets.iter().filter(|t| !t.is_direct && t.port_id == port_id).count() as u32
    }

    /// Drives all pending or active expander discovery passes without blocking.
    fn drive_discovery(&mut self, now_ms: u64) {
        for port_id in PortId::ALL {
            if !self.port_has_active_phy(port_id) {
                continue;
            }
            match self.memory.discovery[port_index(port_id)].phase {
                DiscoveryPhase::Idle => {
                    if self.memory.discovery[port_index(port_id)].is_empty_rescan_due(now_ms)
                        && self.count_remote_targets(port_id) == 0
                    {
                        self.start_discovery_pass(port_id, false);
                        self.send_next_discovery_smp(port_id, now_ms);
                    }
                }
                DiscoveryPhase::Debouncing { start_at_ms, from_broadcast } => {
                    if now_ms >= start_at_ms {
                        self.start_discovery_pass(port_id, from_broadcast);
                        self.send_next_discovery_smp(port_id, now_ms);
                    }
                }
                DiscoveryPhase::Running => {
                    self.send_next_discovery_smp(port_id, now_ms);
                }
            }
        }
    }

    fn send_next_discovery_smp(&mut self, port_id: PortId, now_ms: u64) {
        let disc = &self.memory.discovery[port_index(port_id)];
        if disc.phase != DiscoveryPhase::Running {
            return;
        }
        let Some(expander) = disc.walk.current() else {
            self.finish_discovery_pass(port_id, now_ms);
            return;
        };
        match disc.walk.step {
            DiscoveryStep::NeedReportGeneral { retries, wait_until_ms } => {
                if now_ms < wait_until_ms {
                    return;
                }
                if let Ok(iost) = self.launch_discovery_smp(port_id, expander.handle, &SMP_REPORT_GENERAL, now_ms) {
                    self.memory.discovery[port_index(port_id)].walk.step =
                        DiscoveryStep::WaitReportGeneral { iost, retries };
                }
            }
            DiscoveryStep::NeedDiscover { num_phys, next_phy, wait_until_ms } => {
                if now_ms < wait_until_ms {
                    return;
                }
                let req = smp_discover_request(next_phy);
                if let Ok(iost) = self.launch_discovery_smp(port_id, expander.handle, &req, now_ms) {
                    self.memory.discovery[port_index(port_id)].walk.step =
                        DiscoveryStep::WaitDiscover { iost, num_phys, phy_id: next_phy };
                }
            }
            DiscoveryStep::WaitReportGeneral { .. } | DiscoveryStep::WaitDiscover { .. } => {}
        }
    }

    fn on_discovery_smp_response(&mut self, port_id: PortId, tag: IostTag, now_ms: u64) {
        let disc = &self.memory.discovery[port_index(port_id)];
        if disc.phase != DiscoveryPhase::Running {
            return;
        }
        let Some(current) = disc.walk.current() else { return };
        let step = disc.walk.step;
        match step {
            DiscoveryStep::WaitReportGeneral { iost, retries } if iost == tag => {
                let Some(rg) = parse_report_general(self.frame.bytes()) else {
                    self.on_discovery_smp_failed(port_id, tag, now_ms);
                    return;
                };
                if rg.configuring && retries < MAX_CONFIGURING_RETRIES {
                    self.memory.discovery[port_index(port_id)].walk.step = DiscoveryStep::NeedReportGeneral {
                        retries: retries + 1,
                        wait_until_ms: now_ms + CONFIGURING_RETRY_MS,
                    };
                    return;
                }
                if rg.num_phys == 0 {
                    self.advance_discovery_expander(port_id, now_ms);
                } else {
                    self.memory.discovery[port_index(port_id)].walk.step =
                        DiscoveryStep::NeedDiscover { num_phys: rg.num_phys, next_phy: 0, wait_until_ms: 0 };
                }
            }
            DiscoveryStep::WaitDiscover { iost, num_phys, phy_id } if iost == tag => {
                let result = parse_discover(self.frame.bytes(), self.local_sas_addr, current.sas_addr);
                let walk = &mut self.memory.discovery[port_index(port_id)].walk;
                let was_held = walk.set_held(phy_id, result == DiscoverResult::SpinupHold);
                match result {
                    DiscoverResult::Ready(device) => self.take_discovered(port_id, current, phy_id, &device),
                    // One line for each disk, not one for each query.
                    DiscoverResult::SpinupHold if was_held => {}
                    DiscoverResult::SpinupHold => {
                        let mut line = discover_line(port_id, phy_id);
                        self.hw.log_event(line.put_str(" spinup hold"));
                    }
                    DiscoverResult::Ignored => self.log_discover_reject(port_id, phy_id),
                }
                self.continue_discover(port_id, num_phys, phy_id, now_ms);
            }
            _ => {}
        }
    }

    /// Registers the device that an expander has reported on its PHY, and queues it if it is an expander itself.
    fn take_discovered(&mut self, port_id: PortId, parent: ExpanderNode, phy_id: u8, device: &DiscoveredDevice) {
        let rate = min_link_rate(device.link_rate, parent.rate);
        let Some((handle, changed)) = self.register_remote_target(port_id, parent, phy_id, device, rate) else {
            return;
        };
        let walk = &mut self.memory.discovery[port_index(port_id)].walk;
        walk.changed |= changed;
        if device.protocol == PhyProtocol::SasExpander {
            walk.push_expander(ExpanderNode { sas_addr: device.sas_addr, handle, rate });
        }
    }

    /// Goes on after the `DISCOVER` of a PHY: to another PHY, or to the next expander.
    fn continue_discover(&mut self, port_id: PortId, num_phys: u8, phy_id: u8, now_ms: u64) {
        let walk = &mut self.memory.discovery[port_index(port_id)].walk;
        if let Some(step) = walk.next_discover(num_phys, phy_id, now_ms) {
            walk.step = step;
            return;
        }
        let held = walk.held_count();
        if held != 0 {
            let mut line = exp_line(port_id);
            line.put_dec_field("DISC spinup hold tmo n=", held);
            self.hw.log_event(&mut line);
        }
        self.advance_discovery_expander(port_id, now_ms);
    }

    /// Logs a `DISCOVER` response without a usable device, unless the PHY is just empty.
    fn log_discover_reject(&mut self, port_id: PortId, phy_id: u8) {
        let bytes = self.frame.bytes();
        let mut line = discover_line(port_id, phy_id);
        if is_discover_valid(bytes) {
            let dev_type = (bytes[12] >> 4) & 0x07;
            if dev_type == 0 {
                return;
            }
            line.put_dec_field(" rej dt=", u32::from(dev_type));
            line.put_dec_field(" r=", u32::from(bytes[13] & 0x0f));
            line.put_str(" tp=0x").put_hex_u8(bytes[15]);
            line.put_dec_field(" rt=", u32::from(bytes.get(44).map_or(0, |byte| byte & 0x0f)));
        } else {
            line.put_dec_field(" fail len=", bytes.len() as u32);
            line.put_str(" st=0x").put_hex_u8(bytes.get(2).copied().unwrap_or(0xff));
        }
        self.hw.log_event(&mut line);
    }

    fn on_discovery_smp_failed(&mut self, port_id: PortId, tag: IostTag, now_ms: u64) {
        let disc = &self.memory.discovery[port_index(port_id)];
        if disc.phase != DiscoveryPhase::Running {
            return;
        }
        let (q_head, step) = (disc.walk.q_head, disc.walk.step);
        match step {
            DiscoveryStep::WaitReportGeneral { iost, retries } if iost == tag => {
                if q_head == 0 {
                    let walk = &mut self.memory.discovery[port_index(port_id)].walk;
                    if walk.rg_err_retries < MAX_ROOT_RG_RETRIES {
                        walk.rg_err_retries += 1;
                        let attempt = walk.rg_err_retries;
                        walk.step =
                            DiscoveryStep::NeedReportGeneral { retries, wait_until_ms: now_ms + ROOT_RG_RETRY_MS };
                        let mut line = exp_line(port_id);
                        line.put_dec_field("RG retry ", u32::from(attempt));
                        self.hw.log_event(&mut line);
                    } else {
                        walk.aborted = true;
                        self.finish_discovery_pass(port_id, now_ms);
                    }
                } else {
                    self.memory.discovery[port_index(port_id)].walk.aborted = true;
                    self.advance_discovery_expander(port_id, now_ms);
                }
            }
            DiscoveryStep::WaitDiscover { iost, num_phys, phy_id } if iost == tag => {
                self.hw.log_event(discover_line(port_id, phy_id).put_str(" err"));
                // A held PHY stays held: the failure says nothing about its disk. For the same reason the pass goes on
                // to find new devices, but must not sweep the targets it has not seen.
                self.memory.discovery[port_index(port_id)].walk.aborted = true;
                self.continue_discover(port_id, num_phys, phy_id, now_ms);
            }
            _ => {}
        }
    }

    fn advance_discovery_expander(&mut self, port_id: PortId, now_ms: u64) {
        let disc = &mut self.memory.discovery[port_index(port_id)];
        let has_more = disc.phase == DiscoveryPhase::Running && disc.walk.advance_expander();
        if !has_more {
            self.finish_discovery_pass(port_id, now_ms);
        }
    }

    /// Registers or marks an existing expander-attached target during mark-and-sweep discovery.
    ///
    /// Returns `Some((tag, changed))` or `None` if the ITCT pool is exhausted or the address is the root expander.
    fn register_remote_target(
        &mut self,
        port_id: PortId,
        parent: ExpanderNode,
        expander_phy_id: u8,
        device: &DiscoveredDevice,
        link_rate: LinkRate,
    ) -> Option<(ItctTag, bool)> {
        let DiscoveredDevice { protocol, sas_addr, .. } = *device;
        // Never duplicate the root expander (e.g. when a cascaded expander reports its uplink PHY back to root).
        if self.ports[port_index(port_id)].is_some_and(|port| port.remote_sas_addr == sas_addr) {
            return None;
        }
        if let Some(existing) = self.memory.targets.find_remote_mut(port_id, sas_addr, protocol) {
            let mut changed = false;
            existing.seen_in_pass = true;
            if existing.link_rate != link_rate {
                existing.link_rate = link_rate;
                changed = true;
            }
            if existing.parent_handle != parent.handle.index() || existing.parent_sas_addr != parent.sas_addr {
                existing.parent_handle = parent.handle.index();
                existing.parent_sas_addr = parent.sas_addr;
                existing.expander_phy_id = expander_phy_id;
                changed = true;
            }
            return Some((existing.tag, changed));
        }

        let tag = self.install_device(protocol, link_rate, sas_addr)?;
        self.memory.targets.insert(TargetRecord {
            tag,
            port_id,
            protocol,
            link_rate,
            is_direct: false,
            expander_phy_id,
            seen_in_pass: true,
            ncq_error_pending: false,
            recovery_slot: None,
            parent_handle: parent.handle.index(),
            sas_addr,
            parent_sas_addr: parent.sas_addr,
        });
        let mut line = exp_line(port_id);
        line.put_byte(b'+').put_str(protocol_name(protocol)).put_dec_field(" p=", u32::from(expander_phy_id));
        line.put_dec_field(" h=", u32::from(tag.index()));
        line.put_dec_field(" rt=", u32::from(device.routing_attribute));
        line.put_dec_field(" vp=", u32::from(device.virtual_phy));
        self.hw.log_event(&mut line);
        Some((tag, true))
    }

    fn finish_discovery_pass(&mut self, port_id: PortId, now_ms: u64) {
        let disc = &self.memory.discovery[port_index(port_id)];
        if disc.phase != DiscoveryPhase::Running {
            return;
        }
        let aborted = disc.walk.aborted;
        let mut changed = disc.walk.changed;
        let from_broadcast = disc.walk.from_broadcast;
        let restart_after = disc.walk.restart_after;

        if !aborted {
            // Sweep remote targets on this port that were not seen in the completed pass.
            for handle in (MAX_PHYS as u16)..(MAX_PHYS + pm8011_proto::sas::MAX_TARGETS) as u16 {
                let Some(target) = self.memory.targets.get(handle).copied() else { continue };
                if !target.is_direct && target.port_id == port_id && !target.seen_in_pass {
                    self.remove_remote_target(port_id, target.tag, now_ms);
                    changed = true;
                }
            }
        }

        self.topology_generation = self.topology_generation.wrapping_add(1);
        let targets = self.count_remote_targets(port_id);
        let mut line = exp_line(port_id);
        line.put_dec_field("done targets=", targets).put_dec_field(" aborted=", u32::from(aborted));
        self.hw.log_event(&mut line);
        if changed || from_broadcast {
            self.notify_broadcast(port_id);
        }
        let disc = &mut self.memory.discovery[port_index(port_id)];
        disc.phase = DiscoveryPhase::Idle;
        if restart_after {
            disc.on_broadcast(now_ms);
        } else {
            disc.on_pass_finished(targets, now_ms);
        }
    }

    /// Marks the active PHYs of a port as having a pending topology event for the host.
    fn notify_broadcast(&mut self, port_id: PortId) {
        if let Some(port) = self.ports[port_index(port_id)] {
            self.pending_broadcast_events |= u16::from(port.phy_mask);
        }
    }

    /// Ends the commands of a target behind an expander with [`StatusCode::LinkDown`] and frees its handle.
    fn remove_remote_target(&mut self, port_id: PortId, tag: ItctTag, now_ms: u64) {
        // When the transfers do not stop, the port is torn down with all its targets, and this one goes as well.
        let _ = self.abort_target(port_id, tag, &Dropped::Removed, None, &[], now_ms);
        self.clear_target_ncq_state(tag);
        self.memory.targets.clear(tag.index());
        self.hw.remove_itct(tag);
        self.itct.free(tag);
    }

    /// Forgets a target whose PHY an expander has begun to reset, and looks for it again: the expander answers before
    /// the reset ends and may send no `BROADCAST`, and until then the old handle must not pass for a disk that is back.
    #[inline(never)]
    fn on_remote_reset(&mut self, port_id: PortId, target: ItctTag, now_ms: u64) {
        // An expander keeps its handle: the targets behind it and a running pass refer to it.
        if self
            .memory
            .targets
            .get(target.index())
            .is_some_and(|record| record.tag == target && record.protocol != PhyProtocol::SasExpander)
        {
            self.remove_remote_target(port_id, target, now_ms);
            self.topology_generation = self.topology_generation.wrapping_add(1);
        }
        // The removal may have torn the port down.
        if self.ports[port_index(port_id)].is_some() {
            self.notify_broadcast(port_id);
            self.memory.discovery[port_index(port_id)].on_broadcast(now_ms);
        }
    }

    // -------------------------------------------------------------------------
    // Command completions & NCQ error recovery
    // -------------------------------------------------------------------------

    /// Ends the command of an event. An event of a command that has ended already is dropped, unless it is an error of
    /// a SATA device.
    fn complete(&mut self, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let phy = event.phy;
        let named = event.iost.and_then(|tag| Some((tag, *self.memory.iost.get(tag)?)));
        // Stock `aap2.mem` (`0x80348334`) dispatches SMP responses purely by IOST tag+generation without filtering on
        // the PHY field of the IMQ header, so allow SMP commands to complete regardless of `event.phy`.
        let Some((tag, command)) = named.filter(|(_, command)| {
            event.is_smp_response || command.is_smp() || self.port_contains_phy(command.port_id, phy)
        }) else {
            if event.is_smp_response {
                self.log_stray("IMQ: SMP orphan phy=", event, has_frame);
            } else if event.kind == EventKind::AtaError {
                self.fail_unnamed(event, has_frame, now_ms, dma);
            }
            return;
        };

        let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
        let is_failed = matches!(event.kind, EventKind::TransferError | EventKind::Unknown);

        if matches!(command.kind, CommandKind::DiscoverySmp) {
            let _ = self.hw.take_iost(tag.index());
            self.release(tag);
            if is_failed || !has_frame {
                let mut line = exp_line(command.port_id);
                line.put_hex_field("SMP err det=0x", event.detail).put_dec_field(" f=", u32::from(has_frame));
                line.put_dec_field(" len=", self.frame.bytes().len() as u32);
                self.hw.log_event(&mut line);
                self.on_discovery_smp_failed(command.port_id, tag, now_ms);
            } else {
                self.on_discovery_smp_response(command.port_id, tag, now_ms);
            }
            return;
        }

        let result = if is_failed { Err(failure) } else { self.answer(event, has_frame, tag, &command, dma) };
        match result {
            Ok(Answer::Done(outcome)) => {
                if matches!(command.kind, CommandKind::Ssp { .. } | CommandKind::Stp { .. })
                    && outcome.status != StatusCode::Ok
                {
                    self.log_io_err(command.itct, outcome);
                }
                if matches!(command.kind, CommandKind::Stp { resets_device: true, .. }) {
                    if self.abort_target(
                        command.port_id,
                        command.itct,
                        &Dropped::All,
                        Some((tag, outcome)),
                        &[tag],
                        now_ms,
                    ) {
                        self.clear_target_ncq_state(command.itct);
                    }
                } else {
                    let has_read_log = matches!(command.kind, CommandKind::Stp { reads_error_log: true, .. });
                    if has_read_log
                        && outcome.status == StatusCode::Ok
                        && let Some(target) = self.memory.targets.get_mut(command.itct.index())
                    {
                        target.ncq_error_pending = false;
                    }
                    if let CommandKind::ResetSmp { target } = command.kind
                        && outcome.status == StatusCode::Ok
                    {
                        // The aborted commands of the target complete before its reset.
                        self.on_remote_reset(command.port_id, target, now_ms);
                    }
                    self.finish(tag, outcome);
                }
            }
            Ok(Answer::TasksAborted(outcome)) => self.abort_managed(tag, &command, outcome, now_ms),
            Ok(Answer::QueueFailed { fis, residual }) => {
                self.fail_queue(command.itct, phy, Some((tag, residual)), fis, now_ms, dma);
            }
            Ok(Answer::LogRead) => self.end_recovery(command.itct, phy, tag, event.detail, now_ms, dma),
            Err(_) if matches!(command.kind, CommandKind::ReadLog) => {
                self.give_recovery_up(command.itct, StatusCode::Aborted, now_ms, dma);
            }
            Err(outcome) => {
                if matches!(command.kind, CommandKind::Ssp { .. } | CommandKind::Stp { .. }) {
                    self.log_io_err(command.itct, outcome);
                }
                if self.port_is_expander(command.port_id) {
                    let _ = self.end_behind_expander(command.port_id, tag, Some(outcome), now_ms);
                } else {
                    self.restart(phy, StatusCode::Aborted, Some((tag, outcome)), now_ms);
                }
            }
        }
    }

    /// Reads the answer of a device and passes it to the host. An error means that the state of the command is not
    /// known.
    fn answer(
        &mut self,
        event: &Event,
        has_frame: bool,
        tag: IostTag,
        command: &ActiveCommand,
        dma: &mut impl DmaEngine,
    ) -> Result<Answer, TransportOutcome> {
        let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
        let residual = self.take_residual(tag, command, event.detail)?;
        let bytes = if has_frame { self.frame.bytes() } else { &[] };
        match command.kind {
            CommandKind::Stp { ncq_tag, returns_fis, .. } => {
                let fis = device_fis(bytes);
                if event.kind == EventKind::AtaError || fis.is_some_and(|fis| fis[2] & ATA_FAILED != 0) {
                    let fis = fis.ok_or(failure)?;
                    if ncq_tag.is_some() {
                        // The event may name another command than the log of the device, so nothing is written yet.
                        return Ok(Answer::QueueFailed { fis, residual });
                    }
                    return Ok(Answer::Done(pass_fis(command, StatusCode::DeviceError, residual, &fis, dma)));
                }
                require_event(event, EventKind::Good)?;
                if event.is_sata_bit6_error() {
                    return Err(failure);
                }
                Ok(Answer::Done(match fis {
                    Some(fis) if returns_fis => pass_fis(command, StatusCode::Ok, residual, &fis, dma),
                    _ => TransportOutcome { residual, ..OK },
                }))
            }
            CommandKind::Ssp { .. } if event.kind == EventKind::Good => {
                Ok(Answer::Done(TransportOutcome { residual, ..OK }))
            }
            CommandKind::Ssp { .. } => {
                require_event(event, EventKind::Response)?;
                let response = SspResponse::parse(bytes).ok_or(failure)?;
                Ok(Answer::Done(pass_response(command, residual, &response, dma)))
            }
            CommandKind::Tmf { function, .. } => {
                let code = if event.kind == EventKind::Good {
                    TmfResponse::Complete as u8
                } else {
                    require_event(event, EventKind::Response)?;
                    SspResponse::parse(bytes).and_then(|response| response.task_code()).ok_or(failure)?
                };
                let is_done =
                    matches!(TmfResponse::from_raw(code), Some(TmfResponse::Complete | TmfResponse::Succeeded));
                let outcome = TransportOutcome { detail: u32::from(code), ..OK };
                let aborts = is_done && function != TmfFunction::QueryTask;
                Ok(if aborts { Answer::TasksAborted(outcome) } else { Answer::Done(outcome) })
            }
            CommandKind::Smp { .. } if has_frame => {
                let length = bytes.len().min(command.answer.length as usize);
                let outcome = match dma.dma_write_host(command.answer.address, &bytes[..length]) {
                    Ok(()) => TransportOutcome { residual: command.answer.length - length as u32, ..OK },
                    Err(error) => error.into(),
                };
                Ok(Answer::Done(outcome))
            }
            CommandKind::ResetSmp { .. } if has_frame && bytes.len() >= 4 && bytes[0] == 0x41 && bytes[1] == 0x91 => {
                let outcome = if bytes[2] == 0x00 {
                    OK
                } else {
                    TransportOutcome { status: StatusCode::DeviceError, residual: 0, detail: u32::from(bytes[2]) }
                };
                Ok(Answer::Done(outcome))
            }
            CommandKind::Smp { .. } | CommandKind::ResetSmp { .. } | CommandKind::DiscoverySmp => Err(failure),
            CommandKind::ReadLog => {
                require_event(event, EventKind::Good)?;
                if event.is_sata_bit6_error() {
                    return Err(failure);
                }
                if residual == 0 { Ok(Answer::LogRead) } else { Err(failure) }
            }
        }
    }

    /// Takes the entry of a command back from the hardware and returns how many bytes of its data were not transferred.
    fn take_residual(&mut self, tag: IostTag, command: &ActiveCommand, detail: u32) -> Result<u32, TransportOutcome> {
        let transferred = self.hw.take_iost(tag.index())?;
        match command.kind {
            CommandKind::Stp { .. } | CommandKind::Ssp { .. } | CommandKind::ReadLog => {
                let overrun = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail };
                command.data_len.checked_sub(transferred).ok_or(overrun)
            }
            CommandKind::Tmf { .. }
            | CommandKind::Smp { .. }
            | CommandKind::DiscoverySmp
            | CommandKind::ResetSmp { .. } => Ok(0),
        }
    }

    /// Ends the commands that a task management function has aborted in the device, then the function itself.
    fn abort_managed(&mut self, tag: IostTag, task: &ActiveCommand, outcome: TransportOutcome, now_ms: u64) {
        let CommandKind::Tmf { function, lun, managed } = task.kind else { return };
        let _ = self.abort_target(
            task.port_id,
            task.itct,
            &Dropped::Tasks { function, lun, managed },
            Some((tag, outcome)),
            &[tag],
            now_ms,
        );
    }

    /// Handles an error of a SATA/STP device that names no command: it concerns the whole queue.
    fn fail_unnamed(&mut self, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let Some(target_tag) = self.resolve_unsolicited_target(event) else { return };
        let fis = if has_frame { device_fis(self.frame.bytes()) } else { None };
        if let Some(fis) = fis {
            self.fail_queue(target_tag, event.phy, None, fis, now_ms, dma);
        } else if self.queued(target_tag).next().is_some()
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
    fn fail_queue(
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
        self.hw.release_connection(phy);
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
    fn end_recovery(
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
    fn give_recovery_up(&mut self, target_tag: ItctTag, status: StatusCode, now_ms: u64, dma: &mut impl DmaEngine) {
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

    /// Drains the events that are left in IMQ without handling commands, and returns their frames and stuck slots.
    ///
    /// Returns the bitmask of `Down` PHYs whose frame was dropped: no device sends its initial frame twice, so the
    /// caller restarts those PHYs after draining.
    fn drop_events(&mut self) -> u8 {
        let mut dropped_down = 0_u8;
        for _ in 0..EVENTS_IN_CHIP {
            let Some(words) = self.hw.next_event() else { break };
            let event = Event::parse(words);
            let has_frame =
                event.header.is_some_and(|header| self.hw.take_frame(header, event.rx_frame_kind(), &mut self.frame));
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

    /// Returns whether `port_id` is completely idle and clean so it can be preserved across `DB_SOFT_RESET`.
    fn is_port_clean_idle(&mut self, port_id: PortId) -> bool {
        let Some(port) = self.ports[port_index(port_id)] else { return false };
        if port.phy_mask == 0 || self.has_commands_on_port(port_id) {
            return false;
        }
        for phy in PhyId::ALL {
            if port.phy_mask & (1_u8 << phy.number()) != 0
                && (self.phys[index(phy)].stopping.is_some() || !self.hw.is_bdma_idle(phy))
            {
                return false;
            }
        }
        for target in self.memory.targets.iter() {
            if target.port_id == port_id && (target.recovery_slot.is_some() || target.ncq_error_pending) {
                return false;
            }
        }
        true
    }
}

impl<H: SasHw> Transport for SasTransport<'_, H> {
    fn capabilities(&self) -> Capabilities {
        Capabilities::SAS_STP
            .union(Capabilities::SAS_SSP)
            .union(Capabilities::NCQ)
            .union(Capabilities::SMP)
            .union(Capabilities::EXPANDER)
    }

    fn enabled_phys(&self) -> u32 {
        let enabled = PhyId::ALL.into_iter().filter(|phy| self.phys[index(*phy)].state != PhyState::Disabled);
        enabled.fold(0, |mask, phy| mask | (1 << phy.number()))
    }

    fn submit(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Option<TransportOutcome> {
        let result = match Opcode::from_raw(request.sqe.opcode) {
            Some(Opcode::PhyInfo) => self.phy_info(request, dma),
            Some(Opcode::PhyControl) => self.phy_control(request),
            Some(Opcode::TargetList) => self.target_list(request, dma),
            Some(Opcode::TargetReset) => self.target_reset(request),
            Some(Opcode::StpExec) => self.stp_exec(request, dma),
            Some(Opcode::SspExec) => self.ssp_exec(request, dma),
            Some(Opcode::SspTmf) => self.ssp_tmf(request),
            Some(Opcode::SmpExec) => self.smp_exec(request, dma),
            Some(
                Opcode::Nop
                | Opcode::IdentifyController
                | Opcode::EchoDma
                | Opcode::LoadWcs
                | Opcode::AsyncEvent
                | Opcode::FlashInfo
                | Opcode::FlashRead
                | Opcode::FlashWriteSector
                | Opcode::FlashSwitchBank,
            )
            | None => Err(UNSUPPORTED),
        };
        match result {
            Ok(Started::Runs) => None,
            Ok(Started::Ended(outcome)) | Err(outcome) => Some(outcome),
        }
    }

    fn poll(&mut self, now_ms: u64, dma: &mut impl DmaEngine) -> Option<Finished> {
        if let Some(finished) = self.memory.finished.pop() {
            return Some(finished);
        }
        for _ in 0..MAX_EVENTS {
            let Some(words) = self.hw.next_event() else { break };
            self.handle(words, now_ms, dma);
        }
        if self.last_tick_ms != now_ms {
            self.last_tick_ms = now_ms;
            self.tick(now_ms, dma);
        } else {
            self.drive_discovery(now_ms);
        }
        self.memory.finished.pop()
    }

    fn take_phy_events(&mut self) -> PhyEvents {
        PhyEvents {
            phy_change_mask: mem::take(&mut self.pending_phy_events),
            broadcast_mask: mem::take(&mut self.pending_broadcast_events),
        }
    }

    fn reset(&mut self, now_ms: u64) -> Result<(), DmaError> {
        self.logged_timeout_diag = false;
        let mut result = Ok(());
        let mut to_restart = 0_u8;
        let mut clean_ports = 0_u8;
        for port_id in PortId::ALL {
            if self.is_port_clean_idle(port_id) {
                clean_ports |= 1_u8 << port_id.number();
            }
        }
        // Phase 1: preserve clean idle direct & wide ports (including expanders and all discovered remote targets +
        // ITCT entries for fast Option ROM -> Linux handoff); stop all other active PHYs held in PHY_HOLD.
        for phy in PhyId::ALL {
            let bit = 1_u8 << phy.number();
            let runtime = &self.phys[index(phy)];
            let needs_stop = if runtime.stopping.is_some() {
                true
            } else {
                match runtime.state {
                    PhyState::Disabled | PhyState::Down => false,
                    PhyState::Up(_) => true,
                    PhyState::Attached(_, port_id) => clean_ports & (1_u8 << port_id.number()) == 0,
                }
            };
            if needs_stop {
                let reason = StopReason { status: StatusCode::Aborted, failed: None, restarts: false };
                if self.stop(phy, reason, now_ms).is_ok() {
                    to_restart |= bit;
                } else {
                    result = Err(DmaError::Timeout);
                }
            }
        }
        if result.is_ok() {
            // Phase 2: drain stale IMQ events while stopped PHYs are still held in PHY_HOLD.
            to_restart |= self.drop_events();
            // Phase 3: start stopped PHYs and re-enable any Disabled present PHYs after IMQ is drained.
            for phy in PhyId::ALL {
                let bit = 1_u8 << phy.number();
                let is_disabled_present = self.phys[index(phy)].state == PhyState::Disabled
                    && self.phys[index(phy)].stopping.is_none()
                    && (self.present & bit != 0);
                if to_restart & bit != 0 || is_disabled_present {
                    self.phys[index(phy)].rates = DEFAULT_RATES;
                    self.start_phy(phy, now_ms);
                }
            }
            // Phase 4: if a preserved expander port has 0 remote targets, unconditionally restart discovery on
            // `DB_SOFT_RESET` (catches drives that finished staggered backplane spin-up after cold power-on).
            for port_id in PortId::ALL {
                if clean_ports & (1_u8 << port_id.number()) != 0
                    && self.port_is_expander(port_id)
                    && self.count_remote_targets(port_id) == 0
                {
                    let disc = self.memory.discovery[port_index(port_id)];
                    if !matches!(disc.phase, DiscoveryPhase::Running) {
                        self.start_discovery_pass(port_id, false);
                    }
                }
            }
        }
        self.memory.finished.clear();
        result
    }
}

/// A frame that starts a command.
enum Outgoing<'a> {
    /// A FIS of the host.
    Stp { command: &'a StpExecCmd, protocol: StpProtocol, ncq_recovery: bool },
    /// A SCSI command.
    Ssp(&'a SspExecCmd),
    /// A task management function.
    Task { lun: &'a [u8; 8], function: TmfFunction, managed: Option<IostTag> },
    /// An inline SMP request (`4..=52` bytes).
    SmpInline(&'a [u8]),
    /// An indirect SMP request (`53..=1028` bytes, body in DDR).
    SmpIndirect { header: [u8; 4], total_len: usize },
    /// The read of the log of the errors of NCQ by the firmware itself.
    ReadLog,
}

impl Outgoing<'_> {
    /// Returns the slot with the frame, `None` for a request that does not fit.
    fn slot(&self, tags: Tags) -> Option<Slot> {
        match *self {
            Self::Stp { command, protocol, ncq_recovery } => {
                Some(Slot::stp_command(tags, &command.fis, protocol, command.ncq_tag, ncq_recovery))
            }
            Self::Ssp(command) => Some(Slot::ssp_command(tags, command)),
            Self::Task { lun, function, managed } => Some(Slot::ssp_task(tags, lun, function, managed)),
            Self::SmpInline(request) => Slot::smp_request(tags, request),
            Self::SmpIndirect { header, total_len } => Slot::smp_indirect(tags, header, total_len),
            Self::ReadLog => Some(Slot::stp_read_log(tags)),
        }
    }
}

/// The commands that a device has dropped.
enum Dropped {
    /// All commands on the target, after `DEVICE RESET` or `SRST` deassert.
    All,
    /// Target removed by the discovery sweep or after its reset: complete with [`StatusCode::LinkDown`].
    Removed,
    /// All that are queued, after an error of NCQ.
    Queue,
    /// Those that a task management function is about.
    Tasks { function: TmfFunction, lun: [u8; 8], managed: Option<IostTag> },
}

impl Dropped {
    const fn status(&self) -> StatusCode {
        match self {
            Self::Removed => StatusCode::LinkDown,
            Self::All | Self::Queue | Self::Tasks { .. } => StatusCode::Aborted,
        }
    }

    /// Returns whether a command of the device is one of them.
    fn contains(&self, tag: IostTag, command: &ActiveCommand) -> bool {
        match (self, command.kind) {
            (Self::All | Self::Removed, _) => true,
            (Self::Queue, _) => command.ncq_tag().is_some(),
            (Self::Tasks { function, lun, managed }, CommandKind::Ssp { lun: other }) => match function {
                TmfFunction::AbortTask => *managed == Some(tag),
                TmfFunction::AbortTaskSet | TmfFunction::ClearTaskSet | TmfFunction::LogicalUnitReset => *lun == other,
                TmfFunction::ItNexusReset => true,
                TmfFunction::QueryTask => false,
            },
            (Self::Tasks { .. }, _) => false,
        }
    }
}

/// What has become of a command that was accepted.
enum Started {
    /// It has ended at once.
    Ended(TransportOutcome),
    /// [`Transport::poll`] will report it.
    Runs,
}

/// What an answer of a device means.
enum Answer {
    /// The command has ended.
    Done(TransportOutcome),
    /// The task management function has ended, and the device has dropped the commands it is about.
    TasksAborted(TransportOutcome),
    /// The device has reported an error of NCQ and has dropped its whole queue.
    QueueFailed {
        /// The FIS with the error.
        fis: [u8; FIS_SIZE],
        /// The bytes of the command of the event that were not transferred.
        residual: u32,
    },
    /// The log of the errors of NCQ is in the memory.
    LogRead,
}

const OK: TransportOutcome = TransportOutcome::from_status(StatusCode::Ok);
const INVALID: TransportOutcome = TransportOutcome::from_status(StatusCode::InvalidParam);
const UNSUPPORTED: TransportOutcome = TransportOutcome::from_status(StatusCode::Unsupported);
const LINK_DOWN: TransportOutcome = TransportOutcome::from_status(StatusCode::LinkDown);
const BUSY: TransportOutcome = TransportOutcome::from_status(StatusCode::Busy);
const ABORTED: TransportOutcome = TransportOutcome::from_status(StatusCode::Aborted);

/// Returns the place of a PHY in an array.
fn index(phy: PhyId) -> usize {
    usize::from(phy.number())
}

/// Returns the place of a hardware port in an array.
fn port_index(port: PortId) -> usize {
    usize::from(port.number())
}

/// Returns whether a protocol resets the device: such a frame goes out whatever the device works on.
const fn is_ata_reset(protocol: StpProtocol) -> bool {
    match protocol {
        StpProtocol::SrstAssert | StpProtocol::SrstDeassert | StpProtocol::DeviceReset => true,
        StpProtocol::NonData | StpProtocol::Pio | StpProtocol::Dma | StpProtocol::Ncq => false,
    }
}

/// Returns the start of a line of the log about a PHY.
#[inline(never)]
fn phy_line(phy: PhyId) -> LineBuf {
    let mut line = LineBuf::new();
    line.put_dec_field("PHY ", u32::from(phy.number())).put_str(": ");
    line
}

/// Returns the start of a line of the log about expander discovery on a port.
#[inline(never)]
fn exp_line(port_id: PortId) -> LineBuf {
    let mut line = LineBuf::new();
    line.put_dec_field("EXP P", u32::from(port_id.number())).put_str(": ");
    line
}

/// Returns the start of a line of the log about the `DISCOVER` of an expander PHY.
#[inline(never)]
fn discover_line(port_id: PortId, phy_id: u8) -> LineBuf {
    let mut line = exp_line(port_id);
    line.put_dec_field("DISC p=", u32::from(phy_id));
    line
}

/// Returns the name of the kind of a device for the log.
const fn protocol_name(protocol: PhyProtocol) -> &'static str {
    match protocol {
        PhyProtocol::None => "?",
        PhyProtocol::Sata => "SATA",
        PhyProtocol::SasSsp => "SAS",
        PhyProtocol::SasExpander => "EXP",
    }
}

/// Returns the name of a rate for the log.
const fn rate_name(rate: LinkRate) -> &'static str {
    match rate {
        LinkRate::Unknown => "?",
        LinkRate::Gen1 => "1.5G",
        LinkRate::Gen2 => "3G",
        LinkRate::Gen3 => "6G",
    }
}

fn require(is_valid: bool) -> Result<(), TransportOutcome> {
    if is_valid { Ok(()) } else { Err(INVALID) }
}

/// Refuses an event of another kind: the state of its command is not known.
fn require_event(event: &Event, kind: EventKind) -> Result<(), TransportOutcome> {
    let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
    if event.kind == kind { Ok(()) } else { Err(failure) }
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

/// Writes the registers of a SATA device to the host and returns the result with them.
fn pass_fis(
    command: &ActiveCommand,
    status: StatusCode,
    residual: u32,
    fis: &[u8; FIS_SIZE],
    dma: &mut impl DmaEngine,
) -> TransportOutcome {
    let mut answer = *fis;
    if fis[0] != FIS_REG_D2H {
        // Set Device Bits has the status and the error at the same places and tags where D2H has the LBA.
        answer = [0; FIS_SIZE];
        (answer[0], answer[2], answer[3]) = (FIS_REG_D2H, fis[2], fis[3]);
    }
    let has_buffer = command.answer.length as usize >= FIS_SIZE;
    if has_buffer && let Err(error) = dma.dma_write_host(command.answer.address, &answer) {
        return error.into();
    }
    fis_outcome(fis, status, residual, if has_buffer { FIS_SIZE as u8 } else { 0 })
}

/// Returns the result with the status and the error of a FIS, of which the host has got `fis_len` bytes.
fn fis_outcome(fis: &[u8; FIS_SIZE], status: StatusCode, residual: u32, fis_len: u8) -> TransportOutcome {
    TransportOutcome { status, residual, detail: StpDetail { status: fis[2], error: fis[3], fis_len }.to_raw() }
}

/// Writes the sense data of a SAS device to the host and returns the result with its status.
fn pass_response(
    command: &ActiveCommand,
    residual: u32,
    response: &SspResponse<'_>,
    dma: &mut impl DmaEngine,
) -> TransportOutcome {
    let is_good = response.status == 0 && response.data_present != DataPresent::Response;
    let status = if is_good { StatusCode::Ok } else { StatusCode::DeviceError };
    // The length has one byte in the completion.
    let capacity = command.answer.length.min(u32::from(u8::MAX)) as usize;
    let sense = match response.data_present {
        DataPresent::Sense => &response.data[..capacity.min(response.data.len())],
        DataPresent::None | DataPresent::Response => &[],
    };
    if !sense.is_empty()
        && let Err(error) = dma.dma_write_host(command.answer.address, sense)
    {
        return error.into();
    }
    let (sense_len, data_present) = (sense.len() as u8, response.data_present as u8);
    let detail = SspDetail { status: response.status, sense_len, data_present }.to_raw();
    TransportOutcome { status, residual, detail }
}
