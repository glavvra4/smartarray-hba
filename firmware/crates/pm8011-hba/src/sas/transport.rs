//! The transport of the disks: `PHY_INFO`, `PHY_CONTROL`, `STP_EXEC`, `SSP_EXEC`, `SSP_TMF` and `SMP_EXEC`
//! (`docs/protocol.md`, 7.4 to 7.9) over a [`SasHw`].
//!
//! Every PHY is a port of its own with at most one device. A command is reported to the host only when no transfer of
//! it can run any more. After an error of a transfer that is known only once its PHY is stopped, so such an error
//! restarts the PHY, and the other commands of the device end as [`StatusCode::Aborted`].

use core::mem;

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::PhyId;
use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Direction, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::{
    DataPresent, FIS_REG_D2H, FIS_SIZE, LinkRate, MAX_PHYS, PhyAction, PhyControlCmd, PhyInfoTable, SmpExecCmd,
    SspDetail, SspExecCmd, SspTmfCmd, StpDetail, StpExecCmd, StpProtocol, TmfFunction, TmfResponse,
};

use super::frame::{
    Event, EventKind, FIS_SET_DEVICE_BITS, IdentifiedDevice, MAX_SMP_REQUEST, NCQ_LOG_SIZE, READ_LOG_EXT,
    ReceivedFrame, Slot, SspResponse, Tags, blamed_command, device_fis,
};
use super::iost::{
    Access, ActiveCommand, AnswerBuffer, CommandKind, Data, IOST_COUNT, IostEntry, IostKind, IostPool, IostTag, Place,
};
use super::itct::{ItctDevice, ItctEntry, ItctPool};
use super::phy::{DEFAULT_RATES, Device, DeviceKind, PhyRuntime, PhyState, Recovery, SasHw, SasHwError, StopReason};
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

/// The large tables of a [`SasTransport`]: they do not belong on the stack.
pub struct SasMemory {
    iost: IostPool,
    finished: FinishedQueue,
}

impl SasMemory {
    /// Returns empty tables.
    pub const fn new() -> Self {
        Self { iost: IostPool::new(), finished: FinishedQueue::new() }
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
    phys: [PhyRuntime; MAX_PHYS],
    itct: ItctPool,
    lists: ListPool,
    memory: &'a mut SasMemory,
    frame: ReceivedFrame,
    last_tick_ms: u64,
    /// The PHYs whose state has changed since [`Transport::take_phy_events`], one bit for each.
    pending_phy_events: u16,
    /// The PHYs that have received a SAS BROADCAST since [`Transport::take_phy_events`], one bit for each.
    pending_broadcast_events: u16,
}

impl<'a, H: SasHw> SasTransport<'a, H> {
    /// Starts the PHYs of the mask, or all of them when it is 0, that is not known.
    pub fn new(mut hw: H, memory: &'a mut SasMemory, present_mask: u8) -> Self {
        let present = if present_mask == 0 { 0xff } else { present_mask };
        let mut phys = [const { PhyRuntime::new() }; MAX_PHYS];
        for (phy, runtime) in PhyId::ALL.into_iter().zip(&mut phys) {
            if present & (1 << phy.number()) != 0 {
                hw.start_phy(phy, runtime.rates);
                runtime.state = PhyState::Down;
            }
        }
        let (itct, lists, frame) = (ItctPool::new(), ListPool::default(), ReceivedFrame::new());
        Self {
            hw,
            present,
            phys,
            itct,
            lists,
            memory,
            frame,
            last_tick_ms: 0,
            pending_phy_events: 0,
            pending_broadcast_events: 0,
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
            *entry = self.phys[index(phy)].info(phy, self.present & (1 << phy.number()) != 0, counters);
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
                let is_sata = runtime.device().is_some_and(|device| matches!(device.kind, DeviceKind::Sata(_)));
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

    /// Sends a FIS to a SATA device.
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

        let (phy, device) = self.target(sqe.target_id)?;
        require(matches!(device.kind, DeviceKind::Sata(_)))?;
        require(ncq_tag.is_none() || self.queued(phy).all(|(_, other)| other.ncq_tag() != ncq_tag))?;
        if !is_ata_reset(protocol) && !self.accepts_ata(phy, ncq_tag.is_some()) {
            return Err(BUSY);
        }
        let (data, list) = self.place_data(request, dma)?;
        let returns_fis = command.stp_flags & StpExecCmd::RETURN_D2H_ALWAYS != 0;
        let recovers = command.stp_flags & StpExecCmd::READ_LOG_EXT_RECOVERY != 0;
        let reads_error_log = device.ncq_error_pending && has_data && command.fis[2] == READ_LOG_EXT;
        let ncq_recovery = reads_error_log || (device.ncq_error_pending && protocol == StpProtocol::SrstDeassert);
        let resets_device = matches!(protocol, StpProtocol::DeviceReset | StpProtocol::SrstDeassert);
        let kind = CommandKind::Stp { ncq_tag, returns_fis, recovers, reads_error_log, resets_device };
        let iost_kind = if returns_fis { IostKind::StpWithFis } else { IostKind::Stp };
        let active = ActiveCommand { list, answer, ..new_command(request, phy, kind) };
        self.launch(&device, active, iost_kind, data, &Outgoing::Stp { command: &command, protocol, ncq_recovery })
    }

    /// Sends a SCSI command to a SAS device.
    fn ssp_exec(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = SspExecCmd::from_bytes(&sqe.cmd);
        let flags = SqeFlags::from_raw(sqe.flags).ok_or(INVALID)?;
        require(command.is_valid() && !flags.is_ncq())?;
        let answer = answer_buffer(request, u32::from(command.aux_len))?;

        let (phy, device) = self.target(sqe.target_id)?;
        require(matches!(device.kind, DeviceKind::Sas(_)))?;
        let (data, list) = self.place_data(request, dma)?;
        let kind = CommandKind::Ssp { lun: command.lun };
        let active = ActiveCommand { list, answer, ..new_command(request, phy, kind) };
        self.launch(&device, active, IostKind::Ssp, data, &Outgoing::Ssp(&command))
    }

    /// Sends a task management function to a SAS device.
    fn ssp_tmf(&mut self, request: &Request<'_>) -> Result<Started, TransportOutcome> {
        let sqe = request.sqe;
        let command = SspTmfCmd::from_bytes(&sqe.cmd);
        let allowed = Sqe { target_id: sqe.target_id, cmd: sqe.cmd, ..bare(sqe, Direction::None) };
        require(*sqe == allowed && command.is_valid())?;
        let function = TmfFunction::from_raw(command.function).ok_or(INVALID)?;

        let (phy, device) = self.target(sqe.target_id)?;
        require(matches!(device.kind, DeviceKind::Sas(_)))?;
        let id = function.has_managed_tag().then_some(CommandId { tag: command.managed_tag, ..request.id });
        let is_managed = |other: &ActiveCommand| id.is_some() && other.id == id && other.phy == phy;
        let managed = self.memory.iost.iter().find(|(_, other)| is_managed(other));
        let managed = managed.map(|(tag, _)| tag);
        if id.is_some() && managed.is_none() {
            // The command has ended while the host was asking: there is nothing left to manage.
            return Ok(Started::Ended(TransportOutcome { detail: TmfResponse::Complete as u32, ..OK }));
        }
        let active = new_command(request, phy, CommandKind::Tmf { function, lun: command.lun, managed });
        let frame = Outgoing::Task { lun: &command.lun, function, managed };
        self.launch(&device, active, IostKind::Management, Data::None, &frame)
    }

    /// Sends a request to an expander.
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
        require(*sqe == allowed && command.is_valid() && sqe.data_len != 0)?;
        require(request.limit.reaches(sqe.sgl_addr, u64::from(sqe.data_len)))?;
        let answer = answer_buffer(request, command.resp_len)?;

        let (phy, device) = self.target(sqe.target_id)?;
        require(matches!(device.kind, DeviceKind::Expander(_)))?;
        let mut buffer = [0_u8; MAX_SMP_REQUEST];
        // The form of a slot for a longer request is not established.
        let body = buffer.get_mut(..sqe.data_len as usize).ok_or(UNSUPPORTED)?;
        dma.dma_read_host(sqe.sgl_addr, body)?;
        let active = ActiveCommand { answer, ..new_command(request, phy, CommandKind::Smp) };
        self.launch(&device, active, IostKind::Management, Data::None, &Outgoing::Smp(body))
    }

    /// Returns the PHY and the device of a `target_id`: the number of a PHY or a handle.
    fn target(&self, target_id: u16) -> Result<(PhyId, Device), TransportOutcome> {
        for phy in PhyId::ALL {
            let runtime = &self.phys[index(phy)];
            let device = runtime.device();
            let is_handle = device.is_some_and(|device| device.tag.index() == target_id);
            if u16::from(phy.number()) == target_id || is_handle {
                let device = device.ok_or(LINK_DOWN)?;
                let is_busy = runtime.stopping.is_some() || device.recovery.is_some();
                return if is_busy { Err(BUSY) } else { Ok((phy, *device)) };
            }
        }
        Err(LINK_DOWN)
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

    /// Gives a command to the hardware. Nothing of it stays when that fails.
    fn launch(
        &mut self,
        device: &Device,
        command: ActiveCommand,
        kind: IostKind,
        data: Data,
        frame: &Outgoing<'_>,
    ) -> Result<Started, TransportOutcome> {
        let Some(tag) = self.memory.iost.allocate(ActiveCommand { data_len: data.length(), ..command }) else {
            if let Some(slot) = command.list {
                self.lists.free(slot);
            }
            return Err(BUSY);
        };
        let Some(slot) = frame.slot(Tags { itct: device.tag, iost: tag }) else {
            self.release(tag);
            return Err(INVALID);
        };
        let written = self.hw.write_iost(tag.index(), &IostEntry::new(kind, device.tag, tag, data));
        if let Err(error) = written.and_then(|()| self.hw.send(command.phy, &slot)) {
            self.release(tag);
            return Err(error.into());
        }
        Ok(Started::Runs)
    }

    /// Returns whether the PHY has any active command in the IOST.
    fn has_commands(&self, phy: PhyId) -> bool {
        self.memory.iost.iter().any(|(_, command)| command.phy == phy)
    }

    /// Returns the queued commands of a PHY.
    fn queued(&self, phy: PhyId) -> impl Iterator<Item = (IostTag, &ActiveCommand)> {
        self.memory.iost.iter().filter(move |(_, command)| command.phy == phy && command.ncq_tag().is_some())
    }

    /// Returns whether the SATA device of a PHY may get one more command: it works either on its queue or on one
    /// command that is not queued.
    fn accepts_ata(&self, phy: PhyId, is_queued: bool) -> bool {
        let mut others = self.memory.iost.iter().filter(|(_, command)| command.phy == phy);
        others.all(|(_, command)| is_queued && command.ncq_tag().is_some())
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

    /// Ends the commands of a PHY that its device has dropped as aborted, then the one in `failed` with its own result.
    /// The other commands of the device go on. The entries of the commands in `taken` have come back from the hardware
    /// already.
    ///
    /// Data of the commands may still be on its way to the memory of the host. When it does not get there in time, the
    /// PHY restarts, all its commands end, and the result is `false`.
    fn abort(
        &mut self,
        phy: PhyId,
        dropped: &Dropped,
        failed: (IostTag, TransportOutcome),
        taken: &[IostTag],
        now_ms: u64,
    ) -> bool {
        if !self.hw.pause_phy_bdma(phy) {
            self.hw.resume_phy_bdma(phy);
            self.restart(phy, StatusCode::Aborted, Some(failed), now_ms);
            return false;
        }
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, command)) = self.memory.iost.at(number) else { continue };
            if command.phy == phy && tag != failed.0 && dropped.contains(tag, command) {
                self.take_back(tag, taken);
                self.finish(tag, ABORTED);
            }
        }
        self.take_back(failed.0, taken);
        self.finish(failed.0, failed.1);
        self.hw.resume_phy_bdma(phy);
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

    /// Stops a PHY, forgets its device and ends its commands. When its transfers do not end, the commands stay and
    /// [`SasTransport::tick`] looks again.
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

    /// Forgets the device of a PHY whose transfers have ended, ends its commands, the one with its own result last, and
    /// starts the PHY again when the reason says so.
    fn end_stop(&mut self, phy: PhyId, reason: StopReason, now_ms: u64) {
        let device = self.phys[index(phy)].device().copied();
        self.phys[index(phy)].stopping = None;
        self.set_state(phy, PhyState::Disabled);
        if let Some(device) = device {
            self.hw.release_connection(phy);
            self.hw.detach(phy, device.tag);
            self.itct.free(device.tag);
        }
        let recovery = device.and_then(|device| device.recovery);
        if recovery.is_some() {
            self.log_recovery(phy, "fail");
        }
        let is_reset = reason.restarts && reason.status != StatusCode::LinkDown;
        self.hw.log_event(phy_line(phy).put_str(if is_reset { "reset" } else { "down" }));

        let failed = reason.failed.or(recovery.and_then(|recovery| recovery.named));
        for number in 0..IOST_COUNT as u16 {
            let Some((tag, command)) = self.memory.iost.at(number) else { continue };
            if command.phy == phy && failed.is_none_or(|(other, _)| other != tag) {
                let status = if command.is_expired(now_ms) { StatusCode::Timeout } else { reason.status };
                self.finish(tag, TransportOutcome::from_status(status));
            }
        }
        if let Some((tag, outcome)) = failed {
            self.finish(tag, outcome);
        }
        if reason.restarts {
            self.start_phy(phy, now_ms);
        }
    }

    /// Restarts a PHY after an error, unless it is stopping already.
    fn restart(&mut self, phy: PhyId, status: StatusCode, failed: Option<(IostTag, TransportOutcome)>, now_ms: u64) {
        if self.phys[index(phy)].stopping.is_none() {
            // A PHY that does not stop is kept for the next tick.
            let _ = self.stop(phy, StopReason { status, failed, restarts: true }, now_ms);
        }
    }

    /// Looks after the links and the limits of time.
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
            let is_silent = match runtime.state {
                PhyState::Disabled => continue,
                PhyState::Down => {
                    self.wait_for_link(phy, now_ms);
                    continue;
                }
                PhyState::Up(_) => now_ms.saturating_sub(runtime.up_since_ms) >= IDENTIFY_TIMEOUT_MS,
                PhyState::Attached(..) => false,
            };
            let events = self.hw.take_link_events(phy);
            if events.is_lost || is_silent {
                if self.phys[index(phy)].device().is_some_and(|device| device.recovery.is_some()) {
                    self.give_recovery_up(phy, StatusCode::LinkDown, now_ms, dma);
                } else {
                    self.restart(phy, StatusCode::LinkDown, None, now_ms);
                }
            } else if events.has_broadcast {
                self.pending_broadcast_events |= 1 << phy.number();
            }
        }
        let expired = self.memory.iost.iter().filter(|(_, command)| command.is_expired(now_ms));
        let expired = expired.fold(0_u8, |phys, (_, command)| phys | (1 << command.phy.number()));
        for phy in PhyId::ALL {
            if expired & (1 << phy.number()) != 0 {
                if self.phys[index(phy)].device().is_some_and(|device| device.recovery.is_some()) {
                    self.give_recovery_up(phy, StatusCode::Aborted, now_ms, dma);
                } else {
                    self.restart(phy, StatusCode::Aborted, None, now_ms);
                }
            }
        }
    }

    /// Takes a link that is ready, or starts the PHY again: once for a signal, as the stock firmware does, and each
    /// time the limit is over.
    fn wait_for_link(&mut self, phy: PhyId, now_ms: u64) {
        if let Some(rate) = self.hw.accept_link(phy) {
            self.set_state(phy, PhyState::Up(rate));
            self.phys[index(phy)].up_since_ms = now_ms;
            self.hw.log_event(phy_line(phy).put_str("up ").put_str(rate_name(rate)));
            return;
        }
        let runtime = &mut self.phys[index(phy)];
        // The stack may start long after the clock, and the start itself does not know the time.
        let started_ms = *runtime.started_ms.get_or_insert(now_ms);
        let has_new_signal = self.hw.take_link_events(phy).has_signal && !runtime.saw_signal;
        if has_new_signal || now_ms.saturating_sub(started_ms) >= LINK_RETRY_MS {
            self.start_phy(phy, now_ms);
            self.phys[index(phy)].saw_signal = has_new_signal;
        }
    }

    fn handle(&mut self, words: [u32; 4], now_ms: u64, dma: &mut impl DmaEngine) {
        let event = Event::parse(words);
        let has_frame = event.header.is_some_and(|header| self.hw.take_frame(header, &mut self.frame));
        if let Some(name) = event.kind.error_name() {
            self.log_error(name, event.phy, event.detail);
        }
        match event.kind {
            EventKind::Received => {
                let command = event.iost.and_then(|tag| self.memory.iost.get(tag));
                let is_smp = command.is_some_and(|other| other.kind == CommandKind::Smp && other.phy == event.phy);
                if is_smp && !(has_frame && self.frame.is_identify()) {
                    self.complete(&event, has_frame, now_ms, dma);
                } else if has_frame {
                    self.receive(event.phy, now_ms, dma);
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

    fn log_error(&mut self, name: &str, phy: PhyId, detail: u32) {
        let mut line = LineBuf::new();
        line.put_str("IMQ: ").put_str(name).put_str(" phy=").put_u32_dec(u32::from(phy.number()));
        line.put_str(" detail=0x").put_hex(detail);
        self.hw.log_event(&mut line);
    }

    fn log_recovery(&mut self, phy: PhyId, step: &str) {
        let mut line = LineBuf::new();
        line.put_str("NCQ recovery phy=").put_u32_dec(u32::from(phy.number())).put_byte(b' ').put_str(step);
        self.hw.log_event(&mut line);
    }

    /// Gives the slot of a data descriptor back and ends its command. The data of the command has not moved, so its PHY
    /// restarts.
    fn free_stuck_slot(&mut self, element: u32, status: u32, detail: u32, now_ms: u64) {
        let mut line = LineBuf::new();
        line.put_str("IMQ: the slot 0x").put_hex(element);
        let Some(slot) = self.hw.stuck_slot(element) else {
            self.hw.log_event(line.put_str(" is not in a queue of descriptors"));
            return;
        };
        let command = self.memory.iost.get(slot.iost).copied();
        let Some(command) = command.filter(|_| status == SLOT_IS_STUCK) else {
            line.put_str(" of the tag 0x").put_hex_u16(slot.iost.raw()).put_str(" has no command to end");
            self.hw.log_event(&mut line);
            self.hw.free_stuck_slot(element, slot.space);
            return;
        };
        let space = self.hw.data_space(slot.iost.index());
        self.hw.free_stuck_slot(element, space);
        let outcome = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail };
        // The read of the log has no result: the command whose error it is about has one.
        let failed = (command.kind != CommandKind::ReadLog).then_some((slot.iost, outcome));
        self.restart(command.phy, StatusCode::Aborted, failed, now_ms);
    }

    /// Takes a frame that no command has asked for: the name of a new device, or the bits that a SATA device sets when
    /// something has happened to its queue.
    fn receive(&mut self, phy: PhyId, now_ms: u64, dma: &mut impl DmaEngine) {
        let device = self.phys[index(phy)].device();
        let is_sata = device.is_some_and(|device| matches!(device.kind, DeviceKind::Sata(_)));
        let fis = if self.frame.is_identify() { None } else { device_fis(self.frame.bytes()) };
        let Some(fis) = fis.filter(|fis| is_sata && fis[0] == FIS_SET_DEVICE_BITS) else {
            return self.attach(phy, now_ms);
        };
        let has_failed = fis[2] & ATA_FAILED != 0;
        let name = if has_failed { "AtaError" } else { "SetDeviceBits" };
        self.log_error(name, phy, u32::from(u16::from_le_bytes([fis[2], fis[3]])));
        if has_failed {
            self.fail_queue(phy, None, fis, now_ms, dma);
        }
    }

    /// Takes the device that has named itself in the received frame.
    fn attach(&mut self, phy: PhyId, now_ms: u64) {
        if self.phys[index(phy)].state == PhyState::Down {
            // The frame may be faster than the look at the link.
            self.wait_for_link(phy, now_ms);
        }
        let PhyState::Up(rate) = self.phys[index(phy)].state else { return };
        let (kind, itct_device) = if self.frame.is_identify() {
            let Some(device) = IdentifiedDevice::parse(self.frame.bytes()) else { return };
            let address = device.sas_address;
            let kind = if device.is_expander { DeviceKind::Expander(address) } else { DeviceKind::Sas(address) };
            (kind, ItctDevice::Sas(address))
        } else {
            match self.frame.fis() {
                Some(fis) if fis[0] == FIS_REG_D2H => (DeviceKind::Sata(*fis), ItctDevice::Sata),
                _ => return,
            }
        };
        let Some(tag) = self.itct.allocate() else { return };
        self.hw.attach(phy, tag, &ItctEntry::new(itct_device, rate, tag));
        let device = Device { tag, kind, recovery: None, ncq_error_pending: false };
        self.set_state(phy, PhyState::Attached(rate, device));
        let text = if matches!(kind, DeviceKind::Sata(_)) { "attached SATA h=" } else { "attached SAS h=" };
        self.hw.log_event(phy_line(phy).put_str(text).put_u32_dec(u32::from(tag.index())));
    }

    /// Ends the command of an event. An event of a command that has ended already is dropped, unless it is an error of
    /// a SATA device.
    fn complete(&mut self, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let phy = event.phy;
        let named = event.iost.and_then(|tag| Some((tag, *self.memory.iost.get(tag)?)));
        let Some((tag, command)) = named.filter(|(_, command)| command.phy == phy) else {
            if event.kind == EventKind::AtaError {
                self.fail_unnamed(phy, has_frame, now_ms, dma);
            }
            return;
        };

        let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
        let is_failed = matches!(event.kind, EventKind::TransferError | EventKind::Unknown);
        let result = if is_failed { Err(failure) } else { self.answer(event, has_frame, tag, &command, dma) };
        match result {
            Ok(Answer::Done(outcome)) => {
                if matches!(command.kind, CommandKind::Stp { resets_device: true, .. }) {
                    if self.abort(phy, &Dropped::All, (tag, outcome), &[tag], now_ms)
                        && let Some(device) = self.phys[index(phy)].device_mut()
                    {
                        let itct_tag = device.tag;
                        device.ncq_error_pending = false;
                        self.hw.set_recovery(itct_tag, false);
                    }
                } else {
                    let has_read_log = matches!(command.kind, CommandKind::Stp { reads_error_log: true, .. });
                    if has_read_log
                        && outcome.status == StatusCode::Ok
                        && let Some(device) = self.phys[index(phy)].device_mut()
                    {
                        device.ncq_error_pending = false;
                    }
                    self.finish(tag, outcome);
                }
            }
            Ok(Answer::TasksAborted(outcome)) => self.abort_managed(tag, &command, outcome, now_ms),
            Ok(Answer::QueueFailed { fis, residual }) => {
                self.fail_queue(phy, Some((tag, residual)), fis, now_ms, dma);
            }
            Ok(Answer::LogRead) => self.end_recovery(phy, tag, event.detail, now_ms, dma),
            Err(_) if command.kind == CommandKind::ReadLog => {
                self.give_recovery_up(phy, StatusCode::Aborted, now_ms, dma);
            }
            Err(outcome) => self.restart(phy, StatusCode::Aborted, Some((tag, outcome)), now_ms),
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
            CommandKind::Smp if has_frame => {
                let length = bytes.len().min(command.answer.length as usize);
                let outcome = match dma.dma_write_host(command.answer.address, &bytes[..length]) {
                    Ok(()) => TransportOutcome { residual: command.answer.length - length as u32, ..OK },
                    Err(error) => error.into(),
                };
                Ok(Answer::Done(outcome))
            }
            CommandKind::Smp => Err(failure),
            CommandKind::ReadLog => {
                require_event(event, EventKind::Good)?;
                if residual == 0 { Ok(Answer::LogRead) } else { Err(failure) }
            }
        }
    }

    /// Takes the entry of a command back from the hardware and returns how many bytes of its data were not transferred.
    ///
    /// More bytes than the command has are an error: they went to memory that is not its own.
    fn take_residual(&mut self, tag: IostTag, command: &ActiveCommand, detail: u32) -> Result<u32, TransportOutcome> {
        let transferred = self.hw.take_iost(tag.index())?;
        match command.kind {
            CommandKind::Stp { .. } | CommandKind::Ssp { .. } | CommandKind::ReadLog => {
                let overrun = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail };
                command.data_len.checked_sub(transferred).ok_or(overrun)
            }
            // They have no data, only frames.
            CommandKind::Tmf { .. } | CommandKind::Smp => Ok(0),
        }
    }

    /// Ends the commands that a task management function has aborted in the device, then the function itself.
    fn abort_managed(&mut self, tag: IostTag, task: &ActiveCommand, outcome: TransportOutcome, now_ms: u64) {
        let CommandKind::Tmf { function, lun, managed } = task.kind else { return };
        self.abort(task.phy, &Dropped::Tasks { function, lun, managed }, (tag, outcome), &[tag], now_ms);
    }

    /// Handles an error of a SATA device that names no command: it concerns the whole queue.
    fn fail_unnamed(&mut self, phy: PhyId, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let fis = if has_frame { device_fis(self.frame.bytes()) } else { None };
        if let Some(fis) = fis {
            self.fail_queue(phy, None, fis, now_ms, dma);
        } else if self.queued(phy).next().is_some() {
            self.restart(phy, StatusCode::Aborted, None, now_ms);
        }
    }

    /// Handles an error of NCQ: the device has dropped its queue and takes no command until its log is read. `named` is
    /// the command that the event is about and what was not transferred of its data.
    ///
    /// The FIS goes to the buffer of a command only when it is known to be about that command.
    fn fail_queue(
        &mut self,
        phy: PhyId,
        named: Option<(IostTag, u32)>,
        fis: [u8; FIS_SIZE],
        now_ms: u64,
        dma: &mut impl DmaEngine,
    ) {
        let command = named.and_then(|(tag, residual)| Some((tag, residual, *self.memory.iost.get(tag)?)));
        let Some((first, _)) = self.queued(phy).next() else { return };
        let recovers = match &command {
            Some((_, _, command)) => command.recovers(),
            None => self.queued(phy).any(|(_, command)| command.recovers()),
        };
        let Some(device) = self.phys[index(phy)].device_mut() else { return };
        if device.recovery.is_some() {
            return;
        }
        self.hw.release_connection(phy);
        if !recovers {
            // The link stays: its reset would erase the log, which the host is going to read.
            let itct_tag = device.tag;
            device.ncq_error_pending = true;
            let aborted = match command {
                Some((tag, residual, command)) => {
                    let outcome = pass_fis(&command, StatusCode::DeviceError, residual, &fis, dma);
                    self.abort(phy, &Dropped::Queue, (tag, outcome), &[tag], now_ms)
                }
                // The host has to learn of the error, and the length 0 of the FIS says that the command is not known.
                None => {
                    let outcome = fis_outcome(&fis, StatusCode::DeviceError, 0, 0);
                    self.abort(phy, &Dropped::Queue, (first, outcome), &[], now_ms)
                }
            };
            if aborted {
                self.hw.set_recovery(itct_tag, false);
            }
            return;
        }
        let named = command.map(|(tag, residual, _)| (tag, fis_outcome(&fis, StatusCode::DeviceError, residual, 0)));
        device.recovery = Some(Recovery { fis, named });
        let device = *device;
        self.log_recovery(phy, "start");
        self.hw.set_recovery(device.tag, true);
        let place = Place::Ddr(self.hw.log_address(phy));
        let data = Data::Transfer { access: Access::Read, length: NCQ_LOG_SIZE as u32, place };
        let read_log = ActiveCommand {
            id: None,
            phy,
            kind: CommandKind::ReadLog,
            data_len: 0,
            answer: AnswerBuffer { address: 0, length: 0 },
            list: None,
            deadline_ms: Some(now_ms + READ_LOG_TIMEOUT_MS),
        };
        if self.launch(&device, read_log, IostKind::Stp, data, &Outgoing::ReadLog).is_err() {
            self.give_recovery_up(phy, StatusCode::Aborted, now_ms, dma);
        }
    }

    /// Ends the queue of a device by its log: one command has failed, the host has to send the others again.
    fn end_recovery(&mut self, phy: PhyId, tag: IostTag, detail: u32, now_ms: u64, dma: &mut impl DmaEngine) {
        let mut log = [0; NCQ_LOG_SIZE];
        self.hw.read_log(phy, &mut log);
        let blamed = blamed_command(&log).and_then(|(ncq_tag, fis)| {
            let (tag, command) = self.queued(phy).find(|(_, command)| command.ncq_tag() == Some(ncq_tag))?;
            Some((tag, *command, fis))
        });
        let Some((blamed, command, fis)) = blamed else {
            return self.give_recovery_up(phy, StatusCode::Aborted, now_ms, dma);
        };
        // The entry of the command that the event has named came back with the event.
        let named = self.phys[index(phy)].device().and_then(|device| device.recovery?.named);
        let residual = match named {
            Some((tag, outcome)) if tag == blamed => Ok(outcome.residual),
            _ => self.take_residual(blamed, &command, detail),
        };
        let outcome = match residual {
            Ok(residual) => pass_fis(&command, StatusCode::DeviceError, residual, &fis, dma),
            Err(outcome) => return self.restart(phy, StatusCode::Aborted, Some((blamed, outcome)), now_ms),
        };
        self.finish(tag, OK);
        let taken = [blamed, named.map_or(blamed, |(tag, _)| tag)];
        // A restart of the PHY ends the recovery as failed.
        if self.abort(phy, &Dropped::Queue, (blamed, outcome), &taken, now_ms) {
            if let Some(device) = self.phys[index(phy)].device_mut() {
                let itct_tag = device.tag;
                device.recovery = None;
                self.hw.set_recovery(itct_tag, false);
            }
            self.log_recovery(phy, "ok");
        }
    }

    /// Restarts a PHY whose device has not told which command has failed. The command that the event has named, if
    /// there is one, gets the FIS of the event.
    fn give_recovery_up(&mut self, phy: PhyId, status: StatusCode, now_ms: u64, dma: &mut impl DmaEngine) {
        let recovery = self.phys[index(phy)].device().and_then(|device| device.recovery);
        let failed = recovery.and_then(|Recovery { fis, named }| {
            let (tag, outcome) = named?;
            let command = self.memory.iost.get(tag)?;
            Some((tag, pass_fis(command, outcome.status, outcome.residual, &fis, dma)))
        });
        self.restart(phy, status, failed, now_ms);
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
            let has_frame = event.header.is_some_and(|header| self.hw.take_frame(header, &mut self.frame));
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

impl<H: SasHw> Transport for SasTransport<'_, H> {
    fn capabilities(&self) -> Capabilities {
        Capabilities::SAS_STP.union(Capabilities::SAS_SSP).union(Capabilities::NCQ).union(Capabilities::SMP)
    }

    fn enabled_phys(&self) -> u32 {
        let enabled = PhyId::ALL.into_iter().filter(|phy| self.phys[index(*phy)].state != PhyState::Disabled);
        enabled.fold(0, |mask, phy| mask | (1 << phy.number()))
    }

    fn submit(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Option<TransportOutcome> {
        let result = match Opcode::from_raw(request.sqe.opcode) {
            Some(Opcode::PhyInfo) => self.phy_info(request, dma),
            Some(Opcode::PhyControl) => self.phy_control(request),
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
        let mut result = Ok(());
        let mut to_restart = 0_u8;
        // Phase 1: preserve clean idle Attached PHYs (fast Option ROM -> OS handoff); stop all other active PHYs
        // leaving them held in PHY_HOLD (restarts: false) until stale IMQ frames are drained.
        for phy in PhyId::ALL {
            let bit = 1_u8 << phy.number();
            let runtime = &self.phys[index(phy)];
            let needs_stop = if runtime.stopping.is_some() {
                true
            } else {
                match runtime.state {
                    PhyState::Disabled | PhyState::Down => false,
                    PhyState::Up(_) => true,
                    PhyState::Attached(_, device) => {
                        device.recovery.is_some()
                            || device.ncq_error_pending
                            || self.has_commands(phy)
                            || !self.hw.is_bdma_idle(phy)
                    }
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
    /// A request to an expander.
    Smp(&'a [u8]),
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
            Self::Smp(request) => Slot::smp_request(tags, request),
            Self::ReadLog => Some(Slot::stp_read_log(tags)),
        }
    }
}

/// The commands that a device has dropped.
enum Dropped {
    /// All commands on the PHY, after `DEVICE RESET` or `SRST` deassert.
    All,
    /// All that are queued, after an error of NCQ.
    Queue,
    /// Those that a task management function is about.
    Tasks { function: TmfFunction, lun: [u8; 8], managed: Option<IostTag> },
}

impl Dropped {
    /// Returns whether a command of the device is one of them.
    fn contains(&self, tag: IostTag, command: &ActiveCommand) -> bool {
        match (self, command.kind) {
            (Self::All, _) => true,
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

/// Returns whether a protocol resets the device: such a frame goes out whatever the device works on.
const fn is_ata_reset(protocol: StpProtocol) -> bool {
    match protocol {
        StpProtocol::SrstAssert | StpProtocol::SrstDeassert | StpProtocol::DeviceReset => true,
        StpProtocol::NonData | StpProtocol::Pio | StpProtocol::Dma | StpProtocol::Ncq => false,
    }
}

/// Returns the start of a line of the log about a PHY.
fn phy_line(phy: PhyId) -> LineBuf {
    let mut line = LineBuf::new();
    line.put_str("PHY ").put_u32_dec(u32::from(phy.number())).put_str(": ");
    line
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
fn new_command(request: &Request<'_>, phy: PhyId, kind: CommandKind) -> ActiveCommand {
    let has_limit = request.timeout_ms != 0;
    ActiveCommand {
        id: Some(request.id),
        phy,
        kind,
        data_len: 0,
        answer: AnswerBuffer { address: 0, length: 0 },
        list: None,
        deadline_ms: has_limit.then(|| request.now_ms + u64::from(request.timeout_ms)),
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
