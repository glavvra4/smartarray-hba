//! The end of a command: what the answer of its device means, and which other commands end with it.

use pm8011_pac::sas::PortId;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{DataPresent, FIS_REG_D2H, FIS_SIZE, SspDetail, StpDetail, TmfFunction, TmfResponse};

use super::log::exp_line;
use super::{ATA_FAILED, OK, SasTransport};
use crate::bus::DmaEngine;
use crate::sas::frame::{Event, EventKind, SspResponse, device_fis};
use crate::sas::iost::{ActiveCommand, CommandKind, FisReturn, IOST_COUNT, IostTag};
use crate::sas::itct::ItctTag;
use crate::sas::phy::SasHw;
use crate::transport::{Finished, TransportOutcome};

impl<H: SasHw> SasTransport<'_, H> {
    /// Ends the command of an event. An event of a command that has ended already is dropped, unless it is an error of
    /// a SATA device.
    #[inline(never)]
    pub(super) fn complete(&mut self, event: &Event, has_frame: bool, now_ms: u64, dma: &mut impl DmaEngine) {
        let phy = event.phy;
        let is_smp_response = event.kind == EventKind::SmpResponse;
        let named = event.iost.and_then(|tag| Some((tag, *self.memory.iost.get(tag)?)));
        // Stock `aap2.mem` (`0x80348334`) dispatches SMP responses purely by IOST tag+generation without filtering on
        // the PHY field of the IMQ header, so allow SMP commands to complete regardless of `event.phy`.
        let Some((tag, command)) = named
            .filter(|(_, command)| is_smp_response || command.is_smp() || self.port_contains_phy(command.port_id, phy))
        else {
            if is_smp_response {
                self.log_stray("IMQ: SMP orphan phy=", event, has_frame);
            } else if event.kind == EventKind::AtaError {
                self.fail_unnamed(event, has_frame, now_ms, dma);
            }
            return;
        };

        let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
        let is_failed = matches!(event.kind, EventKind::TransferError | EventKind::Unknown);
        if event.has_status_bit6() && self.port_is_expander(command.port_id) {
            self.drain_expander_port(command.port_id);
        }

        if matches!(command.kind, CommandKind::DiscoverySmp) {
            let _ = self.hw.take_iost(tag.index());
            self.release(tag);
            if is_failed || !has_frame || command.deferred_error.is_some() {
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
        match result.and_then(|answer| answer.after(command.deferred_error)) {
            Ok(Answer::Done { outcome, sense }) => {
                if matches!(command.kind, CommandKind::Ssp { .. } | CommandKind::Stp { .. }) {
                    if outcome.status == StatusCode::Ok {
                        self.clear_io_err(command.itct);
                    } else {
                        self.log_io_err(command.itct, outcome, sense);
                    }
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
                    self.log_io_err(command.itct, outcome, None);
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
            CommandKind::Stp { ncq_tag, fis_return, .. } => {
                let fis = device_fis(bytes);
                if event.kind == EventKind::AtaError || fis.is_some_and(|fis| fis[2] & ATA_FAILED != 0) {
                    let fis = fis.ok_or(failure)?;
                    if ncq_tag.is_some() {
                        // The event may name another command than the log of the device, so nothing is written yet.
                        return Ok(Answer::QueueFailed { fis, residual });
                    }
                    return Ok(Answer::done(pass_fis(command, StatusCode::DeviceError, residual, &fis, dma)));
                }
                require_event(event, EventKind::Good)?;
                if event.has_status_bit6() {
                    return Err(failure);
                }
                Ok(Answer::done(match (fis, fis_return) {
                    (Some(fis), FisReturn::Required | FisReturn::BestEffort) => {
                        pass_fis(command, StatusCode::Ok, residual, &fis, dma)
                    }
                    // The command has ended, so the link stays; for Non-Data/DMA/PIO-Out the host must not take a
                    // success without the registers it has asked for.
                    (None, FisReturn::Required) => TransportOutcome { residual, ..failure },
                    // PIO Data-In has no trailing Register D2H FIS on success (SATA 3.x §11.7; aap2.mem 0x9c85c39c),
                    // so `Ok` with `fis_len = 0` is expected when hardware sends IMQ 0x200 without a frame.
                    (_, FisReturn::OnError) | (None, FisReturn::BestEffort) => TransportOutcome { residual, ..OK },
                }))
            }
            CommandKind::Ssp { .. } if event.kind == EventKind::Good => {
                Ok(Answer::done(TransportOutcome { residual, ..OK }))
            }
            CommandKind::Ssp { .. } => {
                require_event(event, EventKind::Response)?;
                let response = SspResponse::parse(bytes).ok_or(failure)?;
                let sense = response.sense_code();
                Ok(Answer::Done { outcome: pass_response(command, residual, &response, dma), sense })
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
                Ok(if aborts { Answer::TasksAborted(outcome) } else { Answer::done(outcome) })
            }
            CommandKind::Smp { .. } if has_frame => {
                let length = bytes.len().min(command.answer.length as usize);
                let outcome = match dma.dma_write_host(command.answer.address, &bytes[..length]) {
                    Ok(()) => TransportOutcome { residual: command.answer.length - length as u32, ..OK },
                    Err(error) => error.into(),
                };
                Ok(Answer::done(outcome))
            }
            CommandKind::ResetSmp { .. } if has_frame && bytes.len() >= 4 && bytes[0] == 0x41 && bytes[1] == 0x91 => {
                let outcome = if bytes[2] == 0x00 {
                    OK
                } else {
                    TransportOutcome { status: StatusCode::DeviceError, residual: 0, detail: u32::from(bytes[2]) }
                };
                Ok(Answer::done(outcome))
            }
            CommandKind::Smp { .. } | CommandKind::ResetSmp { .. } | CommandKind::DiscoverySmp => Err(failure),
            CommandKind::ReadLog => {
                require_event(event, EventKind::Good)?;
                if event.has_status_bit6() {
                    return Err(failure);
                }
                if residual == 0 { Ok(Answer::LogRead) } else { Err(failure) }
            }
        }
    }

    /// Takes the entry of a command back from the hardware and returns how many bytes of its data were not transferred.
    pub(super) fn take_residual(
        &mut self,
        tag: IostTag,
        command: &ActiveCommand,
        detail: u32,
    ) -> Result<u32, TransportOutcome> {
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

    /// Frees everything that a command has.
    pub(super) fn release(&mut self, tag: IostTag) -> Option<ActiveCommand> {
        let command = self.memory.iost.free(tag)?;
        if let Some(slot) = command.list {
            self.lists.free(slot);
        }
        Some(command)
    }

    /// Ends a command; one of the firmware itself has nobody to tell.
    pub(super) fn finish(&mut self, tag: IostTag, outcome: TransportOutcome) {
        if let Some(id) = self.release(tag).and_then(|command| command.id) {
            self.memory.finished.push(Finished { id, outcome });
        }
    }

    /// Pauses BDMA across the port's active PHYs, aborts matching commands for `target_itct`, finishes `failed` (if
    /// any), and resumes BDMA. If BDMA fails to pause, tears down the port and returns `false`.
    pub(super) fn abort_target(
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
        self.end_dropped(target_itct, dropped, failed, taken);
        self.resume_port_bdma(paused);
        true
    }

    /// Ends the commands that a device has dropped, and `failed` after them. The caller has paused BDMA.
    pub(super) fn end_dropped(
        &mut self,
        target_itct: ItctTag,
        dropped: &Dropped,
        failed: Option<(IostTag, TransportOutcome)>,
        taken: &[IostTag],
    ) {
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
        if let Some((tag, outcome)) = failed {
            self.take_back(tag, taken);
            self.finish(tag, outcome);
        }
    }

    /// Ends one command on the port of an expander without disturbing its other devices. `None` drops a command that
    /// has no result. If BDMA fails to pause, tears down the port and returns `false`.
    pub(super) fn end_behind_expander(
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
    pub(super) fn take_back(&mut self, tag: IostTag, taken: &[IostTag]) {
        if !taken.contains(&tag) {
            // An entry that the hardware does not give back is refused at its next use.
            let _ = self.hw.take_iost(tag.index());
        }
    }
}

/// The commands that a device has dropped.
pub(super) enum Dropped {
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

/// What an answer of a device means.
enum Answer {
    /// The command has ended.
    Done {
        /// Its result.
        outcome: TransportOutcome,
        /// `SK/ASC/ASCQ` of the sense data that came with it.
        sense: Option<[u8; 3]>,
    },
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

impl Answer {
    /// Returns the end of a command without sense data.
    const fn done(outcome: TransportOutcome) -> Self {
        Self::Done { outcome, sense: None }
    }

    /// Puts an error that came before the answer, if there was one, in the place of a success. The last event of the
    /// command says nothing about it. An error of the device itself stays: it tells the host more.
    fn after(self, deferred_error: Option<u32>) -> Result<Self, TransportOutcome> {
        let Some(detail) = deferred_error else { return Ok(self) };
        let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail };
        match self {
            Self::Done { outcome, .. } | Self::TasksAborted(outcome) if outcome.status == StatusCode::Ok => {
                Ok(Self::done(failure))
            }
            Self::LogRead => Err(failure),
            Self::Done { .. } | Self::TasksAborted(_) | Self::QueueFailed { .. } => Ok(self),
        }
    }
}

/// Refuses an event of another kind: the state of its command is not known.
fn require_event(event: &Event, kind: EventKind) -> Result<(), TransportOutcome> {
    let failure = TransportOutcome { status: StatusCode::DmaError, residual: 0, detail: event.detail };
    if event.kind == kind { Ok(()) } else { Err(failure) }
}

/// Writes the registers of a SATA device to the host and returns the result with them.
pub(super) fn pass_fis(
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
pub(super) fn fis_outcome(fis: &[u8; FIS_SIZE], status: StatusCode, residual: u32, fis_len: u8) -> TransportOutcome {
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
