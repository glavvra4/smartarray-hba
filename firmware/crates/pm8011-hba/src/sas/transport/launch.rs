//! The way of a command to the hardware: its data, its entry and its frame.

use pm8011_proto::queue::{Direction, SqeFlags};
use pm8011_proto::sas::{SspExecCmd, StpExecCmd, StpProtocol, TmfFunction};

use super::{BUSY, INVALID, SasTransport, Started, require};
use crate::bus::{AlignedBuf, DmaEngine};
use crate::identity::MAX_TRANSFER_BYTES;
use crate::sas::frame::{Slot, Tags};
use crate::sas::iost::{Access, ActiveCommand, Data, IostEntry, IostKind, IostTag, Place};
use crate::sas::itct::ItctTag;
use crate::sas::phy::SasHw;
use crate::sas::sgl::{LIST_SIZE, SglList};
use crate::transport::{Request, TransportOutcome};

impl<H: SasHw> SasTransport<'_, H> {
    /// Checks the data of a command and copies its list; the second value is the place of the copy.
    pub(super) fn place_data(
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
    pub(super) fn launch_tag(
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

    pub(super) fn launch(
        &mut self,
        itct: ItctTag,
        command: ActiveCommand,
        kind: IostKind,
        data: Data,
        frame: &Outgoing<'_>,
    ) -> Result<Started, TransportOutcome> {
        self.launch_tag(itct, command, kind, data, frame).map(|_| Started::Runs)
    }
}

/// A frame that starts a command.
pub(super) enum Outgoing<'a> {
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
