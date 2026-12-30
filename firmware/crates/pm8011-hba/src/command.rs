//! The commands: the check of a submission entry and what the controller does for it.

use core::mem;

use pm8011_pac::spc::AsicRevision;
use pm8011_proto::cfg::IdentifyData;
use pm8011_proto::crc32::crc32_update;
use pm8011_proto::flash::{FLASH_SIZE, FlashBank, FlashInfoData, FlashRwParams, FlashSwitchParams, SWITCH_MAGIC};
use pm8011_proto::queue::{AsyncEventDetail, Direction, EchoParams, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::sas::WCS_SIZE;

use crate::bus::{HostBus, TableWord};
use crate::flash_bank::{BankedFlash, FlashError};
use crate::flash_cfi::{NorBus, Sector};
use crate::identity::{Identity, MAX_TRANSFER_BYTES};
use crate::sas::wcs::{WcsError, WcsImage};
use crate::transport::{CommandId, PhyEvents, Request, Transport, TransportOutcome};

/// The size of [`Staging`]: `ECHO_DMA` moves its data in pieces of this length.
pub const STAGING_SIZE: usize = 0x1_0000;
/// The memory of the controller that the data of its own commands goes through: a sector of the flash fits.
pub type Staging = Sector;

const _: () = assert!(size_of::<Staging>() == STAGING_SIZE);

/// The time between two steps of the heartbeat; the host expects at least one in a second.
const HEARTBEAT_MS: u64 = 500;
/// The queue pair that takes `ASYNC_EVENT`.
pub(crate) const EVENT_QUEUE: u8 = 0;

/// The heartbeat of the table.
#[derive(Debug, Default)]
pub(crate) struct Pulse {
    count: u32,
    last_ms: u64,
}

impl Pulse {
    /// Shows the host that the firmware runs, and returns the time.
    pub(crate) fn beat(&mut self, bus: &mut impl HostBus) -> u64 {
        let now = bus.now_ms();
        if now.saturating_sub(self.last_ms) >= HEARTBEAT_MS {
            self.last_ms = now;
            self.count = self.count.wrapping_add(1);
            bus.write_table_word(TableWord::Heartbeat, self.count);
        }
        now
    }
}

/// What has happened at the PHYs and the command `ASYNC_EVENT` that waits for it.
#[derive(Debug, Default)]
pub(crate) struct AsyncEvents {
    /// The tag of the command; its queue is [`EVENT_QUEUE`].
    waiting: Option<u32>,
    /// The PHYs that have changed since the last completion, one bit for each.
    phy_change_mask: u16,
    /// The PHYs that have received a SAS BROADCAST primitive since the last completion, one bit for each.
    broadcast_mask: u16,
}

impl AsyncEvents {
    /// Adds the pending PHY change and broadcast masks.
    pub(crate) const fn add(&mut self, events: PhyEvents) {
        self.phy_change_mask |= events.phy_change_mask;
        self.broadcast_mask |= events.broadcast_mask;
    }

    /// Forgets the command that waits, and keeps the changes for the next one.
    pub(crate) const fn cancel(&mut self) {
        self.waiting = None;
    }

    /// Returns the tag of the command that waits and its result once something has happened.
    pub(crate) fn finish(&mut self) -> Option<(u32, TransportOutcome)> {
        let tag = self.waiting?;
        let outcome = self.take()?;
        self.waiting = None;
        Some((tag, outcome))
    }

    /// Returns the result with everything that has happened and forgets it, `None` when there is nothing.
    fn take(&mut self) -> Option<TransportOutcome> {
        let phy_change = mem::take(&mut self.phy_change_mask);
        let broadcast = mem::take(&mut self.broadcast_mask);
        let phy_mask = phy_change | broadcast;
        if phy_mask == 0 {
            return None;
        }
        let mut event_flags = 0;
        if phy_change != 0 {
            event_flags |= AsyncEventDetail::EVENT_PHY_CHANGE;
        }
        if broadcast != 0 {
            event_flags |= AsyncEventDetail::EVENT_BROADCAST;
        }
        let detail = AsyncEventDetail { phy_mask, event_flags };
        Some(TransportOutcome { status: StatusCode::Ok, residual: 0, detail: detail.to_raw() })
    }
}

/// What executes the commands: the hardware, the transport, the flash and the memory for the data.
pub(crate) struct Controller<'a, H, T, F> {
    pub(crate) bus: H,
    pub(crate) identity: Identity,
    pub(crate) transport: T,
    pub(crate) flash: BankedFlash<F>,
    pub(crate) pulse: Pulse,
    pub(crate) events: AsyncEvents,
    staging: &'a mut Staging,
}

impl<'a, H: HostBus, T: Transport, F: NorBus> Controller<'a, H, T, F> {
    pub(crate) fn new(
        bus: H,
        transport: T,
        flash: BankedFlash<F>,
        identity: Identity,
        staging: &'a mut Staging,
    ) -> Self {
        let (pulse, events) = (Pulse::default(), AsyncEvents::default());
        Self { bus, identity, transport, flash, pulse, events, staging }
    }

    /// Executes a command of the controller to its end or starts one of the transport; `timeout_ms` is its limit of
    /// time, 0 for none. Returns `None` for a command that the transport will report and for an `ASYNC_EVENT` that
    /// waits, which has no limit of time.
    #[inline(never)]
    pub(crate) fn execute(&mut self, queue: u8, sqe: &Sqe, timeout_ms: u32) -> Option<TransportOutcome> {
        let Some(opcode) = Opcode::from_raw(sqe.opcode) else {
            return Some(TransportOutcome::from_status(StatusCode::InvalidOpcode));
        };
        if SqeFlags::from_raw(sqe.flags).is_none() {
            return Some(TransportOutcome::from_status(StatusCode::InvalidParam));
        }
        let result = match opcode {
            Opcode::Nop => check(*sqe == bare(sqe, Direction::None)).map(|()| 0),
            Opcode::IdentifyController => self.identify(sqe),
            Opcode::EchoDma => self.echo(sqe, timeout_ms),
            Opcode::LoadWcs => self.load_wcs(sqe),
            Opcode::AsyncEvent => return self.await_event(queue, sqe),
            Opcode::FlashInfo => self.flash_info(sqe),
            Opcode::FlashRead => self.flash_read(sqe),
            Opcode::FlashWriteSector => self.flash_write_sector(sqe),
            Opcode::FlashSwitchBank => self.flash_switch_bank(sqe),
            Opcode::PhyInfo
            | Opcode::PhyControl
            | Opcode::TargetList
            | Opcode::TargetReset
            | Opcode::StpExec
            | Opcode::SspExec
            | Opcode::SspTmf
            | Opcode::SmpExec => {
                let (id, limit) = (CommandId { queue, tag: sqe.tag }, self.identity.address_limit());
                let request = Request { id, sqe, limit, now_ms: self.bus.now_ms(), timeout_ms };
                return self.transport.submit(&request, &mut self.bus);
            }
        };
        Some(match result {
            Ok(residual) => TransportOutcome { status: StatusCode::Ok, residual, detail: 0 },
            Err(outcome) => outcome,
        })
    }

    /// Writes the [`IdentifyData`] to the host.
    fn identify(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        self.check_direct(sqe, Direction::FromDevice, IdentifyData::SIZE as u32, [0; 32])?;
        let data = self.identity.identify_data(self.transport.enabled_phys());
        self.bus.dma_write_host(sqe.sgl_addr, &data.to_bytes())?;
        Ok(0)
    }

    /// Copies a buffer of the host through the staging memory to another one and returns its CRC-32.
    fn echo(&mut self, sqe: &Sqe, timeout_ms: u32) -> Result<u32, TransportOutcome> {
        let seed = EchoParams::from_bytes(&sqe.cmd).seed;
        let allowed = Sqe {
            data_len: sqe.data_len,
            sgl_addr: sqe.sgl_addr,
            aux_addr: sqe.aux_addr,
            cmd: EchoParams { seed, ..EchoParams::zeroed() }.to_bytes(),
            ..bare(sqe, Direction::Bidirectional)
        };
        let length = u64::from(sqe.data_len);
        check(*sqe == allowed && (1..=MAX_TRANSFER_BYTES).contains(&sqe.data_len))?;
        check(self.identity.reaches(sqe.sgl_addr, length) && self.identity.reaches(sqe.aux_addr, length))?;
        check(sqe.sgl_addr.abs_diff(sqe.aux_addr) >= length)?;

        let start = self.bus.now_ms();
        let mut crc = seed;
        for offset in (0..sqe.data_len).step_by(STAGING_SIZE) {
            if timeout_ms != 0 && self.bus.now_ms().saturating_sub(start) >= u64::from(timeout_ms) {
                return Err(TransportOutcome::from_status(StatusCode::Timeout));
            }
            let size = STAGING_SIZE.min((sqe.data_len - offset) as usize);
            let piece = &mut self.staging[..size];
            self.bus.dma_read_host(sqe.sgl_addr + u64::from(offset), piece)?;
            crc = crc32_update(crc, piece);
            self.bus.dma_write_host(sqe.aux_addr + u64::from(offset), piece)?;
        }
        Ok(crc)
    }

    /// Starts the transport with the microcode of the host and returns its CRC-32.
    ///
    /// The host sees the new capabilities before the completion of the command.
    #[inline(never)]
    fn load_wcs(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        self.check_direct(sqe, Direction::ToDevice, sqe.data_len, [0; 32])?;
        if sqe.data_len != WCS_SIZE as u32 {
            return Err(WcsError::Length(sqe.data_len as usize).into());
        }
        self.transport.check_load()?;
        let table = &mut self.staging[..WCS_SIZE];
        self.bus.dma_read_host(sqe.sgl_addr, table)?;
        let wcs = WcsImage::parse(table, AsicRevision::from_register(self.identity.asic_rev))?;
        self.transport.load_wcs(&wcs)?;

        self.identity.capabilities = self.identity.capabilities.union(self.transport.capabilities());
        let raw = self.identity.capabilities.raw();
        self.bus.write_table_word(TableWord::CapabilitiesLo, raw as u32);
        self.bus.write_table_word(TableWord::CapabilitiesHi, (raw >> 32) as u32);
        Ok(wcs.crc32())
    }

    /// Reports what has happened at the PHYs, or keeps the command until something happens. Only one can wait.
    fn await_event(&mut self, queue: u8, sqe: &Sqe) -> Option<TransportOutcome> {
        if queue != EVENT_QUEUE || *sqe != bare(sqe, Direction::None) {
            return Some(INVALID_PARAM);
        }
        if self.events.waiting.is_some() {
            return Some(TransportOutcome::from_status(StatusCode::Busy));
        }
        let outcome = self.events.take();
        if outcome.is_none() {
            self.events.waiting = Some(sqe.tag);
        }
        outcome
    }

    /// Writes the [`FlashInfoData`] to the host.
    fn flash_info(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        self.check_direct(sqe, Direction::FromDevice, FlashInfoData::SIZE as u32, [0; 32])?;
        let info = self.flash.info();
        self.bus.dma_write_host(sqe.sgl_addr, &info.to_bytes())?;
        Ok(0)
    }

    /// Writes a part of the flash to the host.
    fn flash_read(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        let offset = FlashRwParams::from_bytes(&sqe.cmd).offset;
        self.check_direct(sqe, Direction::FromDevice, sqe.data_len, rw_params(offset))?;
        let length = sqe.data_len as usize;
        let is_inside = offset.checked_add(sqe.data_len).is_some_and(|end| end <= FLASH_SIZE);
        check((1..=STAGING_SIZE).contains(&length) && is_inside)?;
        let piece = &mut self.staging[..length];
        self.flash.read(offset, piece);
        self.bus.dma_write_host(sqe.sgl_addr, piece)?;
        Ok(0)
    }

    /// Writes a sector of the flash; [`BankedFlash`] refuses the ones that must stay.
    #[inline(never)]
    fn flash_write_sector(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        let offset = FlashRwParams::from_bytes(&sqe.cmd).offset;
        self.check_direct(sqe, Direction::ToDevice, STAGING_SIZE as u32, rw_params(offset))?;
        self.bus.dma_read_host(sqe.sgl_addr, self.staging)?;
        let Self { bus, flash, pulse, staging, .. } = self;
        flash.write_sector(offset, staging, &mut || {
            pulse.beat(bus);
        })?;
        Ok(0)
    }

    /// Selects the bank of the next start.
    fn flash_switch_bank(&mut self, sqe: &Sqe) -> Result<u32, TransportOutcome> {
        let target_bank = FlashSwitchParams::from_bytes(&sqe.cmd).target_bank;
        let params = FlashSwitchParams { target_bank, magic: SWITCH_MAGIC, ..FlashSwitchParams::zeroed() };
        check(*sqe == Sqe { cmd: params.to_bytes(), ..bare(sqe, Direction::None) })?;
        let target = FlashBank::from_raw(target_bank).ok_or(INVALID_PARAM)?;
        self.select_bank(target)?;
        Ok(0)
    }

    /// Writes the selector when the bank has a valid image. It moves no data to or from the host.
    pub(crate) fn select_bank(&mut self, target: FlashBank) -> Result<(), FlashError> {
        let Self { bus, flash, pulse, staging, .. } = self;
        flash.switch_bank(target, staging, &mut || {
            pulse.beat(bus);
        })
    }

    /// Checks a command with one direct buffer of `length` bytes and the parameters `cmd`: every other field is 0.
    fn check_direct(
        &self,
        sqe: &Sqe,
        direction: Direction,
        length: u32,
        cmd: [u8; 32],
    ) -> Result<(), TransportOutcome> {
        let allowed = Sqe { data_len: length, sgl_addr: sqe.sgl_addr, cmd, ..bare(sqe, direction) };
        check(*sqe == allowed && self.identity.reaches(sqe.sgl_addr, u64::from(length)))
    }
}

/// The result of a command with a field that is out of range, or with one that has to be 0 and is not.
const INVALID_PARAM: TransportOutcome = TransportOutcome::from_status(StatusCode::InvalidParam);

/// Returns the entry with the opcode and the tag of `sqe`, a direction and 0 in every other field.
///
/// A command compares its entry with this one plus the fields it uses, so a value where the protocol wants 0 is an
/// error, whatever the field.
pub(crate) fn bare(sqe: &Sqe, direction: Direction) -> Sqe {
    Sqe { opcode: sqe.opcode, flags: SqeFlags::new(direction).raw(), tag: sqe.tag, ..Sqe::zeroed() }
}

/// Returns the parameters of a read or a write of the flash.
fn rw_params(offset: u32) -> [u8; 32] {
    FlashRwParams { offset, ..FlashRwParams::zeroed() }.to_bytes()
}

fn check(valid: bool) -> Result<(), TransportOutcome> {
    if valid { Ok(()) } else { Err(INVALID_PARAM) }
}
