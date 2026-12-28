//! The state machine of the controller side of the protocol (`docs/protocol.md`).
//!
//! The engine is polled. It executes a command of the controller itself to its end, even one to the flash that takes
//! seconds; a command to a disk is started, and the transport reports it later, so commands of a queue may end in any
//! order. A completion always follows all transfers of its command. The engine holds the promise of `DB_SOFT_RESET`: the
//! bit is cleared only after the transport and the DMA engine are known to be quiet.

use pm8011_boot::line::LineBuf;
use pm8011_proto::MAX_QUEUES;
use pm8011_proto::cfg::{CfgTable, ConfigError, HostConfig, QueueDesc};
use pm8011_proto::flash::EmergencySwitchError;
use pm8011_proto::queue::{CqCursor, Cqe, RingState, Sqe};
use pm8011_proto::regs::{DB_CFG_COMMIT, DB_EMERGENCY_SWITCH_BANK, DB_SOFT_RESET, DoorbellWord, FwState};

use crate::bus::{AlignedBuf, HOST_HALF_OFFSET, HostBus, TableWord};
use crate::command::{AsyncEvents, Controller, EVENT_QUEUE, Staging};
use crate::flash_bank::BankedFlash;
use crate::flash_cfi::NorBus;
use crate::identity::{Identity, MAX_DEPTH, MAX_QUEUE_PAIRS};
use crate::transport::{Transport, TransportOutcome};

/// The most words the queue of the host holds: one for each command it may have unfinished.
const MAX_WORDS: u32 = MAX_QUEUE_PAIRS as u32 * MAX_DEPTH as u32;
/// The most commands of the transport that are completed before the queues get their turn.
const MAX_FINISHED: u32 = 64;

/// Why the engine stopped: the code of [`FwState::Fault`] and of `last_error`. The codes differ from those of
/// [`ConfigError`] and of [`EmergencySwitchError`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum FaultCode {
    /// A submission entry was not read: there is no tag to complete the command with.
    SqeDma = 0x10,
    /// A completion was not written.
    CqeDma = 0x11,
    /// An interrupt was not sent.
    Irq = 0x12,
    /// The transport or the DMA engine did not stop for a reset. The doorbell bit stays set, and the reset is tried
    /// again.
    Quiesce = 0x13,
}

/// A queue pair in use.
struct Queue {
    sq_addr: u64,
    cq_addr: u64,
    ring: RingState,
    cursor: CqCursor,
    /// The interrupt vector, `None` when the host polls the queue.
    vector: Option<u16>,
}

impl Queue {
    fn new(config: &HostConfig, desc: &QueueDesc) -> Self {
        let has_irq = desc.flags & QueueDesc::IRQ_ENABLE != 0;
        Self {
            sq_addr: desc.sq_dma_addr,
            cq_addr: desc.cq_dma_addr,
            ring: RingState::new(config.depth()),
            cursor: CqCursor::new(config.depth()),
            vector: has_irq.then_some(desc.msix_vector),
        }
    }
}

/// What an accepted configuration sets up; a reset or a fault drops it.
struct Session {
    queues: [Option<Queue>; MAX_QUEUES as usize],
    cmd_timeout_ms: u32,
}

impl Session {
    /// Moves the tails of the rings to where the words of the host say.
    fn take_doorbells(&mut self, bus: &mut impl HostBus) {
        for _ in 0..MAX_WORDS {
            let Some(raw) = bus.pop_doorbell() else { return };
            let Some(word) = DoorbellWord::decode(raw) else { continue };
            if let Some(Some(queue)) = self.queues.get_mut(usize::from(word.queue_id())) {
                // The protocol drops a word with a tail out of range; the ring does not change.
                let _ = queue.ring.set_tail(word.sq_tail());
            }
        }
    }
}

/// The most ranges of a configuration: the array of the descriptors and two rings of each queue pair.
const MAX_RANGES: usize = 1 + 2 * MAX_QUEUES as usize;

/// The memory of the host that a configuration uses. No two parts of it may overlap: the completions of one queue would
/// become the commands of another.
struct HostRanges {
    ranges: [(u64, u64); MAX_RANGES],
    count: usize,
}

impl HostRanges {
    const fn new() -> Self {
        Self { ranges: [(0, 0); MAX_RANGES], count: 0 }
    }

    /// Adds a range whose end fits into 64 bits; `false` when it overlaps an earlier one.
    fn add(&mut self, start: u64, length: u64) -> bool {
        let end = start + length;
        for (other_start, other_end) in &self.ranges[..self.count] {
            if start < *other_end && *other_start < end {
                return false;
            }
        }
        self.ranges[self.count] = (start, end);
        self.count += 1;
        true
    }
}

/// The controller side of the protocol over the hardware `H`, the disks behind `T` and the flash behind `F`.
pub struct HbaEngine<'a, H, T, F> {
    controller: Controller<'a, H, T, F>,
    state: FwState,
    session: Option<Session>,
}

impl<'a, H: HostBus, T: Transport, F: NorBus> HbaEngine<'a, H, T, F> {
    /// Returns an engine that has not touched the hardware; [`HbaEngine::start`] comes next.
    ///
    /// The host sees the capabilities of the identity and those of the transport.
    pub fn new(bus: H, transport: T, flash: BankedFlash<F>, mut identity: Identity, staging: &'a mut Staging) -> Self {
        identity.capabilities = identity.capabilities.union(transport.capabilities());
        Self {
            controller: Controller::new(bus, transport, flash, identity, staging),
            state: FwState::Booting,
            session: None,
        }
    }

    /// Returns the state the host sees.
    pub const fn state(&self) -> FwState {
        self.state
    }

    /// Publishes the table and goes from [`FwState::Booting`] to [`FwState::Ready`].
    pub fn start(&mut self) {
        let Controller { bus, identity, .. } = &mut self.controller;
        bus.write_scratchpad(FwState::Booting.to_raw());
        bus.publish_table(&identity.table());
        // Bits from before the start are not for this firmware.
        bus.clear_doorbell(u32::MAX);
        let now_ms = bus.now_ms();
        self.reset(now_ms);
    }

    /// Serves the doorbell of the host, the commands that have ended and at most one new command of each queue.
    pub fn poll(&mut self) {
        let Controller { bus, pulse, .. } = &mut self.controller;
        let now_ms = pulse.beat(bus);
        let doorbell = bus.read_doorbell();
        // Before the reset: one that the DMA engine does not let finish stays pending for ever.
        if doorbell & DB_EMERGENCY_SWITCH_BANK != 0 {
            let code = self.emergency_switch_bank(now_ms);
            self.controller.bus.write_table_word(TableWord::LastError, code);
            self.controller.bus.clear_doorbell(DB_EMERGENCY_SWITCH_BANK);
            return;
        }
        if doorbell & DB_SOFT_RESET != 0 {
            self.reset(now_ms);
            if self.state == FwState::Ready {
                // A commit from before the reset is forgotten with the queues.
                self.controller.bus.clear_doorbell(DB_SOFT_RESET | DB_CFG_COMMIT);
            }
            return;
        }
        if doorbell & DB_CFG_COMMIT != 0 {
            if self.state == FwState::Ready {
                self.commit();
            } else {
                // The host has missed a state: its new half of the table is not used.
                let mut line = LineBuf::new();
                line.put_str("CFG ignored, state 0x").put_hex_u32(self.state.to_raw());
                self.controller.bus.log_event(&mut line);
            }
            self.controller.bus.clear_doorbell(DB_CFG_COMMIT);
        }
        self.finish_commands(now_ms);
        self.report_events();
        self.serve();
    }

    /// Selects the bank that the host names in its half of the table and returns the value for `last_error`. Nothing here
    /// needs the DMA engine, so it works after any fault.
    ///
    /// A valid request stops working queues first. When their transfers do not stop, that is a fault, and the bank is
    /// selected all the same. The host then finds the code of the fault: its memory is still in danger.
    fn emergency_switch_bank(&mut self, now_ms: u64) -> u32 {
        let target = match self.host_table().emergency_target() {
            Ok(target) => target,
            Err(error) => return error as u32,
        };
        let had_queues = self.session.is_some();
        if had_queues {
            self.reset(now_ms);
        }
        match self.controller.select_bank(target) {
            Err(error) => EmergencySwitchError::from(error) as u32,
            Ok(()) if had_queues && self.state != FwState::Ready => FaultCode::Quiesce as u32,
            Ok(()) => 0,
        }
    }

    /// Returns the table with what the host has written to its half.
    ///
    /// The limits come from our copy: the host can write to the whole table in the GSM.
    fn host_table(&mut self) -> CfgTable {
        let Controller { bus, identity, .. } = &mut self.controller;
        let mut raw = identity.table().to_bytes();
        raw[HOST_HALF_OFFSET..].copy_from_slice(&bus.read_host_half());
        CfgTable::from_bytes(&raw)
    }

    /// Drops the queues and the commands, waits for all transfers and becomes [`FwState::Ready`], or a fault when they
    /// do not stop.
    fn reset(&mut self, now_ms: u64) {
        self.session = None;
        // The DMA engine is shared with the disks: it is reset only after their transfers have stopped.
        let transport = self.controller.transport.reset(now_ms);
        // The host looks at all PHYs after a reset, so what was before it is no news.
        self.controller.transport.take_phy_events();
        self.controller.events = AsyncEvents::default();
        if transport.and_then(|()| self.controller.bus.quiesce()).is_err() {
            return self.fail(FaultCode::Quiesce);
        }
        for _ in 0..MAX_WORDS {
            if self.controller.bus.pop_doorbell().is_none() {
                break;
            }
        }
        self.controller.bus.write_table_word(TableWord::LastError, 0);
        self.set_state(FwState::Ready);
    }

    /// Starts the queues of the host, or tells it what is wrong and stays [`FwState::Ready`].
    fn commit(&mut self) {
        match self.configure() {
            Ok(session) => {
                self.session = Some(session);
                self.controller.bus.write_table_word(TableWord::LastError, 0);
                self.set_state(FwState::Running);
            }
            Err(error) => {
                self.controller.bus.log_event(LineBuf::new().put_str("CFG ERR ").put_u32_dec(error as u32));
                self.controller.bus.write_table_word(TableWord::LastError, error as u32);
            }
        }
    }

    /// Checks what the host has written to the table and reads its queue descriptors.
    fn configure(&mut self) -> Result<Session, ConfigError> {
        let config = self.host_table().host_config()?;

        let Controller { bus, identity, .. } = &mut self.controller;
        let mut descs = [0; MAX_QUEUES as usize * QueueDesc::SIZE];
        let list = &mut descs[..usize::from(config.num_queues()) * QueueDesc::SIZE];
        if !identity.reaches(config.queue_desc_addr(), list.len() as u64) {
            return Err(ConfigError::QueueDesc);
        }
        let mut used = HostRanges::new();
        used.add(config.queue_desc_addr(), list.len() as u64);
        bus.dma_read_host(config.queue_desc_addr(), list).map_err(|_| ConfigError::QueueDescDma)?;

        let queues = [const { None }; MAX_QUEUES as usize];
        let mut session = Session { queues, cmd_timeout_ms: config.cmd_timeout_ms() };
        for (queue, raw) in session.queues.iter_mut().zip(list.as_chunks::<{ QueueDesc::SIZE }>().0) {
            let desc = QueueDesc::from_bytes(raw);
            config.check_queue(&desc)?;
            if desc.flags & QueueDesc::ENABLE == 0 {
                continue;
            }
            let depth = u64::from(config.depth().get());
            let rings = [(desc.sq_dma_addr, depth * Sqe::SIZE as u64), (desc.cq_dma_addr, depth * Cqe::SIZE as u64)];
            for (start, length) in rings {
                if !identity.reaches(start, length) || !used.add(start, length) {
                    return Err(ConfigError::QueueDesc);
                }
            }
            *queue = Some(Queue::new(&config, &desc));
        }
        if session.queues.iter().all(Option::is_none) {
            return Err(ConfigError::QueueDesc);
        }
        Ok(session)
    }

    /// Lets the transport work, with or without queues, and completes the commands that have ended.
    fn finish_commands(&mut self, now_ms: u64) {
        for _ in 0..MAX_FINISHED {
            let Controller { bus, transport, .. } = &mut self.controller;
            let Some(finished) = transport.poll(now_ms, bus) else { return };
            let Some(session) = &mut self.session else { continue };
            let Some(Some(queue)) = session.queues.get_mut(usize::from(finished.id.queue)) else { continue };
            if let Err(code) = self.controller.complete(queue, finished.id.tag, finished.outcome) {
                return self.fail(code);
            }
        }
    }

    /// Completes the `ASYNC_EVENT` that waits when something has happened at the PHYs. Without one the events add up for
    /// the next.
    fn report_events(&mut self) {
        let Controller { transport, events, .. } = &mut self.controller;
        events.add(transport.take_phy_events());
        let Some(session) = &mut self.session else { return };
        // Only a command of this queue can wait.
        let Some(Some(queue)) = session.queues.get_mut(usize::from(EVENT_QUEUE)) else { return };
        let Some((tag, outcome)) = events.finish() else { return };
        if let Err(code) = self.controller.complete(queue, tag, outcome) {
            self.fail(code);
        }
    }

    /// Takes the doorbell words and executes the next command of each queue.
    fn serve(&mut self) {
        let Some(session) = &mut self.session else { return };
        session.take_doorbells(&mut self.controller.bus);
        for (number, queue) in (0..).zip(&mut session.queues) {
            let Some(queue) = queue else { continue };
            if let Err(code) = self.controller.serve_next(number, queue, session.cmd_timeout_ms) {
                return self.fail(code);
            }
        }
    }

    /// Stops the queues and reports the code.
    ///
    /// A repeated fault is not reported again: a reset that does not finish is tried without end, and `last_error` may
    /// hold the result of an emergency switch that the host has not read yet.
    fn fail(&mut self, code: FaultCode) {
        self.session = None;
        self.controller.events.cancel();
        let state = FwState::Fault(code as u8);
        if self.state != state {
            self.controller.bus.log_event(LineBuf::new().put_str("FAULT 0x").put_hex_u8(code as u8));
            self.controller.bus.write_table_word(TableWord::LastError, code as u32);
            self.set_state(state);
        }
    }

    /// Shows the state to the host. The scratchpad comes last: it is what the host waits for.
    fn set_state(&mut self, state: FwState) {
        self.state = state;
        self.controller.bus.write_table_word(TableWord::ActiveState, state.to_raw());
        self.controller.bus.write_scratchpad(state.to_raw());
    }
}

impl<H: HostBus, T: Transport, F: NorBus> Controller<'_, H, T, F> {
    /// Executes the next command of a queue, if there is one, and completes it unless the transport works on it.
    fn serve_next(&mut self, number: u8, queue: &mut Queue, timeout_ms: u32) -> Result<(), FaultCode> {
        let Some(slot) = queue.ring.pop() else { return Ok(()) };
        let mut raw = AlignedBuf([0; Sqe::SIZE]);
        let address = queue.sq_addr + u64::from(slot) * Sqe::SIZE as u64;
        self.bus.dma_read_host(address, &mut raw.0).map_err(|_| FaultCode::SqeDma)?;
        let sqe = Sqe::from_bytes(&raw.0);
        match self.execute(number, &sqe, timeout_ms) {
            Some(outcome) => self.complete(queue, sqe.tag, outcome),
            None => Ok(()),
        }
    }

    /// Writes the completion of a command and tells the host.
    fn complete(&mut self, queue: &mut Queue, tag: u32, outcome: TransportOutcome) -> Result<(), FaultCode> {
        let cqe = Cqe {
            tag,
            sq_head: queue.ring.head(),
            status: Cqe::encode_status(outcome.status, queue.cursor.phase()),
            residual: outcome.residual,
            detail: outcome.detail,
        };
        let address = queue.cq_addr + u64::from(queue.cursor.index()) * Cqe::SIZE as u64;
        // One transfer of 16 bytes: the host must not see the phase before the other fields.
        self.bus.dma_write_host(address, &cqe.to_bytes()).map_err(|_| FaultCode::CqeDma)?;
        queue.cursor.advance();
        match queue.vector {
            Some(vector) => self.bus.raise_irq(vector).map_err(|_| FaultCode::Irq),
            None => Ok(()),
        }
    }
}

#[cfg(test)]
mod tests;
