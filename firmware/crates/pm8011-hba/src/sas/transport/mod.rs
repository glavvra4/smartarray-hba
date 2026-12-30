//! The transport of the disks: `PHY_INFO`, `PHY_CONTROL`, `TARGET_LIST`, `TARGET_RESET`, `STP_EXEC`, `SSP_EXEC`,
//! `SSP_TMF` and `SMP_EXEC` (`docs/protocol.md`) over a [`SasHw`].
//!
//! Supports direct-attach SATA/SAS devices, multi-PHY wide ports (`port_id` `0..7`), built-in asynchronous SAS
//! expander discovery (up to `MAX_TARGETS = 248` targets), inline and indirect DDR SMP frames, and per-target resets
//! without disturbing sibling drives on the same wide port.
//!
//! [`SasTransport`] is one state machine; each module has the methods of one side of it. A command starts in
//! `requests` and `launch` and ends in `completion`; `events` takes what the hardware says, `ports` and `attach` look
//! after the links, `spinup` after the start of the disks, `discovery` after the expanders and `recovery` after the
//! errors of NCQ.

mod attach;
mod completion;
mod discovery;
mod events;
mod finished;
mod launch;
mod log;
mod ports;
mod recovery;
mod requests;
mod spinup;

use core::mem;

use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Opcode, StatusCode};
use pm8011_proto::sas::MAX_PHYS;

use self::finished::FinishedQueue;
use super::expander::{DiscoveryPhase, PortDiscovery, TargetTable};
use super::frame::ReceivedFrame;
use super::iost::{ActiveCommand, IostPool, IostTag};
use super::itct::{ItctPool, ItctTag};
use super::phy::{DEFAULT_RATES, PhyRuntime, PhyState, PortRuntime, Recovery, SasHw, StopReason};
use super::sgl::ListPool;
use crate::bus::{DmaEngine, DmaError};
use crate::transport::{Finished, PhyEvents, Request, Transport, TransportOutcome};

/// The most events that are handled in a row.
const MAX_EVENTS: usize = 64;
/// The most events that wait in the chip: the sizes of its two queues for them.
const EVENTS_IN_CHIP: usize = 0x400 + 0x20;
/// The bits ERR and DF of the status of a SATA device.
const ATA_FAILED: u8 = 0x21;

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
    /// When the first disk of the current spin-up window has started; `None` without a window.
    ssu_window_start_ms: Option<u64>,
    /// How many disks have started in this window.
    ssu_started_in_window: u8,
    /// When the started disks have last got NOTIFY (ENABLE SPINUP) together; `None` without such disks.
    ssu_resend_ms: Option<u64>,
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
            ssu_window_start_ms: None,
            ssu_started_in_window: 0,
            ssu_resend_ms: None,
            logged_timeout_diag: false,
        }
    }

    fn queued(&self, itct: ItctTag) -> impl Iterator<Item = (IostTag, &ActiveCommand)> {
        self.memory.iost.iter().filter(move |(_, command)| command.itct == itct && command.ncq_tag().is_some())
    }

    fn has_commands_on_port(&self, port_id: PortId) -> bool {
        self.memory.iost.iter().any(|(_, command)| command.port_id == port_id)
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
        let enabled = PhyId::ALL.into_iter().filter(|phy| !self.phys[index(*phy)].is_disabled());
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
        // The steps of the adaptation are 200 us apart: they do not wait for the next millisecond.
        self.poll_links(now_ms);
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
            // Phase 3: start stopped PHYs and re-enable any Disabled present PHYs after IMQ is drained. Those that wait
            // for the calibration of their receiver are among them, and `start_phy` makes up for it.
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

/// What has become of a command that was accepted.
enum Started {
    /// It has ended at once.
    Ended(TransportOutcome),
    /// [`Transport::poll`] will report it.
    Runs,
}

const OK: TransportOutcome = TransportOutcome::from_status(StatusCode::Ok);
const INVALID: TransportOutcome = TransportOutcome::from_status(StatusCode::InvalidParam);
const UNSUPPORTED: TransportOutcome = TransportOutcome::from_status(StatusCode::Unsupported);
const LINK_DOWN: TransportOutcome = TransportOutcome::from_status(StatusCode::LinkDown);
const BUSY: TransportOutcome = TransportOutcome::from_status(StatusCode::Busy);

/// Returns the place of a PHY in an array.
fn index(phy: PhyId) -> usize {
    usize::from(phy.number())
}

/// Returns the place of a hardware port in an array.
fn port_index(port: PortId) -> usize {
    usize::from(port.number())
}

fn require(is_valid: bool) -> Result<(), TransportOutcome> {
    if is_valid { Ok(()) } else { Err(INVALID) }
}
