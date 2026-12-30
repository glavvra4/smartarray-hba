//! Built-in SAS expander discovery and unified target registry (`MAX_TARGETS = 248`).
//!
//! All large tables (`TargetTable`, `[PortDiscovery; MAX_PHYS]`) have an all-zero empty state so they live inside
//! [`super::transport::SasMemory`] in DDR2 `.bss` with zero flash footprint.

use core::ops::Range;

use pm8011_pac::sas::PortId;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{LinkRate, MAX_PHYS, MAX_TARGETS, PhyProtocol, TargetResetAction};

use super::iost::IostTag;
use super::itct::ItctTag;

/// Initial debounce interval after a root expander attaches so sibling lanes of a wide port can join first.
pub const INITIAL_DISCOVERY_DEBOUNCE_MS: u64 = 150;
/// Debounce interval for `SSPA_BROADCAST` before starting a new discovery pass.
pub const BROADCAST_DEBOUNCE_MS: u64 = 250;
/// Delay between retries when an expander reports the `CONFIGURING` bit in `REPORT GENERAL`.
pub const CONFIGURING_RETRY_MS: u64 = 200;
/// Maximum number of retries while waiting for an expander to clear `CONFIGURING`.
pub const MAX_CONFIGURING_RETRIES: u8 = 10;
/// Delay before the PHYs of an expander that hold the spin-up of a SATA disk are queried again.
pub const SPINUP_HOLD_RETRY_MS: u64 = 200;
/// Maximum number of times the held PHYs of one expander are queried again: about 6 s for all of them together.
pub const MAX_SPINUP_HOLD_RETRIES: u8 = 30;
/// Delay before retrying a failed or timed-out `REPORT GENERAL` on the root expander.
pub const ROOT_RG_RETRY_MS: u64 = 300;
/// Maximum number of retries when the root expander's `REPORT GENERAL` fails or times out.
pub const MAX_ROOT_RG_RETRIES: u8 = 3;
/// Delay between automatic follow-up rescans when an expander completes discovery with 0 remote targets (staggered
/// backplane spin-up on cold power-on).
pub const EMPTY_RESCAN_INTERVAL_MS: u64 = 2000;
/// Maximum number of automatic follow-up rescans while an expander has 0 remote targets.
pub const MAX_EMPTY_RESCANS: u8 = 5;
/// Timeout for a single internal discovery SMP request.
pub const DISCOVERY_SMP_TIMEOUT_MS: u64 = 3000;
/// Maximum number of expanders visited in one BFS pass on a single port.
pub const MAX_EXPANDERS_PER_PORT: usize = 16;
/// Maximum number of PHYs queried per expander.
pub const MAX_EXPANDER_PHYS: u8 = 128;

/// Inline 4-byte `SMP REPORT GENERAL` request (excluding 4-byte hardware CRC).
pub const SMP_REPORT_GENERAL: [u8; 4] = [0x40, 0x00, 0x11, 0x00];

/// Returns the smaller of two negotiated link rates (preserving `Unknown` only if both are unknown).
pub const fn min_link_rate(a: LinkRate, b: LinkRate) -> LinkRate {
    match (a as u8, b as u8) {
        (0, _) => b,
        (_, 0) => a,
        (x, y) if x <= y => a,
        _ => b,
    }
}

/// Returns the higher of two negotiated link rates.
pub const fn max_link_rate(a: LinkRate, b: LinkRate) -> LinkRate {
    if (a as u8) >= (b as u8) { a } else { b }
}

/// Builds an inline 12-byte `SMP DISCOVER` request (excluding 4-byte hardware CRC) for expander PHY `exp_phy`.
pub const fn smp_discover_request(exp_phy: u8) -> [u8; 12] {
    [0x40, 0x10, 0x1c, 0x00, 0, 0, 0, 0, 0, exp_phy, 0, 0]
}

/// Builds an inline 40-byte `SMP PHY CONTROL` request (excluding 4-byte hardware CRC) for expander PHY `exp_phy`.
pub const fn smp_phy_control_request(exp_phy: u8, action: TargetResetAction) -> [u8; 40] {
    let mut req = [0_u8; 40];
    req[0] = 0x40;
    req[1] = 0x91;
    req[2] = 0x00;
    req[3] = 0x09;
    req[9] = exp_phy;
    req[10] = match action {
        TargetResetAction::LinkReset => 0x01,
        TargetResetAction::HardReset => 0x02,
    };
    req
}

/// Parsed fields of an `SMP REPORT GENERAL` response.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReportGeneral {
    /// Number of expander PHYs, capped at [`MAX_EXPANDER_PHYS`].
    pub num_phys: u8,
    /// Expander route table is still being configured (`resp[10] & 0x02 != 0`).
    pub configuring: bool,
    /// The expander configures the route tables of other expanders itself (`resp[10] & 0x04 != 0`).
    pub configures_others: bool,
    /// Two table-routed PHYs of the expander may be connected to each other (`resp[10] & 0x80 != 0`).
    pub table_to_table_supported: bool,
}

/// Parses an `SMP REPORT GENERAL` response, returning `None` if malformed or not accepted.
pub fn parse_report_general(resp: &[u8]) -> Option<ReportGeneral> {
    if resp.len() < 11 || resp[0] != 0x41 || resp[1] != 0x00 || resp[2] != 0x00 {
        return None;
    }
    let flags = resp[10];
    Some(ReportGeneral {
        num_phys: resp[9].min(MAX_EXPANDER_PHYS),
        configuring: flags & 0x02 != 0,
        configures_others: flags & 0x04 != 0,
        table_to_table_supported: flags & 0x80 != 0,
    })
}

/// A usable device reported by `SMP DISCOVER` on an expander PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DiscoveredDevice {
    /// Protocol (`SasSsp`, `Sata`, or `SasExpander`).
    pub protocol: PhyProtocol,
    /// Negotiated link rate on the expander PHY (`Gen1`, `Gen2`, or `Gen3`).
    pub link_rate: LinkRate,
    /// 64-bit attached SAS address.
    pub sas_addr: u64,
    /// The PHY is inside the expander and has no lanes (`resp[43] & 0x80 != 0`), as that of an SES processor.
    pub virtual_phy: bool,
    /// Routing attribute of the PHY (`resp[44] & 0x0f`): 0 direct, 1 subtractive, 2 table.
    pub routing_attribute: u8,
}

/// What an `SMP DISCOVER` response says about an expander PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DiscoverResult {
    /// A usable device.
    Ready(DiscoveredDevice),
    /// A SATA disk whose spin-up the expander holds: it has no link yet, and its address may be missing.
    SpinupHold,
    /// Nothing to use: unused, unattached, invalid, or looping back to the HBA or parent expander.
    Ignored,
}

/// The negotiated link rate of a PHY that holds the spin-up of a SATA disk.
const RATE_SPINUP_HOLD: u8 = 5;

/// Returns whether `resp` is an accepted `SMP DISCOVER` response with all fields that every version of SAS has.
pub fn is_discover_valid(resp: &[u8]) -> bool {
    resp.len() >= 32 && resp[0] == 0x41 && resp[1] == 0x10 && resp[2] == 0x00
}

/// Parses an `SMP DISCOVER` response.
///
/// SAS-1.1 `SMP DISCOVER` responses without the hardware-stripped 4-byte CRC are 52 bytes (`aap2.mem` `0x80330d3c`
/// reads up to byte 51). The fields that a device cannot do without lie in `0..=31`; those behind them are 0 in a
/// shorter response.
pub fn parse_discover(resp: &[u8], local_sas_addr: u64, parent_sas_addr: u64) -> DiscoverResult {
    if !is_discover_valid(resp) {
        return DiscoverResult::Ignored;
    }
    let dev_type = (resp[12] >> 4) & 0x07;
    let raw_rate = resp[13] & 0x0f;
    if dev_type == 1 && raw_rate == RATE_SPINUP_HOLD {
        return DiscoverResult::SpinupHold;
    }
    let Some(link_rate) = LinkRate::from_raw(raw_rate).filter(|rate| *rate != LinkRate::Unknown) else {
        return DiscoverResult::Ignored;
    };
    let target_ports = resp[15];
    let mut sas_bytes = [0; 8];
    sas_bytes.copy_from_slice(&resp[24..32]);
    let sas_addr = u64::from_be_bytes(sas_bytes);
    if sas_addr == 0 || sas_addr == local_sas_addr || sas_addr == parent_sas_addr {
        return DiscoverResult::Ignored;
    }
    let protocol = if dev_type == 1 && (target_ports & 0x08) != 0 {
        PhyProtocol::SasSsp
    } else if dev_type == 1 && (target_ports & 0x05) != 0 {
        PhyProtocol::Sata
    } else if matches!(dev_type, 2 | 3) && (target_ports & 0x02) != 0 {
        PhyProtocol::SasExpander
    } else {
        return DiscoverResult::Ignored;
    };
    DiscoverResult::Ready(DiscoveredDevice {
        protocol,
        link_rate,
        sas_addr,
        virtual_phy: resp.get(43).is_some_and(|byte| byte & 0x80 != 0),
        routing_attribute: resp.get(44).map_or(0, |byte| byte & 0x0f),
    })
}

/// The last failed command of a target, so that the same error again does not fill the log.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LastIoError {
    /// Status of the completion.
    pub status: StatusCode,
    /// Detail of the completion.
    pub detail: u32,
    /// `SK/ASC/ASCQ` of the sense data, if the device has sent any.
    pub sense: Option<[u8; 3]>,
    /// Number of times the error has come again since it was last logged.
    pub suppressed: u16,
}

impl LastIoError {
    /// Returns whether both are the same error, however many times each has come.
    pub fn is_same(&self, other: &Self) -> bool {
        (self.status, self.detail, self.sense) == (other.status, other.detail, other.sense)
    }
}

/// One target in the unified target registry (direct-attach or behind an expander).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TargetRecord {
    /// Active ITCT tag (index `8..=255` plus 2-bit generation).
    pub tag: ItctTag,
    /// Root HBA hardware port (`0..7`).
    pub port_id: PortId,
    /// Device protocol (`Sata`, `SasSsp`, or `SasExpander`).
    pub protocol: PhyProtocol,
    /// Effective negotiated link rate.
    pub link_rate: LinkRate,
    /// `true` for direct-attach HBA devices, `false` for targets behind an expander.
    pub is_direct: bool,
    /// Expander PHY index (`0..254`) for remote targets, or HBA PHY index (`0..7`) for direct-attach.
    pub expander_phy_id: u8,
    /// Mark-and-sweep flag used during an expander discovery pass.
    pub seen_in_pass: bool,
    /// SATA/STP target reported an NCQ error and awaits host recovery.
    pub ncq_error_pending: bool,
    /// Index into `SasTransport::recoveries` (`0..8`) while firmware reads NCQ error log.
    pub recovery_slot: Option<u8>,
    /// Parent expander ITCT handle, or [`pm8011_proto::sas::NO_HANDLE`] for direct-attach.
    pub parent_handle: u16,
    /// 64-bit SAS address (0 for direct-attach SATA).
    pub sas_addr: u64,
    /// 64-bit SAS address of the parent expander (0 for direct-attach).
    pub parent_sas_addr: u64,
    /// Error of the last command, `None` after one that has succeeded.
    pub last_error: Option<LastIoError>,
}

/// A slot of [`TargetTable`] whose empty state is all zero bytes so it lives in `.bss`.
#[derive(Clone, Copy)]
#[repr(u8)]
enum TargetSlot {
    Empty = 0,
    Active(TargetRecord) = 1,
}

impl TargetSlot {
    const fn as_ref(&self) -> Option<&TargetRecord> {
        match self {
            Self::Empty => None,
            Self::Active(record) => Some(record),
        }
    }

    const fn as_mut(&mut self) -> Option<&mut TargetRecord> {
        match self {
            Self::Empty => None,
            Self::Active(record) => Some(record),
        }
    }
}

/// O(1) registry of all active targets indexed by `itct_handle - 8` (`0..248`).
pub struct TargetTable {
    slots: [TargetSlot; MAX_TARGETS],
}

impl TargetTable {
    /// Returns an empty table (all zero bytes).
    pub const fn new() -> Self {
        Self { slots: [TargetSlot::Empty; MAX_TARGETS] }
    }

    fn slot_index(handle: u16) -> Option<usize> {
        let idx = usize::from(handle).checked_sub(MAX_PHYS)?;
        (idx < MAX_TARGETS).then_some(idx)
    }

    /// Inserts or replaces the target at its ITCT handle index.
    pub fn insert(&mut self, record: TargetRecord) {
        if let Some(idx) = Self::slot_index(record.tag.index()) {
            self.slots[idx] = TargetSlot::Active(record);
        }
    }

    /// Returns the target with `handle` (`8..=255`).
    pub fn get(&self, handle: u16) -> Option<&TargetRecord> {
        self.slots.get(Self::slot_index(handle)?)?.as_ref()
    }

    /// Returns a mutable reference to the target with `handle` (`8..=255`).
    pub fn get_mut(&mut self, handle: u16) -> Option<&mut TargetRecord> {
        self.slots.get_mut(Self::slot_index(handle)?)?.as_mut()
    }

    /// Returns the target matching both ITCT index and 2-bit generation.
    pub fn get_by_tag(&self, tag: ItctTag) -> Option<&TargetRecord> {
        self.get(tag.index()).filter(|record| record.tag == tag)
    }

    /// Clears the target with `handle`.
    pub fn clear(&mut self, handle: u16) {
        if let Some(idx) = Self::slot_index(handle) {
            self.slots[idx] = TargetSlot::Empty;
        }
    }

    /// Iterates over all active targets in handle order.
    pub fn iter(&self) -> impl Iterator<Item = &TargetRecord> {
        self.slots.iter().filter_map(TargetSlot::as_ref)
    }

    /// Iterates mutably over all active targets in handle order.
    pub fn iter_mut(&mut self) -> impl Iterator<Item = &mut TargetRecord> {
        self.slots.iter_mut().filter_map(TargetSlot::as_mut)
    }

    /// Finds an existing expander-attached target on `port_id` matching `(sas_addr, protocol)`.
    pub fn find_remote_mut(
        &mut self,
        port_id: PortId,
        sas_addr: u64,
        protocol: PhyProtocol,
    ) -> Option<&mut TargetRecord> {
        self.iter_mut()
            .find(|t| !t.is_direct && t.port_id == port_id && t.sas_addr == sas_addr && t.protocol == protocol)
    }
}

impl Default for TargetTable {
    fn default() -> Self {
        Self::new()
    }
}

/// One expander queued in the BFS discovery traversal of a port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExpanderNode {
    /// 64-bit SAS address of the expander.
    pub sas_addr: u64,
    /// ITCT tag used to address SMP frames to this expander.
    pub handle: ItctTag,
    /// Effective link rate along the path from the HBA to this expander.
    pub rate: LinkRate,
}

impl ExpanderNode {
    const ZERO: Self = Self { sas_addr: 0, handle: ItctTag::from_raw(0), rate: LinkRate::Unknown };
}

/// Current step of an active discovery pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DiscoveryStep {
    /// Ready to send `REPORT GENERAL` once `now_ms >= wait_until_ms`.
    NeedReportGeneral {
        /// Number of `CONFIGURING` retries already performed for this expander.
        retries: u8,
        /// Earliest timestamp at which to transmit.
        wait_until_ms: u64,
    } = 0,
    /// Waiting for `REPORT GENERAL` response on `iost`.
    WaitReportGeneral {
        /// Active IOST tag.
        iost: IostTag,
        /// Number of `CONFIGURING` retries already performed for this expander.
        retries: u8,
    } = 1,
    /// Ready to send `DISCOVER` for `next_phy` once `now_ms >= wait_until_ms`.
    NeedDiscover {
        /// Total PHYs reported by this expander.
        num_phys: u8,
        /// Next PHY index to query.
        next_phy: u8,
        /// Earliest timestamp at which to transmit.
        wait_until_ms: u64,
    } = 2,
    /// Waiting for `DISCOVER` response on `iost`.
    WaitDiscover {
        /// Active IOST tag.
        iost: IostTag,
        /// Total PHYs reported by this expander.
        num_phys: u8,
        /// PHY index being queried.
        phy_id: u8,
    } = 3,
}

/// Active BFS discovery pass on one hardware port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PassState {
    /// Expanders discovered/queued on this port (index 0 is always the root expander).
    pub queue: [ExpanderNode; MAX_EXPANDERS_PER_PORT],
    /// Index of the expander currently being scanned.
    pub q_head: u8,
    /// Total number of expanders enqueued in `queue`.
    pub q_len: u8,
    /// Current SMP request/response step.
    pub step: DiscoveryStep,
    /// Number of failed/timed-out root `REPORT GENERAL` retries already performed in this pass.
    pub rg_err_retries: u8,
    /// Another `BROADCAST` arrived while this pass was running; schedule a fresh pass afterward.
    pub restart_after: bool,
    /// Whether any target was added, modified, or removed in this pass.
    pub changed: bool,
    /// Whether this pass was triggered by `SSPA_BROADCAST`.
    pub from_broadcast: bool,
    /// A `REPORT GENERAL` or `DISCOVER` failed; skip sweep on completion to avoid wiping live drives on a glitch.
    pub aborted: bool,
    /// The PHYs of the current expander that hold the spin-up of a SATA disk, one bit for each.
    held: [u8; MAX_EXPANDER_PHYS as usize / 8],
    /// How many times the held PHYs of the current expander have been queried again.
    hold_rounds: u8,
}

impl PassState {
    const ZERO: Self = Self {
        queue: [ExpanderNode::ZERO; MAX_EXPANDERS_PER_PORT],
        q_head: 0,
        q_len: 0,
        step: DiscoveryStep::NeedReportGeneral { retries: 0, wait_until_ms: 0 },
        rg_err_retries: 0,
        restart_after: false,
        changed: false,
        from_broadcast: false,
        aborted: false,
        held: [0; MAX_EXPANDER_PHYS as usize / 8],
        hold_rounds: 0,
    };

    /// Resets the pass in place seeded with the root expander.
    pub fn reset(&mut self, root: ExpanderNode, from_broadcast: bool) {
        self.queue[0] = root;
        self.q_head = 0;
        self.q_len = 1;
        self.step = DiscoveryStep::NeedReportGeneral { retries: 0, wait_until_ms: 0 };
        self.rg_err_retries = 0;
        self.restart_after = false;
        self.changed = false;
        self.from_broadcast = from_broadcast;
        self.aborted = false;
        self.clear_held();
    }

    /// Returns the expander currently being queried.
    pub fn current(&self) -> Option<ExpanderNode> {
        (self.q_head < self.q_len).then(|| self.queue[usize::from(self.q_head)])
    }

    /// Returns whether `sas_addr` is already queued or visited in this pass.
    pub fn contains_sas(&self, sas_addr: u64) -> bool {
        self.queue[..usize::from(self.q_len)].iter().any(|node| node.sas_addr == sas_addr)
    }

    /// Enqueues a cascaded expander if not already seen and space remains.
    pub fn push_expander(&mut self, node: ExpanderNode) -> bool {
        if self.contains_sas(node.sas_addr) || usize::from(self.q_len) >= MAX_EXPANDERS_PER_PORT {
            return false;
        }
        self.queue[usize::from(self.q_len)] = node;
        self.q_len += 1;
        true
    }

    /// Moves to the next expander in the BFS queue; returns `false` when all expanders have been scanned.
    pub fn advance_expander(&mut self) -> bool {
        self.q_head += 1;
        self.clear_held();
        if self.q_head < self.q_len {
            self.step = DiscoveryStep::NeedReportGeneral { retries: 0, wait_until_ms: 0 };
            true
        } else {
            false
        }
    }

    /// Remembers whether a PHY of the current expander holds the spin-up of its disk, and returns what it did before.
    pub fn set_held(&mut self, phy_id: u8, is_held: bool) -> bool {
        let was_held = self.is_held(phy_id);
        if was_held != is_held
            && let Some(byte) = self.held.get_mut(usize::from(phy_id / 8))
        {
            *byte ^= 1_u8 << (phy_id % 8);
        }
        was_held
    }

    fn is_held(&self, phy_id: u8) -> bool {
        self.held.get(usize::from(phy_id / 8)).is_some_and(|byte| (byte >> (phy_id % 8)) & 1 != 0)
    }

    /// Returns how many PHYs of the current expander hold the spin-up of their disks.
    pub fn held_count(&self) -> u32 {
        self.held.iter().map(|byte| byte.count_ones()).sum()
    }

    /// Returns the step after the `DISCOVER` of `phy_id`, `None` when the current expander is done.
    ///
    /// All PHYs are queried once, so that a held disk does not delay the ready ones. Then the held ones are queried
    /// again in rounds, up to [`MAX_SPINUP_HOLD_RETRIES`] with [`SPINUP_HOLD_RETRY_MS`] before each.
    pub fn next_discover(&mut self, num_phys: u8, phy_id: u8, now_ms: u64) -> Option<DiscoveryStep> {
        let from = phy_id.saturating_add(1);
        let next =
            if self.hold_rounds == 0 { (from < num_phys).then_some(from) } else { self.first_held(from..num_phys) };
        if let Some(next_phy) = next {
            return Some(DiscoveryStep::NeedDiscover { num_phys, next_phy, wait_until_ms: 0 });
        }
        if self.hold_rounds >= MAX_SPINUP_HOLD_RETRIES {
            return None;
        }
        let next_phy = self.first_held(0..num_phys)?;
        self.hold_rounds += 1;
        Some(DiscoveryStep::NeedDiscover { num_phys, next_phy, wait_until_ms: now_ms + SPINUP_HOLD_RETRY_MS })
    }

    fn first_held(&self, mut phys: Range<u8>) -> Option<u8> {
        phys.find(|phy_id| self.is_held(*phy_id))
    }

    fn clear_held(&mut self) {
        self.held.fill(0);
        self.hold_rounds = 0;
    }
}

/// Phase of a [`PortDiscovery`] state machine (`Idle = 0` is all zero bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum DiscoveryPhase {
    /// No discovery running or pending.
    Idle = 0,
    /// `BROADCAST` received; coalescing for [`BROADCAST_DEBOUNCE_MS`] before starting a pass.
    Debouncing {
        /// Earliest timestamp at which to start the pass.
        start_at_ms: u64,
        /// Whether triggered by `BROADCAST`.
        from_broadcast: bool,
    } = 1,
    /// Active BFS discovery pass (data stored in [`PortDiscovery::walk`]).
    Running = 2,
}

/// Per-port expander discovery state; initial state is all zero bytes for `.bss` placement.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortDiscovery {
    /// Current lifecycle phase.
    pub phase: DiscoveryPhase,
    /// BFS state for [`DiscoveryPhase::Running`].
    pub walk: PassState,
    /// Remaining automatic follow-up rescans if discovery finishes with 0 remote targets.
    pub empty_rescans_left: u8,
    /// Earliest timestamp for the next automatic empty-expander rescan (0 when none is armed).
    pub empty_rescan_at_ms: u64,
}

impl PortDiscovery {
    /// Returns the idle state (all zero bytes).
    pub const fn new() -> Self {
        Self { phase: DiscoveryPhase::Idle, walk: PassState::ZERO, empty_rescans_left: 0, empty_rescan_at_ms: 0 }
    }

    /// Returns whether discovery is pending or running on this port.
    pub const fn is_active(&self) -> bool {
        !matches!(self.phase, DiscoveryPhase::Idle)
    }

    /// Immediately starts a discovery pass for `root`.
    pub fn start_immediate(&mut self, root: ExpanderNode, from_broadcast: bool) {
        self.walk.reset(root, from_broadcast);
        self.phase = DiscoveryPhase::Running;
        self.empty_rescan_at_ms = 0;
    }

    /// Schedules an initial discovery pass after [`INITIAL_DISCOVERY_DEBOUNCE_MS`] so sibling lanes of a wide port
    /// can join before `REPORT GENERAL` is sent.
    pub fn schedule_initial(&mut self, now_ms: u64) {
        self.walk.aborted = false;
        self.empty_rescans_left = MAX_EMPTY_RESCANS;
        self.empty_rescan_at_ms = 0;
        self.phase =
            DiscoveryPhase::Debouncing { start_at_ms: now_ms + INITIAL_DISCOVERY_DEBOUNCE_MS, from_broadcast: false };
    }

    /// Arms or clears the next automatic follow-up rescan after a discovery pass completes.
    pub fn on_pass_finished(&mut self, remote_targets: u32, now_ms: u64) {
        if remote_targets > 0 || self.empty_rescans_left == 0 {
            self.empty_rescans_left = 0;
            self.empty_rescan_at_ms = 0;
        } else {
            self.empty_rescans_left -= 1;
            self.empty_rescan_at_ms = now_ms + EMPTY_RESCAN_INTERVAL_MS;
        }
    }

    /// Returns whether a scheduled empty-expander rescan is due at `now_ms`.
    pub const fn is_empty_rescan_due(&self, now_ms: u64) -> bool {
        matches!(self.phase, DiscoveryPhase::Idle) && self.empty_rescan_at_ms != 0 && now_ms >= self.empty_rescan_at_ms
    }

    /// Records a `SSPA_BROADCAST` on this port, debouncing by [`BROADCAST_DEBOUNCE_MS`].
    pub fn on_broadcast(&mut self, now_ms: u64) {
        self.empty_rescan_at_ms = 0;
        match self.phase {
            DiscoveryPhase::Idle | DiscoveryPhase::Debouncing { .. } => {
                self.phase =
                    DiscoveryPhase::Debouncing { start_at_ms: now_ms + BROADCAST_DEBOUNCE_MS, from_broadcast: true };
            }
            DiscoveryPhase::Running => {
                self.walk.restart_after = true;
                self.walk.from_broadcast = true;
            }
        }
    }

    /// Cancels any pending or active discovery on this port.
    pub fn cancel(&mut self) {
        self.phase = DiscoveryPhase::Idle;
        self.walk.aborted = false;
        self.empty_rescans_left = 0;
        self.empty_rescan_at_ms = 0;
    }
}

impl Default for PortDiscovery {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use pm8011_pac::sas::PortId;
    use pm8011_proto::sas::{LinkRate, NO_HANDLE, PhyProtocol, TargetResetAction};

    use super::{
        DiscoverResult, DiscoveredDevice, DiscoveryPhase, DiscoveryStep, ExpanderNode, MAX_SPINUP_HOLD_RETRIES,
        PassState, PortDiscovery, ReportGeneral, SMP_REPORT_GENERAL, TargetRecord, TargetTable, max_link_rate,
        min_link_rate, parse_discover, parse_report_general, smp_discover_request, smp_phy_control_request,
    };
    use crate::sas::itct::ItctTag;

    /// Returns the result for a device behind a real PHY with direct routing.
    fn ready(protocol: PhyProtocol, link_rate: LinkRate, sas_addr: u64) -> DiscoverResult {
        let device = DiscoveredDevice { protocol, link_rate, sas_addr, virtual_phy: false, routing_attribute: 0 };
        DiscoverResult::Ready(device)
    }

    fn discover_resp(dev_type: u8, link_rate: u8, target_ports: u8, sas_addr: u64) -> [u8; 56] {
        let mut resp = [0_u8; 56];
        resp[0] = 0x41;
        resp[1] = 0x10;
        resp[2] = 0x00;
        resp[12] = (dev_type & 0x07) << 4;
        resp[13] = link_rate & 0x0f;
        resp[15] = target_ports;
        resp[24..32].copy_from_slice(&sas_addr.to_be_bytes());
        resp
    }

    #[test]
    fn smp_builders_match_spl_wire_layout() {
        assert_eq!(SMP_REPORT_GENERAL, [0x40, 0x00, 0x11, 0x00]);
        assert_eq!(smp_discover_request(11), [0x40, 0x10, 0x1c, 0x00, 0, 0, 0, 0, 0, 11, 0, 0]);
        let link = smp_phy_control_request(5, TargetResetAction::LinkReset);
        let hard = smp_phy_control_request(9, TargetResetAction::HardReset);
        assert_eq!((&link[..12], &link[12..]), (&[0x40, 0x91, 0x00, 0x09, 0, 0, 0, 0, 0, 5, 1, 0][..], &[0; 28][..]));
        assert_eq!((&hard[..12], &hard[12..]), (&[0x40, 0x91, 0x00, 0x09, 0, 0, 0, 0, 0, 9, 2, 0][..], &[0; 28][..]));
    }

    #[test]
    fn report_general_parses_phy_count_and_routing_bits() {
        let none = ReportGeneral {
            num_phys: 36,
            configuring: false,
            configures_others: false,
            table_to_table_supported: false,
        };
        let mut resp = [0_u8; 16];
        (resp[0], resp[1], resp[2], resp[9]) = (0x41, 0x00, 0x00, 36);
        for (flags, expected) in [
            (0x02, ReportGeneral { configuring: true, ..none }),
            (0x04, ReportGeneral { configures_others: true, ..none }),
            (0x80, ReportGeneral { table_to_table_supported: true, ..none }),
            (0x79, none),
        ] {
            resp[10] = flags;
            assert_eq!(parse_report_general(&resp), Some(expected), "{flags:#x}");
        }
        (resp[9], resp[10]) = (200, 0);
        assert_eq!(parse_report_general(&resp), Some(ReportGeneral { num_phys: 128, ..none }));
        resp[2] = 0x02;
        assert_eq!(parse_report_general(&resp), None);
        assert_eq!(parse_report_general(&resp[..10]), None);
    }

    #[test]
    fn discover_classifies_ssp_stp_and_cascaded_expanders_and_blocks_loops() {
        let local = 0x3000_0000_8011_0001;
        let parent = 0x5001_4380_aaaa_0000;
        let sas_drive = 0x5000_c500_0000_0001;
        let sata_drive = 0x5001_4380_aaaa_0005;
        let sub_exp = 0x5001_4380_bbbb_0000;

        assert_eq!(
            parse_discover(&discover_resp(1, 0x0a, 0x08, sas_drive), local, parent),
            ready(PhyProtocol::SasSsp, LinkRate::Gen3, sas_drive)
        );
        assert_eq!(
            parse_discover(&discover_resp(1, 0x09, 0x05, sata_drive), local, parent),
            ready(PhyProtocol::Sata, LinkRate::Gen2, sata_drive)
        );
        assert_eq!(
            parse_discover(&discover_resp(1, 0x08, 0x01, sata_drive), local, parent),
            ready(PhyProtocol::Sata, LinkRate::Gen1, sata_drive)
        );
        assert_eq!(
            parse_discover(&discover_resp(2, 0x0a, 0x02, sub_exp), local, parent),
            ready(PhyProtocol::SasExpander, LinkRate::Gen3, sub_exp)
        );
        // Anti-loop and invalid rate / zero SAS address filtering.
        for bad in [
            discover_resp(1, 0x0a, 0x08, 0),
            discover_resp(1, 0x0a, 0x08, local),
            discover_resp(2, 0x0a, 0x02, parent),
            discover_resp(1, 0x01, 0x08, sas_drive),
            discover_resp(0, 0x0a, 0x08, sas_drive),
        ] {
            assert_eq!(parse_discover(&bad, local, parent), DiscoverResult::Ignored);
        }
        let short = &discover_resp(1, 0x0a, 0x08, sas_drive)[..31];
        assert_eq!(parse_discover(short, local, parent), DiscoverResult::Ignored);
    }

    #[test]
    fn discover_tells_a_held_sata_disk_from_a_phy_without_a_device() {
        // The expander may not have made up the address of the disk yet.
        for sas_addr in [0, 0x5001_4380_aaaa_0005] {
            assert_eq!(parse_discover(&discover_resp(1, 5, 0x01, sas_addr), 1, 2), DiscoverResult::SpinupHold);
        }
        assert_eq!(parse_discover(&discover_resp(0, 5, 0x01, 3), 1, 2), DiscoverResult::Ignored);
        assert_eq!(parse_discover(&discover_resp(2, 5, 0x02, 3), 1, 2), DiscoverResult::Ignored);
        let mut rejected = discover_resp(1, 5, 0x01, 3);
        rejected[2] = 0x16;
        assert_eq!(parse_discover(&rejected, 1, 2), DiscoverResult::Ignored);
    }

    #[test]
    fn discover_has_the_virtual_phy_and_the_routing_attribute() {
        let mut resp = discover_resp(1, 0x0a, 0x08, 3);
        (resp[43], resp[44]) = (0x8f, 0xf2);
        let DiscoverResult::Ready(device) = parse_discover(&resp, 1, 2) else { panic!("no device") };
        assert_eq!((device.virtual_phy, device.routing_attribute), (true, 2));
        resp[43] = 0x7f;
        let DiscoverResult::Ready(device) = parse_discover(&resp[..44], 1, 2) else { panic!("no device") };
        assert_eq!((device.virtual_phy, device.routing_attribute), (false, 0));
    }

    #[test]
    fn held_phys_are_queried_again_in_rounds_after_the_ready_ones() {
        let query = |next_phy, wait| Some(DiscoveryStep::NeedDiscover { num_phys: 12, next_phy, wait_until_ms: wait });
        let mut walk = PassState::ZERO;
        assert!(!walk.set_held(3, true));
        assert_eq!(walk.next_discover(12, 3, 100), query(4, 0));
        assert!(!walk.set_held(11, true));
        assert_eq!((walk.next_discover(12, 11, 100), walk.held_count()), (query(3, 300), 2));
        // The first disk is ready in the first round, the second one never.
        assert!(walk.set_held(3, false));
        assert_eq!(walk.next_discover(12, 3, 300), query(11, 0));
        for _ in 1..MAX_SPINUP_HOLD_RETRIES {
            assert_eq!(walk.next_discover(12, 11, 1000), query(11, 1200));
        }
        assert_eq!((walk.next_discover(12, 11, 1000), walk.held_count()), (None, 1));
        // The next expander starts anew.
        walk.advance_expander();
        assert_eq!((walk.held_count(), walk.next_discover(12, 11, 1000)), (0, None));
    }

    #[test]
    fn discover_parses_exact_52_byte_sas11_response() {
        let local = 0x3000_0000_8011_0001;
        let parent = 0x5001_4380_aaaa_0000;
        let sas_drive = 0x5000_c500_0000_0042;
        let mut resp52 = [0_u8; 52];
        resp52[..32].copy_from_slice(&discover_resp(1, 0x09, 0x08, sas_drive)[..32]);
        assert_eq!(parse_discover(&resp52, local, parent), ready(PhyProtocol::SasSsp, LinkRate::Gen2, sas_drive));
        // Minimum accepted length is 32 bytes; 31 bytes is rejected.
        assert_eq!(parse_discover(&resp52[..32], local, parent), ready(PhyProtocol::SasSsp, LinkRate::Gen2, sas_drive));
        assert_eq!(parse_discover(&resp52[..31], local, parent), DiscoverResult::Ignored);
    }

    #[test]
    fn target_table_indexes_handles_in_o1_and_respects_generation() {
        let mut table = TargetTable::new();
        let rec = TargetRecord {
            tag: ItctTag::from_raw(0x4008),
            port_id: PortId::ALL[0],
            protocol: PhyProtocol::SasSsp,
            link_rate: LinkRate::Gen2,
            is_direct: false,
            expander_phy_id: 3,
            seen_in_pass: true,
            ncq_error_pending: false,
            recovery_slot: None,
            parent_handle: 8,
            sas_addr: 0x5000_c500_0000_0001,
            parent_sas_addr: 0x5001_4380_aaaa_0000,
            last_error: None,
        };
        table.insert(rec);
        assert_eq!(table.get(8), Some(&rec));
        assert_eq!(table.get_by_tag(ItctTag::from_raw(0x4008)), Some(&rec));
        assert_eq!(table.get_by_tag(ItctTag::from_raw(0x0008)), None);
        assert_eq!(table.get(7), None);
        table.clear(8);
        assert_eq!(table.get(8), None);
        let _ = NO_HANDLE;
    }

    #[test]
    fn discovery_coalesces_broadcasts_and_deduplicates_bfs_expanders() {
        let mut disc = PortDiscovery::new();
        assert!(!disc.is_active());
        disc.on_broadcast(100);
        assert_eq!(disc.phase, DiscoveryPhase::Debouncing { start_at_ms: 350, from_broadcast: true });
        disc.on_broadcast(200);
        assert_eq!(disc.phase, DiscoveryPhase::Debouncing { start_at_ms: 450, from_broadcast: true });

        let root = ExpanderNode { sas_addr: 0x5001, handle: ItctTag::from_raw(8), rate: LinkRate::Gen2 };
        let sub = ExpanderNode { sas_addr: 0x5002, handle: ItctTag::from_raw(9), rate: LinkRate::Gen2 };
        disc.start_immediate(root, false);
        disc.on_broadcast(500);
        assert_eq!(disc.phase, DiscoveryPhase::Running);
        assert!(disc.walk.restart_after);
        assert!(disc.walk.from_broadcast);
        assert!(!disc.walk.push_expander(root));
        assert!(disc.walk.push_expander(sub));
        assert!(!disc.walk.push_expander(sub));
        assert_eq!(disc.walk.current(), Some(root));
        assert!(disc.walk.advance_expander());
        assert_eq!(disc.walk.current(), Some(sub));
        assert!(!disc.walk.advance_expander());
        assert_eq!(min_link_rate(LinkRate::Gen3, LinkRate::Gen2), LinkRate::Gen2);
        assert_eq!(max_link_rate(LinkRate::Gen1, LinkRate::Gen3), LinkRate::Gen3);
    }

    #[test]
    fn empty_expander_schedules_bounded_rescans_and_stops_when_targets_appear() {
        let mut disc = PortDiscovery::new();
        disc.schedule_initial(100);
        assert_eq!(disc.empty_rescans_left, super::MAX_EMPTY_RESCANS);
        assert!(!disc.is_empty_rescan_due(10_000));

        // Simulate pass finishing with 0 targets.
        disc.phase = DiscoveryPhase::Idle;
        disc.on_pass_finished(0, 500);
        assert_eq!(disc.empty_rescans_left, super::MAX_EMPTY_RESCANS - 1);
        assert!(!disc.is_empty_rescan_due(2499));
        assert!(disc.is_empty_rescan_due(2500));

        // Once targets appear, automatic rescans stop immediately.
        disc.on_pass_finished(3, 2600);
        assert_eq!(disc.empty_rescans_left, 0);
        assert!(!disc.is_empty_rescan_due(100_000));
    }
}
