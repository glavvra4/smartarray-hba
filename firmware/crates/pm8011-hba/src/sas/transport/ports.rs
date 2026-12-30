//! The links and the ports: how a PHY starts and stops, what a port loses with it, and the time limits.

use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{FIS_SIZE, LinkRate, MAX_PHYS, MAX_TARGETS, PhyProtocol};

use super::log::{phy_line, rate_name};
use super::{SasTransport, index, port_index};
use crate::bus::DmaEngine;
use crate::sas::expander::max_link_rate;
use crate::sas::iost::{CommandKind, IOST_COUNT, IostTag};
use crate::sas::phy::{PendingRecal, PhyState, SasHw, SasHwError, SpinupState, StopReason};
use crate::transport::TransportOutcome;

/// How long a PHY may be without a link before it is started again; the first of the hot-plug times of the stock
/// firmware.
const LINK_RETRY_MS: u64 = 2000;
/// The same while the receiver adapts: the end of the first time must not cut the adaptation off, and one that has
/// stopped must not keep the PHY for ever.
const ADAPTING_LINK_RETRY_MS: u64 = 2 * LINK_RETRY_MS;
/// How long a device may take to name itself after its link is ready: a disk may send its first FIS only after it has
/// spun up.
const IDENTIFY_TIMEOUT_MS: u64 = 35_000;
/// How long the calibration of a stopped PHY may wait for the receivers of the others: their adaptation takes less.
const RECAL_DEFER_MAX_MS: u64 = 20;

impl<H: SasHw> SasTransport<'_, H> {
    pub(super) fn port_contains_phy(&self, port_id: PortId, phy: PhyId) -> bool {
        self.ports[port_index(port_id)].is_some_and(|port| port.phy_mask & (1 << phy.number()) != 0)
    }

    /// Returns whether a PHY belongs to a port and is not stopping.
    pub(super) fn is_active_on(&self, port_id: PortId, phy: PhyId) -> bool {
        self.port_contains_phy(port_id, phy) && self.phys[index(phy)].stopping.is_none()
    }

    pub(super) fn port_has_active_phy(&self, port_id: PortId) -> bool {
        PhyId::ALL.into_iter().any(|phy| self.is_active_on(port_id, phy))
    }

    pub(super) fn port_is_expander(&self, port_id: PortId) -> bool {
        self.ports[port_index(port_id)].is_some_and(|port| port.protocol == PhyProtocol::SasExpander)
    }

    pub(super) fn pause_port_bdma(&mut self, port_id: PortId) -> Result<u8, ()> {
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

    pub(super) fn resume_port_bdma(&mut self, paused_mask: u8) {
        for phy in PhyId::ALL {
            if paused_mask & (1_u8 << phy.number()) != 0 {
                self.hw.resume_phy_bdma(phy);
            }
        }
    }

    /// Changes the state of a PHY and remembers it for the host. The same state again is no news.
    pub(super) fn set_state(&mut self, phy: PhyId, state: PhyState) {
        let runtime = &mut self.phys[index(phy)];
        if runtime.state != state {
            runtime.state = state;
            self.pending_phy_events |= 1 << phy.number();
        }
    }

    /// Starts a PHY. The calibration that its receiver still waits for comes first, whoever starts it.
    pub(super) fn start_phy(&mut self, phy: PhyId, now_ms: u64) {
        if self.phys[index(phy)].pending_recal.take().is_some() {
            self.hw.recalibrate_receiver(phy);
        }
        self.set_state(phy, PhyState::Down);
        let runtime = &mut self.phys[index(phy)];
        self.hw.start_phy(phy, runtime.usable_rates());
        (runtime.started_ms, runtime.saw_signal, runtime.tried_6g) = (Some(now_ms), false, false);
    }

    fn any_other_phy_adapting(&self, phy: PhyId) -> bool {
        PhyId::ALL.into_iter().any(|other| other != phy && self.hw.receiver_status(other).is_adapting())
    }

    /// Calibrates the receivers that wait for it, once no other PHY adapts or their time is over, and starts their
    /// PHYs.
    fn poll_pending_recal(&mut self, now_ms: u64) {
        for phy in PhyId::ALL {
            let runtime = &self.phys[index(phy)];
            // The transfers of a PHY that is stopping once more may still run.
            let Some(recal) = runtime.pending_recal.filter(|_| runtime.stopping.is_none()) else { continue };
            let is_late = now_ms.saturating_sub(recal.since_ms) >= RECAL_DEFER_MAX_MS;
            if !is_late && self.any_other_phy_adapting(phy) {
                continue;
            }
            if recal.restarts {
                self.start_phy(phy, now_ms);
            } else {
                self.phys[index(phy)].pending_recal = None;
                self.hw.recalibrate_receiver(phy);
            }
        }
    }

    /// Counts a try of 6 Gbit/s that has brought no device, and logs the one that makes the PHY leave this rate out.
    fn note_failed_6g(&mut self, phy: PhyId) {
        let runtime = &mut self.phys[index(phy)];
        let rates = runtime.usable_rates();
        runtime.failed_6g = runtime.failed_6g.saturating_add(1);
        if runtime.usable_rates() != rates {
            self.log_phy(phy, "6G off, 3 failed tries");
        }
    }

    /// Stops a PHY. When its transfers do not end, the PHY stays in `stopping` and [`SasTransport::tick`] polls it.
    pub(super) fn stop(&mut self, phy: PhyId, mut reason: StopReason, now_ms: u64) -> Result<(), SasHwError> {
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
    ///
    /// The calibration of the receiver holds the CPU up. While another PHY adapts, it and the start after it are left
    /// to [`SasTransport::poll_pending_recal`].
    fn end_stop(&mut self, phy: PhyId, reason: StopReason, now_ms: u64) {
        // The sequencer forgets the command it holds before the PHY loses its port and the entries are freed.
        self.reset_phy_transport(phy);
        let has_to_wait = self.any_other_phy_adapting(phy);
        if !has_to_wait {
            self.hw.recalibrate_receiver(phy);
        }
        let runtime = &mut self.phys[index(phy)];
        // A second stop does not make the first one wait longer.
        let since_ms = runtime.pending_recal.map_or(now_ms, |recal| recal.since_ms);
        runtime.pending_recal = has_to_wait.then_some(PendingRecal { restarts: reason.restarts, since_ms });
        runtime.ssu_state = SpinupState::Idle;
        let port_id = self.phys[index(phy)].port();
        if reason.status == StatusCode::LinkDown {
            match self.phys[index(phy)].state {
                // The device is gone, and the next one may be another.
                PhyState::Attached(..) => self.phys[index(phy)].failed_6g = 0,
                PhyState::Up(LinkRate::Gen3) => self.note_failed_6g(phy),
                PhyState::Up(_) => self.phys[index(phy)].note_failed_fallback(),
                PhyState::Down | PhyState::Disabled => {}
            }
        }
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
        if reason.restarts && !has_to_wait {
            self.start_phy(phy, now_ms);
        }
    }

    /// Resets the transport of a PHY. One that does not come back is logged: the PHY is stopped by its next error.
    #[inline(never)]
    pub(super) fn reset_phy_transport(&mut self, phy: PhyId) {
        if let Err(error) = self.hw.reset_phy_transport(phy) {
            self.log_hw_error(phy, &error);
        }
    }

    /// Lets the open connections of the port of an expander end, before the answer of its device is acted on.
    #[inline(never)]
    pub(super) fn drain_expander_port(&mut self, port_id: PortId) {
        for phy in PhyId::ALL {
            if self.is_active_on(port_id, phy)
                && let Err(error) = self.hw.drain_expander_phy(phy)
            {
                self.log_hw_error(phy, &error);
            }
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
    /// the port, cancels discovery, takes the entries of all in-flight commands on the port back from the hardware and
    /// completes them. `news` is what the log says about the PHY.
    fn teardown_port(&mut self, port_id: PortId, last_phy: PhyId, reason: StopReason, news: &str, now_ms: u64) {
        self.hw.drain_port_queue(port_id);
        self.memory.discovery[port_index(port_id)].cancel();

        let mut recovery_named = None;
        let mut had_recovery = false;
        for handle in (MAX_PHYS as u16)..(MAX_PHYS + MAX_TARGETS) as u16 {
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
                self.take_back(tag, &[]);
                self.finish(tag, TransportOutcome::from_status(status));
            }
        }
        if let Some((tag, outcome)) = failed {
            self.take_back(tag, &[]);
            self.finish(tag, outcome);
        }
    }

    /// Restarts one PHY after an error, unless it is stopping already.
    pub(super) fn restart(
        &mut self,
        phy: PhyId,
        status: StatusCode,
        failed: Option<(IostTag, TransportOutcome)>,
        now_ms: u64,
    ) {
        if self.phys[index(phy)].stopping.is_none() {
            // A PHY that does not stop is kept for the next tick.
            let _ = self.stop(phy, StopReason { status, failed, restarts: true }, now_ms);
        }
    }

    /// Tears down and restarts every PHY belonging to `port_id` (used when BDMA pause fails or on direct-port error).
    pub(super) fn teardown_all_phys_of_port(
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

    /// Does what must not wait for the next [`SasTransport::tick`]: the steps of the receivers, the calibrations that
    /// wait for them and the PHYs without a link, whose speed negotiation needs an answer within its window.
    pub(super) fn poll_links(&mut self, now_ms: u64) {
        self.hw.poll_receivers();
        self.poll_pending_recal(now_ms);
        for phy in PhyId::ALL {
            let runtime = &self.phys[index(phy)];
            if runtime.state == PhyState::Down && runtime.stopping.is_none() {
                self.poll_down_phy(phy, now_ms);
            }
        }
    }

    /// Looks after the links, timeouts, spin-up, and debounced/active expander discovery once in a millisecond.
    pub(super) fn tick(&mut self, now_ms: u64, dma: &mut impl DmaEngine) {
        for phy in PhyId::ALL {
            let runtime = &self.phys[index(phy)];
            if let Some(reason) = runtime.stopping {
                // Without a wait: the other PHYs and the host must not stand still because of this one.
                if self.hw.is_bdma_idle(phy) {
                    self.end_stop(phy, reason, now_ms);
                }
                continue;
            }
            let is_up = match runtime.state {
                PhyState::Disabled => continue,
                PhyState::Down => {
                    self.retry_down_phy(phy, now_ms);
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
        self.drive_spinup(now_ms);
        self.check_timeouts(now_ms, dma);
        self.drive_discovery(now_ms);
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

    /// Notices a link that is ready, or handles the events of the speed negotiation and restarts OOB once on
    /// `EVENT_SIGNAL` (without `PHY_RESET`). [`SasTransport::attach`] accepts the link once its device is known.
    pub(super) fn poll_down_phy(&mut self, phy: PhyId, now_ms: u64) {
        if let Some(rate) = self.hw.poll_link_rate(phy) {
            self.set_state(phy, PhyState::Up(rate));
            self.phys[index(phy)].up_since_ms = now_ms;
            self.hw.log_event(phy_line(phy).put_str("up ").put_str(rate_name(rate)));
            return;
        }
        let events = self.hw.take_link_events(phy);
        let runtime = &mut self.phys[index(phy)];
        runtime.tried_6g |= events.tries_6g;
        if events.has_signal && !runtime.saw_signal {
            let rates = runtime.usable_rates();
            runtime.started_ms = Some(now_ms);
            runtime.saw_signal = true;
            // A negotiation that has come to 6 Gbit/s already goes on: a new OOB would throw its adaptation away.
            if !runtime.tried_6g {
                self.hw.restart_oob(phy, rates);
            }
        }
    }

    /// Starts a PHY again each time its limit for a link elapses.
    fn retry_down_phy(&mut self, phy: PhyId, now_ms: u64) {
        let is_adapting = self.hw.receiver_status(phy).is_adapting();
        let retry_ms = if is_adapting { ADAPTING_LINK_RETRY_MS } else { LINK_RETRY_MS };
        let runtime = &mut self.phys[index(phy)];
        // The stack may start long after the clock, and the start itself does not know the time.
        let started_ms = *runtime.started_ms.get_or_insert(now_ms);
        if now_ms.saturating_sub(started_ms) < retry_ms {
            return;
        }
        if runtime.tried_6g {
            self.note_failed_6g(phy);
        } else if runtime.saw_signal {
            runtime.note_failed_fallback();
        } else {
            // Nothing is connected: the next device gets all rates of the host again.
            runtime.failed_6g = 0;
        }
        self.start_phy(phy, now_ms);
    }
}
