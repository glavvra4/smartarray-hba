//! The built-in asynchronous discovery of the devices behind an expander.

use pm8011_pac::sas::PortId;
use pm8011_proto::sas::{LinkRate, MAX_PHYS, MAX_TARGETS, PhyProtocol};

use super::completion::Dropped;
use super::launch::Outgoing;
use super::log::{discover_line, exp_line, protocol_name};
use super::{SasTransport, port_index};
use crate::sas::expander::{
    CONFIGURING_RETRY_MS, DISCOVERY_SMP_TIMEOUT_MS, DiscoverResult, DiscoveredDevice, DiscoveryPhase, DiscoveryStep,
    ExpanderNode, MAX_CONFIGURING_RETRIES, MAX_ROOT_RG_RETRIES, PortDiscovery, ROOT_RG_RETRY_MS, SMP_REPORT_GENERAL,
    TargetRecord, min_link_rate, parse_discover, parse_report_general, smp_discover_request,
};
use crate::sas::iost::{ActiveCommand, CommandKind, Data, IostKind, IostTag};
use crate::sas::itct::ItctTag;
use crate::sas::phy::SasHw;
use crate::transport::TransportOutcome;

impl<H: SasHw> SasTransport<'_, H> {
    pub(super) fn is_any_discovery_active(&self) -> bool {
        self.memory.discovery.iter().any(PortDiscovery::is_active)
    }

    pub(super) fn start_discovery_pass(&mut self, port_id: PortId, from_broadcast: bool) {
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

    pub(super) fn count_remote_targets(&self, port_id: PortId) -> u32 {
        self.memory.targets.iter().filter(|t| !t.is_direct && t.port_id == port_id).count() as u32
    }

    /// Drives all pending or active expander discovery passes without blocking.
    pub(super) fn drive_discovery(&mut self, now_ms: u64) {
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

    pub(super) fn on_discovery_smp_response(&mut self, port_id: PortId, tag: IostTag, now_ms: u64) {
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

    pub(super) fn on_discovery_smp_failed(&mut self, port_id: PortId, tag: IostTag, now_ms: u64) {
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
            last_error: None,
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
            for handle in (MAX_PHYS as u16)..(MAX_PHYS + MAX_TARGETS) as u16 {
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
    ///
    /// [`StatusCode::LinkDown`]: pm8011_proto::queue::StatusCode::LinkDown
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
    pub(super) fn on_remote_reset(&mut self, port_id: PortId, target: ItctTag, now_ms: u64) {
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
}
