//! The start of a device: from its first frame to a port that lets its frames through.

use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::sas::{FIS_REG_D2H, FIS_SIZE, LinkRate, NO_HANDLE, PhyProtocol};

use super::log::{phy_line, protocol_name};
use super::{SasTransport, index, port_index};
use crate::sas::expander::{TargetRecord, max_link_rate};
use crate::sas::frame::IdentifiedDevice;
use crate::sas::itct::{ItctDevice, ItctEntry, ItctTag};
use crate::sas::phy::{PhyState, PortRuntime, SasHw};

impl<H: SasHw> SasTransport<'_, H> {
    /// Attaches a device from IDENTIFY or initial D2H FIS, forming or joining a wide port for SAS devices.
    ///
    /// The order is that of the stock firmware (`aap2.mem` `0x80349070..0x80349090`): the entry of the device, the
    /// port of the PHY and only then the end of `PHY_RESET`, so that no frame meets a PHY without a port.
    pub(super) fn attach(&mut self, phy: PhyId, now_ms: u64) {
        if self.phys[index(phy)].state == PhyState::Down {
            // The frame may be faster than the look at the link.
            self.poll_down_phy(phy, now_ms);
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
            if !identified.is_expander {
                self.request_spinup(phy, now_ms);
            } else if joined.is_none() {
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
            last_error: None,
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

    fn allocate_port(&self, preferred: PhyId) -> Option<PortId> {
        let pref_idx = index(preferred);
        if self.ports[pref_idx].is_none() {
            return Some(PortId::ALL[pref_idx]);
        }
        PortId::ALL.into_iter().find(|port| self.ports[port_index(*port)].is_none())
    }

    /// Gives the hardware the entry of a new device and returns its tag. There is none for a PHY without a device or
    /// when all entries are in use.
    pub(super) fn install_device(&mut self, protocol: PhyProtocol, rate: LinkRate, sas_addr: u64) -> Option<ItctTag> {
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
        if protocol != PhyProtocol::Sata {
            self.hw.enable_sas_events(phy);
        }
    }
}
