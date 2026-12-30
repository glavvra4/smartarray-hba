//! What the transport writes to the log.

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::sas::{LinkRate, PhyProtocol};

use super::SasTransport;
use crate::sas::expander::{LastIoError, is_discover_valid};
use crate::sas::frame::Event;
use crate::sas::iost::{ActiveCommand, CommandKind, IostTag};
use crate::sas::itct::ItctTag;
use crate::sas::phy::{SasHw, SasHwError};
use crate::transport::TransportOutcome;

/// How many times the same error of a device has to come again for one more line of the log.
const REPEATS_PER_LINE: u16 = 32;

impl<H: SasHw> SasTransport<'_, H> {
    pub(super) fn log_hw_error(&mut self, phy: PhyId, error: &SasHwError) {
        let mut line = phy_line(phy);
        error.describe(&mut line);
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    pub(super) fn log_error(&mut self, name: &str, phy: PhyId, detail: u32) {
        let mut line = LineBuf::with("IMQ: ");
        line.put_str(name).put_dec_field(" phy=", u32::from(phy.number())).put_hex_field(" detail=0x", detail);
        self.hw.log_event(&mut line);
    }

    pub(super) fn log_unknown_error(&mut self, phy: PhyId, head: u32, raw_status: u32) {
        let mut line = LineBuf::new();
        line.put_dec_field("IMQ: Unknown phy=", u32::from(phy.number()));
        line.put_hex_field(" w0=0x", head).put_hex_field(" st=0x", raw_status);
        self.hw.log_event(&mut line);
    }

    /// Logs an event that no command and no device has taken. `label` ends with the name of the first field, the PHY.
    #[inline(never)]
    pub(super) fn log_stray(&mut self, label: &str, event: &Event, has_frame: bool) {
        let mut line = LineBuf::new();
        line.put_dec_field(label, u32::from(event.phy.number())).put_hex_field(" det=0x", event.detail);
        line.put_hex_field(" iost=0x", event.iost.map_or(0, |tag| u32::from(tag.raw())));
        line.put_dec_field(" len=", if has_frame { self.frame.bytes().len() as u32 } else { 0 });
        self.hw.log_event(&mut line);
    }

    /// Lets the hardware log what it knows about the first command that has timed out, while nothing has changed its
    /// state yet. The queries of the discovery do not count: an expander that is starting drops them.
    pub(super) fn diagnose_first_timeout(&mut self, tag: IostTag, command: &ActiveCommand) {
        if self.logged_timeout_diag || matches!(command.kind, CommandKind::DiscoverySmp) {
            return;
        }
        self.logged_timeout_diag = true;
        let is_active = |phy: PhyId| self.is_active_on(command.port_id, phy);
        // The lane of the last event of the command tells more than another one of a wide port.
        let mut phy = None;
        if command.ignored_count != 0 {
            let last = PhyId::ALL[((command.last_ignored_head >> 8) & 0x7) as usize];
            if is_active(last) {
                phy = Some(last);
            }
        }
        if phy.is_none() {
            for candidate in PhyId::ALL {
                if is_active(candidate) {
                    phy = Some(candidate);
                    break;
                }
            }
        }
        self.hw.diagnose_timeout(command.port_id, phy, command.itct, tag);
    }

    /// Records an event that does not end its command, in case the command later times out. Only the first one of a
    /// command goes to the log.
    pub(super) fn note_ignored(&mut self, event: &Event, words: [u32; 4], has_frame: bool) {
        let Some(command) = event.iost.and_then(|tag| self.memory.iost.get_mut(tag)) else { return };
        let [head, tags, status, header] = words;
        let frame_len = if has_frame { self.frame.bytes().len() as u16 } else { 0 };
        let is_first = command.ignored_count == 0;
        command.last_ignored_head = head;
        command.last_ignored_status = status;
        command.last_ignored_frame_len = frame_len;
        command.ignored_count = command.ignored_count.saturating_add(1);
        if is_first {
            let mut line = LineBuf::new();
            line.put_dec_field("IMQ ign h=", u32::from(command.itct.index()));
            line.put_hex_field(" w=", head).put_hex_field("/", tags);
            line.put_hex_field("/", status).put_hex_field("/", header);
            line.put_dec_field(" fl=", u32::from(frame_len));
            self.hw.log_event(&mut line);
        }
    }

    pub(super) fn log_io_timeout(&mut self, command: &ActiveCommand) {
        let mut line = LineBuf::new();
        line.put_dec_field("IO tmo h=", u32::from(command.itct.index()));
        line.put_hex_field(" ign=0x", command.last_ignored_status);
        line.put_dec_field(" n=", u32::from(command.ignored_count));
        line.put_dec_field(" fl=", u32::from(command.last_ignored_frame_len));
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    pub(super) fn log_recovery(&mut self, phy: PhyId, step: &str) {
        let mut line = LineBuf::new();
        line.put_dec_field("NCQ recovery phy=", u32::from(phy.number())).put_byte(b' ').put_str(step);
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    pub(super) fn log_phy(&mut self, phy: PhyId, text: &str) {
        self.hw.log_event(phy_line(phy).put_str(text));
    }

    pub(super) fn log_identify_reject(&mut self, phy: PhyId) {
        let bytes = self.frame.bytes();
        let mut line = phy_line(phy);
        line.put_dec_field("ID rej len=", bytes.len() as u32).put_str(" b=");
        for &byte in bytes.iter().take(4) {
            line.put_hex_u8(byte);
        }
        self.hw.log_event(&mut line);
    }

    #[inline(never)]
    pub(super) fn log_exp(&mut self, port_id: PortId, text: &str) {
        self.hw.log_event(exp_line(port_id).put_str(text));
    }

    /// Logs the error of a command with the `SK/ASC/ASCQ` of its device. The same error of a device again goes to the
    /// log only every [`REPEATS_PER_LINE`] times: a disk that is not ready would push everything else out.
    #[inline(never)]
    pub(super) fn log_io_err(&mut self, itct: ItctTag, outcome: TransportOutcome, sense: Option<[u8; 3]>) {
        let TransportOutcome { status, detail, .. } = outcome;
        let error = LastIoError { status, detail, sense, suppressed: 0 };
        let mut is_repeat = false;
        if let Some(target) = self.memory.targets.get_mut(itct.index()).filter(|target| target.tag == itct) {
            match &mut target.last_error {
                Some(last) if last.is_same(&error) => {
                    last.suppressed += 1;
                    if last.suppressed < REPEATS_PER_LINE {
                        return;
                    }
                    last.suppressed = 0;
                    is_repeat = true;
                }
                last => *last = Some(error),
            }
        }
        let mut line = LineBuf::new();
        line.put_dec_field("IO err h=", u32::from(itct.index()));
        line.put_dec_field(" sc=", status as u32).put_hex_field("/0x", detail);
        if let Some([key, asc, ascq]) = sense {
            line.put_str(" sk=").put_hex_u8(key).put_byte(b'/').put_hex_u8(asc).put_byte(b'/').put_hex_u8(ascq);
        }
        if is_repeat {
            line.put_dec_field(" x", u32::from(REPEATS_PER_LINE));
        }
        self.hw.log_event(&mut line);
    }

    /// Forgets the last error of a device whose command has succeeded: the next one is news.
    pub(super) fn clear_io_err(&mut self, itct: ItctTag) {
        if let Some(target) = self.memory.targets.get_mut(itct.index()).filter(|target| target.tag == itct) {
            target.last_error = None;
        }
    }

    /// Logs a `DISCOVER` response without a usable device, unless the PHY is just empty.
    pub(super) fn log_discover_reject(&mut self, port_id: PortId, phy_id: u8) {
        let bytes = self.frame.bytes();
        let mut line = discover_line(port_id, phy_id);
        if is_discover_valid(bytes) {
            let dev_type = (bytes[12] >> 4) & 0x07;
            if dev_type == 0 {
                return;
            }
            line.put_dec_field(" rej dt=", u32::from(dev_type));
            line.put_dec_field(" r=", u32::from(bytes[13] & 0x0f));
            line.put_str(" tp=0x").put_hex_u8(bytes[15]);
            line.put_dec_field(" rt=", u32::from(bytes.get(44).map_or(0, |byte| byte & 0x0f)));
        } else {
            line.put_dec_field(" fail len=", bytes.len() as u32);
            line.put_str(" st=0x").put_hex_u8(bytes.get(2).copied().unwrap_or(0xff));
        }
        self.hw.log_event(&mut line);
    }
}

/// Returns the start of a line of the log about a PHY.
#[inline(never)]
pub(super) fn phy_line(phy: PhyId) -> LineBuf {
    let mut line = LineBuf::new();
    line.put_dec_field("PHY ", u32::from(phy.number())).put_str(": ");
    line
}

/// Returns the start of a line of the log about expander discovery on a port.
#[inline(never)]
pub(super) fn exp_line(port_id: PortId) -> LineBuf {
    let mut line = LineBuf::new();
    line.put_dec_field("EXP P", u32::from(port_id.number())).put_str(": ");
    line
}

/// Returns the start of a line of the log about the `DISCOVER` of an expander PHY.
#[inline(never)]
pub(super) fn discover_line(port_id: PortId, phy_id: u8) -> LineBuf {
    let mut line = exp_line(port_id);
    line.put_dec_field("DISC p=", u32::from(phy_id));
    line
}

/// Returns the name of the kind of a device for the log.
pub(super) const fn protocol_name(protocol: PhyProtocol) -> &'static str {
    match protocol {
        PhyProtocol::None => "?",
        PhyProtocol::Sata => "SATA",
        PhyProtocol::SasSsp => "SAS",
        PhyProtocol::SasExpander => "EXP",
    }
}

/// Returns the name of a rate for the log.
pub(super) const fn rate_name(rate: LinkRate) -> &'static str {
    match rate {
        LinkRate::Unknown => "?",
        LinkRate::Gen1 => "1.5G",
        LinkRate::Gen2 => "3G",
        LinkRate::Gen3 => "6G",
    }
}
