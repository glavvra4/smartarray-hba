//! The PHYs: what is on each, and the boundary between the stack and the SAS block of the chip.

use core::fmt;

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::{PhyId, PortId};
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{FIS_SIZE, LinkRate, LinkState, NO_HANDLE, NO_PORT, PhyControlCmd, PhyInfoEntry, PhyProtocol};

use super::frame::{NCQ_LOG_SIZE, ReceivedFrame, RxFrameKind, Slot};
use super::iost::{IostEntry, IostTag};
use super::itct::{ItctEntry, ItctTag};
use super::sgl::SglList;
use crate::bus::DmaError;
use crate::transport::TransportOutcome;

/// The rates of a PHY until the host chooses others. 6 Gbit/s needs the adaptation of the receiver, which this firmware
/// does not have.
pub const DEFAULT_RATES: u8 = PhyControlCmd::RATE_GEN1 | PhyControlCmd::RATE_GEN2;

/// Why the SAS block did not do what it was asked for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SasHwError {
    /// A register did not change in time; the text says what was waited for.
    Timeout(&'static str),
    /// All slots for frames are in use.
    NoSlot,
}

impl SasHwError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        match self {
            Self::Timeout(what) => line.put_str("tmo: ").put_str(what),
            Self::NoSlot => line.put_str("no slot"),
        };
    }
}

impl fmt::Display for SasHwError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for SasHwError {}

impl From<SasHwError> for TransportOutcome {
    fn from(error: SasHwError) -> Self {
        match error {
            SasHwError::Timeout(_) => DmaError::Timeout.into(),
            SasHwError::NoSlot => Self::from_status(StatusCode::Busy),
        }
    }
}

/// What has happened to a link since the last look.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkEvents {
    /// The link was lost.
    pub is_lost: bool,
    /// There is a signal on the line.
    pub has_signal: bool,
    /// A SAS BROADCAST primitive was received on the link.
    pub has_broadcast: bool,
}

/// The error counters of a PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyCounters {
    /// The invalid dwords.
    pub invalid_dwords: u32,
    /// The errors of the running disparity.
    pub disparity_errors: u32,
    /// The losses of the synchronization of dwords.
    pub sync_losses: u32,
    /// The failed resets.
    pub failed_resets: u32,
}

/// The SAS block: what the stack asks of the hardware. No method waits without a limit.
pub trait SasHw {
    /// Starts a PHY with the rates of [`pm8011_proto::sas::PhyControlCmd::rate_mask`]; the link comes up later.
    fn start_phy(&mut self, phy: PhyId, rates: u8);

    /// Restarts OOB negotiation on a PHY after `EVENT_SIGNAL` without asserting `PHY_RESET` (`aap2.mem`
    /// `0x80346774..0x803467c4`).
    fn restart_oob(&mut self, phy: PhyId, rates: u8);

    /// Holds a PHY in reset and waits until no transfer of it runs.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`]: the memory of the host is still in danger.
    fn stop_phy(&mut self, phy: PhyId) -> Result<(), SasHwError>;

    /// Returns whether the transfers of a PHY that [`SasHw::stop_phy`] has left in reset have ended. It does not wait.
    fn poll_stop_phy(&mut self, phy: PhyId) -> bool;

    /// Returns whether the PHY has no BDMA transfers currently in flight (`bdma_state & BDMA_IN_FLIGHT == 0`).
    fn is_bdma_idle(&mut self, phy: PhyId) -> bool;

    /// Lets a PHY start no transfer and waits a short time for those that run; `false` when they have not ended.
    ///
    /// [`SasHw::resume_phy_bdma`] has to follow in both cases.
    fn pause_phy_bdma(&mut self, phy: PhyId) -> bool;

    /// Lets a PHY start transfers again.
    fn resume_phy_bdma(&mut self, phy: PhyId);

    /// Sends HARD_RESET to the SAS device on a PHY; for SATA the start of the PHY is the reset.
    fn send_hard_reset(&mut self, phy: PhyId);

    /// Returns the events of a link and clears them.
    fn take_link_events(&mut self, phy: PhyId) -> LinkEvents;

    /// Returns the rate of a link that is ready, `None` without one. It only reads: the PHY stays in `PHY_RESET`.
    fn poll_link_rate(&mut self, phy: PhyId) -> Option<LinkRate>;

    /// Ends `PHY_RESET` of a PHY whose device has named itself, and starts to watch its link.
    ///
    /// It comes after [`SasHw::bind_phy_port`], in the order of the stock firmware (`aap2.mem`
    /// `0x80349070..0x80349090`): the hardware must know the port before frames go through the link. Events of the link
    /// from before are cleared.
    fn accept_link(&mut self, phy: PhyId);

    /// Enables expander-specific SSPA status1/mask1 events on Rev C (`aap2.mem` `0x8034709c..0x803470a0`). It comes
    /// after [`SasHw::accept_link`].
    fn enable_expander_events(&mut self, phy: PhyId);

    /// Returns the error counters.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when they were not latched.
    fn counters(&mut self, phy: PhyId) -> Result<PhyCounters, SasHwError>;

    /// Zeroes the error counters.
    fn clear_counters(&mut self, phy: PhyId);

    /// Writes an ITCT entry in GSM without touching `P+0x3064` or `hsst.phy_port[]`.
    fn install_itct(&mut self, tag: ItctTag, entry: &ItctEntry);

    /// Zeroes an ITCT entry in GSM without touching `P+0x3064` or `hsst.phy_port[]`.
    fn remove_itct(&mut self, tag: ItctTag);

    /// Binds a PHY to a hardware port (`hsst.phy_port[phy] = 1 << port`) and writes `P+0x3064` (`sata_itct`): the
    /// tag of a SATA or SAS device attached directly, 0 for an expander.
    fn bind_phy_port(&mut self, phy: PhyId, port: PortId, sata_itct: Option<ItctTag>);

    /// Unbinds a PHY from its hardware port: releases connection, clears `hsst.phy_port[phy]` and `P+0x3064`.
    fn unbind_phy_port(&mut self, phy: PhyId);

    /// Drains unsent frame slots from the send queue `0x50 + port` when tearing down the last PHY of a port.
    fn drain_port_queue(&mut self, port: PortId);

    /// Marks a device whose queued commands have failed, or clears the mark and its active tags.
    fn set_recovery(&mut self, tag: ItctTag, is_on: bool);

    /// Ends the connection that a PHY has open.
    fn release_connection(&mut self, phy: PhyId);

    /// Writes the entry of a new command to the memory of the hardware and zeroes the half that the hardware does not
    /// read. The hardware has no copy of the entry: [`SasHw::take_iost`] has dropped it.
    ///
    /// # Errors
    ///
    /// [`SasHwError::NoSlot`]: the table has no entry with this number.
    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError>;

    /// Takes the entry of a command back from the hardware and returns the number of bytes that were transferred.
    ///
    /// The order is that of the stock firmware (`aap2.mem` `0x9c85bf3c..0x9c85bf78`): the entry becomes invalid in the
    /// memory first, and then the hardware drops its copy.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when the hardware did not give it back.
    fn take_iost(&mut self, index: u16) -> Result<u32, SasHwError>;

    /// Copies a list to its place in the DDR2 and returns the reference for the IOST.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when the DMA engine did not take the reference.
    fn write_list(&mut self, slot: u16, list: &SglList<'_>) -> Result<u16, SasHwError>;

    /// Copies an indirect SMP request body (`req[4..]`) into the aligned DDR SMP buffer, flushes D-cache, and returns
    /// its DDR physical address for `IOST[0x10]`.
    fn write_smp_body(&mut self, body: &[u8]) -> u32;

    /// Gives a frame to the sequencer send queue of a hardware port (`0x50 + port`).
    ///
    /// # Errors
    ///
    /// [`SasHwError::NoSlot`]: nothing was sent.
    fn send(&mut self, port: PortId, frame: &Slot) -> Result<(), SasHwError>;

    /// Returns the next event, see [`super::frame::Event`].
    fn next_event(&mut self) -> Option<[u32; 4]>;

    /// Copies the frame of a header and gives its memory back; `false` for an address that has no frame.
    ///
    /// `kind` tells [`super::frame::FrameHeader::parse`] whether the frame is an unsolicited frame (where `hdr[0]`
    /// bit 16 selects inline IDENTIFY), an SMP response (`hdr+0x2c` + `0x7f` body), or a command response (SSP/STP).
    fn take_frame(&mut self, header: u32, kind: RxFrameKind, frame: &mut ReceivedFrame) -> bool;

    /// Returns the physical address in the DDR2 for NCQ error log buffer `slot` (`0..8`).
    fn log_address(&self, slot: u8) -> u32;

    /// Copies the NCQ error log written by a device into buffer `slot` (`0..8`).
    fn read_log(&mut self, slot: u8, log: &mut [u8; NCQ_LOG_SIZE]);

    /// Reads the slot of a data descriptor that an event names, `None` for an element of no queue of such slots.
    fn stuck_slot(&mut self, element: u32) -> Option<StuckSlot>;

    /// Gives the slot of a data descriptor back to the queue of a memory, numbered as in [`StuckSlot::space`].
    fn free_stuck_slot(&mut self, element: u32, space: u8);

    /// Returns the memory of the data of a command from its entry, numbered as in [`StuckSlot::space`].
    fn data_space(&mut self, index: u16) -> u8;

    /// Logs what the hardware knows of a command whose time is over: its entry, that of its device and the state of the
    /// PHY that may have its connection. The command still belongs to the hardware. A block without a log does nothing.
    fn diagnose_timeout(&mut self, _port: PortId, _phy: Option<PhyId>, _itct: ItctTag, _iost: IostTag) {}

    /// Writes a line to the log that the host reads. A block without a log drops it.
    fn log_event(&mut self, _line: &mut LineBuf) {}
}

/// The slot of a data descriptor that the sequencer has not given back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StuckSlot {
    /// The memory of the queue that the slot belongs to: 0 the DDR2, 1 the host, 2 the GSM.
    pub space: u8,
    /// The command whose data it moves.
    pub iost: IostTag,
}

/// A hardware SAS/SATA port (`0..7`): either one direct-attach PHY or a wide port of multiple SAS PHYs sharing a
/// single root `ItctTag`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortRuntime {
    /// Bitmask of active HBA PHYs belonging to this port (bit `phy.number()`).
    pub phy_mask: u8,
    /// Remote 64-bit SAS address (0 for direct-attach SATA).
    pub remote_sas_addr: u64,
    /// Protocol of the root device attached to this port.
    pub protocol: PhyProtocol,
    /// ITCT handle of the root device (shared across all PHYs of a wide port).
    pub root_itct: ItctTag,
    /// Effective link rate of the port.
    pub link_rate: LinkRate,
}

/// What is known of an error of NCQ before the log of the device names the command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Recovery {
    /// The SATA/STP target whose NCQ error log is being read.
    pub target: ItctTag,
    /// The FIS with the error.
    pub fis: [u8; FIS_SIZE],
    /// The command that the event has named and its result without the FIS: what is left when the log does not help.
    pub named: Option<(IostTag, TransportOutcome)>,
}

/// The state of a PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyState {
    /// It is switched off.
    Disabled,
    /// It has no link.
    Down,
    /// The link is ready, the device has not named itself.
    Up(LinkRate),
    /// A device works on the hardware port `PortId`.
    Attached(LinkRate, PortId),
}

/// How the commands of a PHY that stops end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StopReason {
    /// The status of all of them.
    pub status: StatusCode,
    /// The command that has a result of its own.
    pub failed: Option<(IostTag, TransportOutcome)>,
    /// Whether the PHY restarts once its transfers have ended.
    pub restarts: bool,
}

/// A PHY and what the firmware wants of it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PhyRuntime {
    /// The state.
    pub state: PhyState,
    /// The rates it may use.
    pub rates: u8,
    /// When it was started; `None` until the first look at a PHY that was started without a clock.
    pub started_ms: Option<u64>,
    /// When its link came up; it means something only in [`PhyState::Up`].
    pub up_since_ms: u64,
    /// A signal has restarted it since then.
    pub saw_signal: bool,
    /// It has to stop, but its transfers have not ended yet.
    pub stopping: Option<StopReason>,
    /// The first Register D2H FIS of a direct-attach SATA device on this PHY, zeros otherwise.
    pub sata_sig_fis: [u8; FIS_SIZE],
}

impl PhyRuntime {
    /// Returns a PHY that is switched off.
    pub const fn new() -> Self {
        Self {
            state: PhyState::Disabled,
            rates: DEFAULT_RATES,
            started_ms: None,
            up_since_ms: 0,
            saw_signal: false,
            stopping: None,
            sata_sig_fis: [0; FIS_SIZE],
        }
    }

    /// Returns the hardware port this PHY is attached to, if any.
    pub const fn port(&self) -> Option<PortId> {
        match self.state {
            PhyState::Attached(_, port) => Some(port),
            PhyState::Disabled | PhyState::Down | PhyState::Up(_) => None,
        }
    }

    /// Returns the entry of `PHY_INFO`.
    pub fn info(
        &self,
        phy: PhyId,
        is_present: bool,
        counters: PhyCounters,
        port_rt: Option<&PortRuntime>,
    ) -> PhyInfoEntry {
        let (state, rate, port_id) = match self.state {
            PhyState::Disabled => (LinkState::Disabled, LinkRate::Unknown, NO_PORT),
            PhyState::Down => (LinkState::Down, LinkRate::Unknown, NO_PORT),
            PhyState::Up(rate) => (LinkState::Up, rate, NO_PORT),
            PhyState::Attached(rate, port) => (LinkState::Up, rate, port.number()),
        };
        let (protocol, address, signature, itct_handle, port_phy_mask) = match port_rt {
            Some(port) => {
                let sig = if port.protocol == PhyProtocol::Sata { self.sata_sig_fis } else { [0; FIS_SIZE] };
                (port.protocol, port.remote_sas_addr, sig, port.root_itct.index(), port.phy_mask)
            }
            None => (PhyProtocol::None, 0, [0; FIS_SIZE], NO_HANDLE, 0),
        };
        let flags = [
            (is_present, PhyInfoEntry::PRESENT),
            (state != LinkState::Disabled, PhyInfoEntry::ENABLED),
            (protocol == PhyProtocol::Sata, PhyInfoEntry::NCQ_CAPABLE),
        ];
        PhyInfoEntry {
            phy_id: phy.number(),
            link_state: state as u8,
            link_rate: rate as u8,
            protocol: protocol as u8,
            flags: flags.iter().filter(|(is_set, _)| *is_set).fold(0, |all, (_, flag)| all | flag),
            itct_handle,
            attached_sas_addr: address,
            invalid_dword_count: counters.invalid_dwords,
            running_disparity_count: counters.disparity_errors,
            loss_of_sync_count: counters.sync_losses,
            phy_reset_failed_count: counters.failed_resets,
            sata_sig_fis: signature,
            port_id,
            port_phy_mask,
            reserved: [0; 10],
        }
    }
}

impl Default for PhyRuntime {
    fn default() -> Self {
        Self::new()
    }
}
