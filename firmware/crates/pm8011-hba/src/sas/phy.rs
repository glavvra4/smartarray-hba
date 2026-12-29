//! The PHYs: what is on each, and the boundary between the stack and the SAS block of the chip.

use core::fmt;

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::PhyId;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{FIS_SIZE, LinkRate, LinkState, NO_HANDLE, PhyControlCmd, PhyInfoEntry, PhyProtocol};

use super::frame::{NCQ_LOG_SIZE, ReceivedFrame, Slot};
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
            Self::Timeout(what) => line.put_str("no end in time: ").put_str(what),
            Self::NoSlot => line.put_str("no free slot for a frame"),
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

    /// Returns the rate of a link that is ready, and lets frames through it.
    fn accept_link(&mut self, phy: PhyId) -> Option<LinkRate>;

    /// Returns the error counters.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when they were not latched.
    fn counters(&mut self, phy: PhyId) -> Result<PhyCounters, SasHwError>;

    /// Zeroes the error counters.
    fn clear_counters(&mut self, phy: PhyId);

    /// Writes the entry of a new device and ties it to its PHY.
    fn attach(&mut self, phy: PhyId, tag: ItctTag, entry: &ItctEntry);

    /// Clears the entry of a device that is gone.
    fn detach(&mut self, phy: PhyId, tag: ItctTag);

    /// Marks a device whose queued commands have failed, or clears the mark and its active tags.
    fn set_recovery(&mut self, tag: ItctTag, is_on: bool);

    /// Ends the connection that a PHY has open.
    fn release_connection(&mut self, phy: PhyId);

    /// Writes the entry of a new command and drops the old copy of the hardware.
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`]: the entry must not be used.
    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError>;

    /// Takes the entry of a command back from the hardware and returns the number of bytes that were transferred.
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

    /// Gives a frame to the sequencer of a PHY.
    ///
    /// # Errors
    ///
    /// [`SasHwError::NoSlot`]: nothing was sent.
    fn send(&mut self, phy: PhyId, frame: &Slot) -> Result<(), SasHwError>;

    /// Returns the next event, see [`super::frame::Event`].
    fn next_event(&mut self) -> Option<[u32; 4]>;

    /// Copies the frame of a header and gives its memory back; `false` for an address that has no frame.
    fn take_frame(&mut self, header: u32, frame: &mut ReceivedFrame) -> bool;

    /// Returns the physical address in the DDR2 where the log of the errors of NCQ of a PHY goes.
    fn log_address(&self, phy: PhyId) -> u32;

    /// Copies the log that a device has written.
    fn read_log(&mut self, phy: PhyId, log: &mut [u8; NCQ_LOG_SIZE]);

    /// Reads the slot of a data descriptor that an event names, `None` for an element of no queue of such slots.
    fn stuck_slot(&mut self, element: u32) -> Option<StuckSlot>;

    /// Gives the slot of a data descriptor back to the queue of a memory, numbered as in [`StuckSlot::space`].
    fn free_stuck_slot(&mut self, element: u32, space: u8);

    /// Returns the memory of the data of a command from its entry, numbered as in [`StuckSlot::space`].
    fn data_space(&mut self, index: u16) -> u8;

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

/// What a device is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceKind {
    /// A SATA device with its first FIS.
    Sata([u8; FIS_SIZE]),
    /// A SAS device with its address.
    Sas(u64),
    /// An expander with its address.
    Expander(u64),
}

/// The device on a PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Device {
    /// Its entry in the ITCT.
    pub tag: ItctTag,
    /// What it is.
    pub kind: DeviceKind,
    /// The error of NCQ whose log the firmware reads now.
    pub recovery: Option<Recovery>,
    /// The device has reported an error of NCQ, and the host has not read the log yet.
    pub ncq_error_pending: bool,
}

/// What is known of an error of NCQ before the log of the device names the command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Recovery {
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
    /// A device works.
    Attached(LinkRate, Device),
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
        }
    }

    /// Returns the device.
    pub const fn device(&self) -> Option<&Device> {
        match &self.state {
            PhyState::Attached(_, device) => Some(device),
            PhyState::Disabled | PhyState::Down | PhyState::Up(_) => None,
        }
    }

    /// Returns the device to change it.
    pub const fn device_mut(&mut self) -> Option<&mut Device> {
        match &mut self.state {
            PhyState::Attached(_, device) => Some(device),
            PhyState::Disabled | PhyState::Down | PhyState::Up(_) => None,
        }
    }

    /// Returns the entry of `PHY_INFO`.
    pub fn info(&self, phy: PhyId, is_present: bool, counters: PhyCounters) -> PhyInfoEntry {
        let (state, rate) = match self.state {
            PhyState::Disabled => (LinkState::Disabled, LinkRate::Unknown),
            PhyState::Down => (LinkState::Down, LinkRate::Unknown),
            PhyState::Up(rate) | PhyState::Attached(rate, _) => (LinkState::Up, rate),
        };
        let (protocol, address, signature) = match self.device().map(|device| device.kind) {
            None => (PhyProtocol::None, 0, [0; FIS_SIZE]),
            Some(DeviceKind::Sata(signature)) => (PhyProtocol::Sata, 0, signature),
            Some(DeviceKind::Sas(address)) => (PhyProtocol::SasSsp, address, [0; FIS_SIZE]),
            Some(DeviceKind::Expander(address)) => (PhyProtocol::SasExpander, address, [0; FIS_SIZE]),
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
            itct_handle: self.device().map_or(NO_HANDLE, |device| device.tag.index()),
            attached_sas_addr: address,
            invalid_dword_count: counters.invalid_dwords,
            running_disparity_count: counters.disparity_errors,
            loss_of_sync_count: counters.sync_losses,
            phy_reset_failed_count: counters.failed_resets,
            sata_sig_fis: signature,
            reserved: [0; 12],
        }
    }
}

impl Default for PhyRuntime {
    fn default() -> Self {
        Self::new()
    }
}
