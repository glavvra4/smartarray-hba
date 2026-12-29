//! The boundary between the protocol and the disks: who executes the commands to a PHY or a device.

use core::fmt;

use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::{Sqe, StatusCode};

use crate::bus::{DmaEngine, DmaError};
use crate::identity::AddressLimit;
use crate::sas::phy::SasHwError;
use crate::sas::wcs::WcsImage;

/// The result of a command, the fields of its completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TransportOutcome {
    /// The status.
    pub status: StatusCode,
    /// The number of bytes that were not transferred; the CRC-32 for `ECHO_DMA` and `LOAD_WCS`.
    pub residual: u32,
    /// The status of the device, the code of the hardware error or what has happened at the PHYs.
    pub detail: u32,
}

impl TransportOutcome {
    /// Returns a result that has nothing but a status.
    pub const fn from_status(status: StatusCode) -> Self {
        Self { status, residual: 0, detail: 0 }
    }
}

impl From<DmaError> for TransportOutcome {
    fn from(error: DmaError) -> Self {
        Self { status: StatusCode::DmaError, residual: 0, detail: error.detail() }
    }
}

/// How the host knows a command: the tags of two queues are independent.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CommandId {
    /// The number of the queue pair.
    pub queue: u8,
    /// The tag in it.
    pub tag: u32,
}

/// A command for a transport.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// The name of the command.
    pub id: CommandId,
    /// The entry; its opcode belongs to a transport and its flags have no unknown bit, every other field is for the
    /// transport to check.
    pub sqe: &'a Sqe,
    /// The addresses of the host the controller can reach.
    pub limit: AddressLimit,
    /// The time of [`crate::bus::HostBus::now_ms`].
    pub now_ms: u64,
    /// The limit of time for the command, 0 for none.
    pub timeout_ms: u32,
}

/// A command that was accepted earlier and has ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Finished {
    /// The name of the command.
    pub id: CommandId,
    /// Its result.
    pub outcome: TransportOutcome,
}

/// Why [`Transport::load_wcs`] has not started the PHYs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LoadError {
    /// The transport takes no microcode.
    Unsupported,
    /// The transport works already.
    Running,
    /// The hardware did not follow.
    Hardware(SasHwError),
}

impl fmt::Display for LoadError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Unsupported => f.write_str("the transport takes no microcode"),
            Self::Running => f.write_str("the transport works already"),
            Self::Hardware(error) => error.fmt(f),
        }
    }
}

impl core::error::Error for LoadError {}

impl From<LoadError> for TransportOutcome {
    fn from(error: LoadError) -> Self {
        Self::from_status(match error {
            LoadError::Unsupported => StatusCode::Unsupported,
            LoadError::Running => StatusCode::Busy,
            LoadError::Hardware(_) => StatusCode::DeviceError,
        })
    }
}

/// Pending asynchronous events accumulated across all PHYs since the last [`Transport::take_phy_events`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyEvents {
    /// PHYs whose link state or attached device changed, one bit per PHY.
    pub phy_change_mask: u16,
    /// PHYs that received a SAS BROADCAST primitive, one bit per PHY.
    pub broadcast_mask: u16,
}

/// The SAS and SATA side of the controller.
///
/// It works on many commands at a time: a command to abort another one, or the reset of a PHY, is of no use when it has
/// to wait for that other command.
pub trait Transport {
    /// Returns what the transport adds to the capabilities of the controller.
    fn capabilities(&self) -> Capabilities;

    /// Returns the PHYs that are switched on, one bit for each.
    fn enabled_phys(&self) -> u32;

    /// Checks that [`Transport::load_wcs`] can be called now.
    ///
    /// # Errors
    ///
    /// [`LoadError::Unsupported`] or [`LoadError::Running`].
    fn check_load(&self) -> Result<(), LoadError> {
        Err(LoadError::Unsupported)
    }

    /// Starts the PHYs with the microcode; the capabilities grow.
    ///
    /// # Errors
    ///
    /// [`LoadError`]. After [`LoadError::Hardware`] it may be called again.
    fn load_wcs(&mut self, _wcs: &WcsImage) -> Result<(), LoadError> {
        self.check_load()
    }

    /// Starts `PHY_INFO`, `PHY_CONTROL`, `STP_EXEC`, `SSP_EXEC`, `SSP_TMF` or `SMP_EXEC`.
    ///
    /// Returns the result of a command that has ended at once, or `None` for one that [`Transport::poll`] will report.
    fn submit(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Option<TransportOutcome>;

    /// Does what is due and returns a command that has ended. No transfer of that command runs any more.
    fn poll(&mut self, now_ms: u64, dma: &mut impl DmaEngine) -> Option<Finished>;

    /// Returns the PHY change and broadcast masks accumulated since the last call and forgets them.
    fn take_phy_events(&mut self) -> PhyEvents;

    /// Drops all commands without a result, and the devices with them: their PHYs start again. `now_ms` is the time of
    /// [`crate::bus::HostBus::now_ms`].
    ///
    /// # Errors
    ///
    /// [`DmaError`] when a transfer of one may still run: the memory of the host is in danger.
    fn reset(&mut self, now_ms: u64) -> Result<(), DmaError>;
}

/// The transport of a firmware without the SAS stack: it has none of the commands.
#[derive(Debug, Clone, Copy, Default)]
pub struct StubTransport;

impl Transport for StubTransport {
    fn capabilities(&self) -> Capabilities {
        Capabilities::from_raw(0)
    }

    fn enabled_phys(&self) -> u32 {
        0
    }

    fn submit(&mut self, _request: &Request<'_>, _dma: &mut impl DmaEngine) -> Option<TransportOutcome> {
        Some(TransportOutcome::from_status(StatusCode::Unsupported))
    }

    fn poll(&mut self, _now_ms: u64, _dma: &mut impl DmaEngine) -> Option<Finished> {
        None
    }

    fn take_phy_events(&mut self) -> PhyEvents {
        PhyEvents::default()
    }

    fn reset(&mut self, _now_ms: u64) -> Result<(), DmaError> {
        Ok(())
    }
}
