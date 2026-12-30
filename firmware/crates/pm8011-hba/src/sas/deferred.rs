//! The SAS stack that waits for its microcode: the host may bring it long after the start.

use core::mem;

use pm8011_proto::cfg::Capabilities;
use pm8011_proto::queue::StatusCode;

use super::phy::SasHwError;
use super::wcs::WcsImage;
use crate::bus::{DmaEngine, DmaError};
use crate::transport::{Finished, LoadError, PhyEvents, Request, Transport, TransportOutcome};

/// Everything the SAS stack is made of, except the microcode.
pub trait SasSetup {
    /// The stack.
    type Transport: Transport;

    /// Loads the microcode and sets the hardware up. It may be called again after an error.
    ///
    /// # Errors
    ///
    /// [`SasHwError`] when the hardware does not follow.
    fn set_up(&mut self, wcs: &WcsImage) -> Result<(), SasHwError>;

    /// Returns the stack over the hardware that [`SasSetup::set_up`] has set up, with the PHYs starting.
    fn into_transport(self) -> Self::Transport;
}

/// The SAS stack at any moment of its life.
pub enum DeferredTransport<S: SasSetup> {
    /// The hardware cannot carry the stack, so no microcode is taken.
    Missing,
    /// There is no microcode yet.
    Waiting(S),
    /// The stack works.
    Running(S::Transport),
}

impl<S: SasSetup> Transport for DeferredTransport<S> {
    fn capabilities(&self) -> Capabilities {
        match self {
            Self::Missing => Capabilities::from_raw(0),
            Self::Waiting(_) => Capabilities::LOAD_WCS,
            Self::Running(transport) => Capabilities::LOAD_WCS.union(transport.capabilities()),
        }
    }

    fn enabled_phys(&self) -> u32 {
        match self {
            Self::Missing | Self::Waiting(_) => 0,
            Self::Running(transport) => transport.enabled_phys(),
        }
    }

    fn check_load(&self) -> Result<(), LoadError> {
        match self {
            Self::Missing => Err(LoadError::Unsupported),
            Self::Waiting(_) => Ok(()),
            Self::Running(_) => Err(LoadError::Running),
        }
    }

    #[inline(never)]
    fn load_wcs(&mut self, wcs: &WcsImage) -> Result<(), LoadError> {
        self.check_load()?;
        if let Self::Waiting(setup) = self {
            setup.set_up(wcs).map_err(LoadError::Hardware)?;
        }
        if let Self::Waiting(setup) = mem::replace(self, Self::Missing) {
            *self = Self::Running(setup.into_transport());
        }
        Ok(())
    }

    fn submit(&mut self, request: &Request<'_>, dma: &mut impl DmaEngine) -> Option<TransportOutcome> {
        match self {
            Self::Missing | Self::Waiting(_) => Some(TransportOutcome::from_status(StatusCode::Unsupported)),
            Self::Running(transport) => transport.submit(request, dma),
        }
    }

    fn poll(&mut self, now_ms: u64, dma: &mut impl DmaEngine) -> Option<Finished> {
        match self {
            Self::Missing | Self::Waiting(_) => None,
            Self::Running(transport) => transport.poll(now_ms, dma),
        }
    }

    fn take_phy_events(&mut self) -> PhyEvents {
        match self {
            Self::Missing | Self::Waiting(_) => PhyEvents::default(),
            Self::Running(transport) => transport.take_phy_events(),
        }
    }

    fn reset(&mut self, now_ms: u64) -> Result<(), DmaError> {
        match self {
            Self::Missing | Self::Waiting(_) => Ok(()),
            Self::Running(transport) => transport.reset(now_ms),
        }
    }
}
