//! The firmware of the host bus adapter: the controller side of the protocol PM8011-HBA v1 (`docs/protocol.md`).
//!
//! The modules without `cfg` are pure logic with tests on the host. [`engine`] is the state machine and [`command`] the
//! commands; both know the chip only as the traits of [`bus`], the disks only as [`transport`] and the flash only as
//! [`flash_bank`] over [`flash_cfi`]. [`sas`] is the transport with the SAS and SATA stack, over a trait as well.
//! [`log_ring`] is the log that the host reads. `hw` is the implementation for the PM8011 and exists only for the
//! target.
//!
//! What the hardware does is known only from the static analysis in `re/registers/`; nothing here has run on a board.

#![no_std]

pub mod bdma_desc;
pub mod bus;
pub mod command;
pub mod engine;
pub mod flash_bank;
pub mod flash_cfi;
pub mod gsm_queues;
#[cfg(target_arch = "mips")]
pub mod hw;
pub mod identity;
pub mod log_ring;
pub mod pcie_cfg;
pub mod sas;
pub mod transport;

use bus::HostBus;
use command::Staging;
use engine::HbaEngine;
use flash_bank::BankedFlash;
use flash_cfi::NorBus;
use identity::Identity;
use transport::Transport;

/// Runs the controller for good over any hardware, transport and flash.
///
/// `staging` holds the data of the commands to the controller itself; the DMA engine of `bus` has to reach it.
pub fn run_hba_loop<H: HostBus, T: Transport, F: NorBus>(
    bus: H,
    transport: T,
    flash: BankedFlash<F>,
    identity: Identity,
    staging: &mut Staging,
) -> ! {
    let mut engine = HbaEngine::new(bus, transport, flash, identity, staging);
    engine.start();
    loop {
        engine.poll();
    }
}
