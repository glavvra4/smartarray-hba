//! The SAS and SATA stack: the PHYs, the devices on them and their commands.
//!
//! [`transport`] is the logic and [`phy::SasHw`] its boundary with the chip. The other modules are the formats that the
//! chip works with: [`itct`] the devices, [`iost`] the commands, [`sgl`] their data, [`frame`] what is sent and
//! received and [`wcs`] the microcode, which belongs to the vendor of the board and is not part of this repository.
//! Until somebody supplies it, [`deferred`] stands in for the stack. [`boot_config`] is what the board itself sets, and
//! [`dfe`] adapts the receivers for links of 6 Gbit/s.
//!
//! Source: `re/registers/pm8011-sas-phy.md`. How the sequencer behaves is known only from what the stock firmware does
//! with it.

pub mod boot_config;
pub mod deferred;
pub mod dfe;
pub mod expander;
pub mod frame;
pub mod iost;
pub mod itct;
pub mod phy;
pub mod sgl;
pub mod transport;
pub mod wcs;

pub use boot_config::SasBootConfig;
