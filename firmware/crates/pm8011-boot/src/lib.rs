//! The boot code of the PM8011 boards: start-up, exceptions, console, timers, the two-wire buses and the DDR2.
//!
//! The feature `ila-payload` selects the build that the stock ILA starts from the DDR2. The modules that would take the
//! DDR2 or the other cores away from under it, `ddr` and `smp`, do not exist there. The library has neither of the two
//! entries itself, so another program, `pm8011-hba`, links with it whatever the features are.
//!
//! The modules without `cfg` are pure logic with tests on the host. The others touch the hardware and exist only for
//! the target; they decide as little as they can and leave the decisions to the pure ones. The sequence itself is in
//! the binary.
//!
//! What the hardware does is known only from the static analysis: `re/registers/` and the code of the ILA, the stock
//! boot block. An address such as `0xbfc0ad6c` is the function of the ILA that a statement comes from.

#![no_std]
#![cfg_attr(target_arch = "mips", feature(asm_experimental_arch))]

#[cfg(target_arch = "mips")]
pub mod arch;
pub mod board;
pub mod boot_cfg;
pub mod cache;
pub mod cause;
pub mod checksum;
#[cfg(target_arch = "mips")]
pub mod console;
#[cfg(all(target_arch = "mips", not(feature = "ila-payload")))]
pub mod ddr;
pub mod ddr_phy;
pub mod dmc;
pub mod dqs;
#[cfg(target_arch = "mips")]
pub mod exception;
#[cfg(target_arch = "mips")]
pub mod flash;
pub mod handoff;
pub mod hexdump;
pub mod line;
#[cfg(target_arch = "mips")]
pub mod mbic;
pub mod overrides;
pub mod post;
#[cfg(all(target_arch = "mips", not(feature = "ila-payload")))]
pub mod smp;
pub mod spd;
pub mod stopwatch;
pub mod text;
#[cfg(target_arch = "mips")]
pub mod time;
pub mod transfer;
#[cfg(target_arch = "mips")]
pub mod twi;
#[cfg(target_arch = "mips")]
pub mod uart;
#[cfg(any(target_arch = "mips", test))]
mod windows;
