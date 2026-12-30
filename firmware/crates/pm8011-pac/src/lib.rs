//! The registers of the PMC-Sierra PM8011 (SRC 8x6G) as its MIPS cores see them.
//!
//! There is no datasheet: every offset comes from the static analysis in `re/registers/`, and the documentation of a
//! block names the section. Register names are working names. A register whose meaning is not established is named
//! after its offset (`setup_0a4`).
//!
//! A block is a `#[repr(C)]` structure over the primitives of [`mmio`]; [`periph`] places the blocks at the addresses
//! of [`addr`] and exists only on the device and in the tests of this crate, which check its addresses but reach no
//! block. The layouts are checked on the host.

#![no_std]

/// Asserts the size of a register block and the offsets of its registers.
#[cfg(test)]
macro_rules! assert_layout {
    ($block:ty, size $size:literal, $($field:ident: $offset:literal),+ $(,)?) => {
        assert_eq!(core::mem::size_of::<$block>(), $size, "size");
        $(assert_eq!(core::mem::offset_of!($block, $field), $offset, "{}", stringify!($field));)+
    };
}

pub mod addr;
pub mod ddr;
pub mod gpio;
pub mod gsm;
pub mod handoff;
pub mod mailbox;
pub mod mbic;
pub mod mmio;
pub mod pcie;
#[cfg(any(target_arch = "mips", test))]
pub mod periph;
pub mod sas;
pub mod spc;
pub mod timer;
pub mod twi;
pub mod uart;
