//! The high-resolution timer; every core sees it at an address of its own.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 7.1.

use crate::mmio::{ReadOnly, ReadWrite, gap};

/// The registers of the timer.
#[repr(C)]
pub struct RegisterBlock {
    _gap000: [u32; gap(0x00, 0x08)],
    /// The configuration with the prescaler, see [`PRESCALER_10_MHZ`].
    pub config: ReadWrite<u32>,
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// The first compare value.
    pub compare: ReadWrite<u32>,
    _gap014: [u32; gap(0x14, 0x38)],
    /// The counter.
    pub count: ReadOnly<u32>,
    _gap03c: [u32; gap(0x3c, 0x80)],
    /// The events; a write clears them.
    pub status: ReadWrite<u32>,
    _gap084: [u32; gap(0x84, 0x98)],
    /// The enable bits; the stock firmware writes [`ENABLE_ALL`].
    pub enable: ReadWrite<u32>,
}

/// The configuration that divides the 250 MHz input by `0x18 + 1`.
pub const PRESCALER_10_MHZ: u32 = 0x18;
/// The value of `enable` the stock firmware writes.
pub const ENABLE_ALL: u32 = 0x3f;

#[cfg(test)]
mod tests {
    use super::RegisterBlock;

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            RegisterBlock, size 0x9c, config: 0x08, compare: 0x10, count: 0x38, status: 0x80, enable: 0x98,
        }
    }
}
