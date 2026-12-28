//! The general-purpose pins, the PHY events that arrive through them and the interrupt clear of the UARTs.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 5.4 and 7.6; the PHY events are from `pm8011-sas-phy.md`, 3.3.

use crate::mmio::{ReadOnly, ReadWrite, WriteOnly, gap};

/// The registers at [`crate::addr::GPIO`].
#[repr(C)]
pub struct RegisterBlock {
    _gap000: [u32; gap(0x00, 0x0c)],
    /// The modes of the pins, 2 bits each.
    pub mode: [ReadWrite<u32>; 3],
    /// A set bit drives its pin high.
    pub set: [WriteOnly<u32>; 3],
    /// A set bit drives its pin low.
    pub clear: [WriteOnly<u32>; 3],
    _gap030: [u32; gap(0x30, 0x3c)],
    /// The levels of the pins.
    pub input: [ReadOnly<u32>; 3],
    _gap048: [u32; gap(0x48, 0x94)],
    /// The events of the PHYs, bits `16 + phy`.
    pub phy_event: ReadWrite<u32>,
    _gap098: [u32; gap(0x98, 0x9c)],
    /// The edges that make an event, bits `16 + phy`.
    pub phy_edge: ReadWrite<u32>,
    /// The mask of the events, bits `16 + phy`.
    pub phy_mask: ReadWrite<u32>,
    _gap0a4: [u32; gap(0xa4, 0x260)],
    /// Clears the interrupt of a UART, bits `30 + port`.
    pub uart_irq_clear: WriteOnly<u32>,
}

/// The mask of the modes of pins 0 to 7 in the first word of `mode`.
pub const LED_MODE_MASK: u32 = 0xffff;
/// The mode the ILA gives to pins 0 to 7, the POST LEDs.
pub const LED_MODE_OUTPUT: u32 = 0x5555;

#[cfg(test)]
mod tests {
    use super::RegisterBlock;

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            RegisterBlock, size 0x264,
            mode: 0x00c, set: 0x018, clear: 0x024, input: 0x03c, phy_event: 0x094, phy_edge: 0x09c, phy_mask: 0x0a0,
            uart_irq_clear: 0x260,
        }
    }
}
