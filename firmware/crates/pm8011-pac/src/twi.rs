//! The two-wire (I2C) interfaces: port 0 has the SEEPROM; the SPD is on the port that the `boot_cfg` names, by default
//! port 1.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 7.5, and the ILA from `0xbfc04e6c` to `0xbfc05a9c` for the
//! commands and the lines.

use crate::mmio::{ReadOnly, ReadWrite, gap};

/// The registers of one port.
#[repr(C)]
pub struct PortRegisters {
    /// The clock divider, see [`DIVIDER_100_KHZ`].
    pub divider: ReadWrite<u32>,
    /// The command in the low byte and the data byte above it; a command bit starts the transfer of one byte.
    pub command: ReadWrite<u32>,
    /// The status of the command; a set bit is cleared by writing it.
    pub status: ReadWrite<u32>,
    /// The state of the port and the received byte, see [`received_byte`].
    pub state: ReadOnly<u32>,
    _gap010: [u32; gap(0x10, 0x20)],
}

/// The registers at [`crate::addr::TWI`].
#[repr(C)]
pub struct RegisterBlock {
    /// The reset and the enable bit of each port, see [`Port::reset_bit`] and [`Port::enable_bit`].
    pub control: ReadWrite<u32>,
    /// The direct control of the lines, see [`Port::manual_take`].
    pub manual: ReadWrite<u32>,
    _gap008: [u32; gap(0x08, 0x1c)],
    /// The ports.
    pub ports: [PortRegisters; 2],
}

/// The divider of about 100 kHz.
pub const DIVIDER_100_KHZ: u32 = 0x27;
/// The divider of about 400 kHz.
pub const DIVIDER_400_KHZ: u32 = 0x09;

/// Command: send the data byte.
pub const COMMAND_SEND: u32 = 0x01;
/// Command: receive a byte.
pub const COMMAND_RECEIVE: u32 = 0x02;
/// Command: a START condition before the byte.
pub const COMMAND_START: u32 = 0x04;
/// Command: a STOP condition after the byte, or alone.
pub const COMMAND_STOP: u32 = 0x08;
/// Command: acknowledge the received byte, so the device sends another one.
pub const COMMAND_ACK: u32 = 0x10;
/// The lowest bit of the data byte of a command.
pub const COMMAND_DATA_SHIFT: u32 = 8;

/// The value that clears `status` at the initialization.
pub const STATUS_CLEAR: u32 = 0x1f0f;
/// Status: a byte was received.
pub const STATUS_DONE: u32 = 0x2;
/// Status: a bus error or a lost arbitration.
pub const STATUS_BUS_ERROR: u32 = 0x4;
/// Status: the bus is not free, as long as the bits come back after they were cleared.
pub const STATUS_BUS_ACTIVE: u32 = 0x7_0000;
/// State: the port is sending.
pub const STATE_BUSY: u32 = 0x1;
/// State: the device acknowledged the byte that was sent.
pub const STATE_ACK: u32 = 0x4;
/// State: both lines are high, so the bus is idle.
pub const STATE_LINES: u32 = 0x1800;
/// State: the value of the bits of [`STATE_LINES`] when a device holds the data line low.
pub const STATE_DATA_HELD: u32 = 0x1000;

/// Returns the received byte in a value of [`PortRegisters::state`].
pub const fn received_byte(state: u32) -> u8 {
    (state >> 16) as u8
}

/// A port of the interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// The port of the SEEPROM.
    Twi0,
    /// The port of the memory module and the Flashlight controller.
    Twi1,
}

impl Port {
    /// Returns the index of the port in [`RegisterBlock::ports`].
    pub const fn index(self) -> usize {
        match self {
            Self::Twi0 => 0,
            Self::Twi1 => 1,
        }
    }

    /// Returns the bit of `control` that holds the port in reset.
    pub const fn reset_bit(self) -> u32 {
        1 << self.index()
    }

    /// Returns the bit of `control` that enables the port.
    pub const fn enable_bit(self) -> u32 {
        0x100 << self.index()
    }

    /// Returns the bits of `manual` that take the lines from the port.
    pub const fn manual_take(self) -> u32 {
        0x1011_1100 << self.index()
    }

    /// Returns the bit of `manual`, one of [`Port::manual_take`], that the ILA clears before the clock pulses.
    pub const fn manual_release(self) -> u32 {
        0x10_0000 << self.index()
    }

    /// Returns the bit of `manual` that is the level of the clock line.
    pub const fn manual_clock(self) -> u32 {
        0x1_0000 << self.index()
    }
}

#[cfg(test)]
mod tests {
    use super::{Port, PortRegisters, RegisterBlock, received_byte};

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! { PortRegisters, size 0x20, divider: 0x00, command: 0x04, status: 0x08, state: 0x0c }
        assert_layout! { RegisterBlock, size 0x5c, control: 0x00, manual: 0x04, ports: 0x1c }
    }

    #[test]
    fn each_port_has_its_own_control_bits() {
        assert_eq!((Port::Twi0.reset_bit(), Port::Twi0.enable_bit()), (0x001, 0x100));
        assert_eq!((Port::Twi1.reset_bit(), Port::Twi1.enable_bit()), (0x002, 0x200));
    }

    #[test]
    fn the_line_control_of_port_1_is_one_bit_above_port_0() {
        let bits = |port: Port| [port.manual_take(), port.manual_release(), port.manual_clock()];
        assert_eq!(bits(Port::Twi0), [0x1011_1100, 0x0010_0000, 0x0001_0000]);
        assert_eq!(bits(Port::Twi1), [0x2022_2200, 0x0020_0000, 0x0002_0000]);
    }

    #[test]
    fn the_received_byte_is_above_the_state_bits() {
        assert_eq!(received_byte(0x12a5_1804), 0xa5);
    }
}
