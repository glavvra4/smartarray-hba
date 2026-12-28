//! The two UARTs: a 16550 with 32-bit registers.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 5; the clock is from the note `fact-pm8011-uart-registers`
//! (constants at `fw 0x179de8..0x179e00`).

use crate::addr;
use crate::mmio::{ReadOnly, ReadWrite};

/// The registers of a UART.
#[repr(C)]
pub struct RegisterBlock {
    /// The received byte on a read, the byte to send on a write; the low byte of the divisor with [`LCR_DLAB`].
    pub rbr_thr_dll: ReadWrite<u32>,
    /// The interrupt enable bits; the high byte of the divisor with [`LCR_DLAB`].
    pub ier_dlm: ReadWrite<u32>,
    /// The interrupt cause on a read, the FIFO control on a write.
    pub iir_fcr: ReadWrite<u32>,
    /// The line control.
    pub lcr: ReadWrite<u32>,
    /// The modem control.
    pub mcr: ReadWrite<u32>,
    /// The line status.
    pub lsr: ReadOnly<u32>,
    /// The modem status.
    pub msr: ReadOnly<u32>,
}

/// LCR: 8 data bits, no parity, 1 stop bit.
pub const LCR_8N1: u32 = 0x03;
/// LCR: the first two registers are the divisor.
pub const LCR_DLAB: u32 = 0x80;
/// FCR: enables the FIFOs and clears both.
pub const FCR_ENABLE_AND_CLEAR: u32 = 0x07;
/// FCR: keeps the FIFOs, clears both and sets the receive threshold of the ILA.
pub const FCR_THRESHOLD: u32 = 0x87;

/// LSR: a received byte waits.
pub const LSR_DR: u32 = 0x01;
/// LSR: a received byte was lost.
pub const LSR_OE: u32 = 0x02;
/// LSR: the parity is wrong.
pub const LSR_PE: u32 = 0x04;
/// LSR: the stop bit is missing.
pub const LSR_FE: u32 = 0x08;
/// LSR: the line was held low.
pub const LSR_BI: u32 = 0x10;
/// LSR: the transmit FIFO accepts bytes.
pub const LSR_THRE: u32 = 0x20;
/// LSR: the transmitter has sent everything.
pub const LSR_TEMT: u32 = 0x40;

/// The input clock at a CPU clock of 500 MHz.
pub const CLOCK_HZ: u32 = 62_500_000;
/// The input clock at a CPU clock of 667 MHz.
pub const CLOCK_HZ_CPU_667: u32 = 68_175_000;

/// The divisor of 57600 baud, the console of the ILA, at [`CLOCK_HZ`].
pub const BAUD_57600_DIV: u16 = 0x44;
/// The divisor of 115200 baud at [`CLOCK_HZ`].
pub const BAUD_115200_DIV: u16 = 0x22;

/// Returns the divisor nearest to `baud`, or `None` when no 16-bit divisor makes the rate.
pub fn divisor_for_baud(clock_hz: u32, baud: u32) -> Option<u16> {
    let unit = baud.checked_mul(16).filter(|unit| *unit != 0)?;
    let divisor = clock_hz.checked_add(unit / 2)? / unit;
    u16::try_from(divisor).ok().filter(|divisor| *divisor != 0)
}

/// A UART of the chip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// The first UART.
    Uart0,
    /// The second UART.
    Uart1,
}

impl Port {
    /// Returns the address of the registers.
    pub const fn address(self) -> u32 {
        match self {
            Self::Uart0 => addr::UART0,
            Self::Uart1 => addr::UART1,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{BAUD_57600_DIV, BAUD_115200_DIV, CLOCK_HZ, CLOCK_HZ_CPU_667, RegisterBlock, divisor_for_baud};

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            RegisterBlock, size 0x1c,
            rbr_thr_dll: 0x00, ier_dlm: 0x04, iir_fcr: 0x08, lcr: 0x0c, mcr: 0x10, lsr: 0x14, msr: 0x18,
        }
    }

    #[test]
    fn the_divisor_is_rounded_to_the_nearest() {
        assert_eq!(divisor_for_baud(CLOCK_HZ, 57_600), Some(BAUD_57600_DIV));
        assert_eq!(divisor_for_baud(CLOCK_HZ, 115_200), Some(BAUD_115200_DIV));
        // The table of the ILA, 5.5.
        assert_eq!(divisor_for_baud(CLOCK_HZ, 9_600), Some(0x197));
        assert_eq!(divisor_for_baud(CLOCK_HZ_CPU_667, 57_600), Some(74));
    }

    #[test]
    fn a_rate_without_a_16_bit_divisor_is_refused() {
        for baud in [0, 1, 200_000_000, u32::MAX] {
            assert_eq!(divisor_for_baud(CLOCK_HZ, baud), None, "{baud}");
        }
    }
}
