//! A polled UART. Every wait is bounded: a dead transmitter loses its text and does not stop the boot.
//!
//! The sequence is that of the ILA (`re/registers/pm8011-memory-uart-boot.md`, 5.2 and 5.3).

use pm8011_pac::periph;
use pm8011_pac::uart::{
    FCR_ENABLE_AND_CLEAR, FCR_THRESHOLD, LCR_8N1, LCR_DLAB, LSR_BI, LSR_DR, LSR_FE, LSR_PE, LSR_TEMT, LSR_THRE, Port,
    RegisterBlock,
};

use crate::time;

/// The longest wait for the transmitter: a FIFO of 64 bytes takes 11 ms at 57600 baud.
const TRANSMIT_TIMEOUT_US: u32 = 20_000;

/// A UART used by polling.
pub struct Uart {
    registers: &'static RegisterBlock,
    stuck: bool,
}

impl Uart {
    /// Returns the UART as it is, already set up.
    pub fn attach(port: Port) -> Self {
        Self { registers: periph::uart(port), stuck: false }
    }

    /// Sets the UART up for 8N1 with the divisor, FIFOs on, interrupts off.
    pub fn init(port: Port, divisor: u16) -> Self {
        let mut uart = Self::attach(port);
        let registers = uart.registers;
        // Lets the previous code finish. The outcome does not matter: the FIFO is cleared anyway.
        let _idle = uart.wait_for(LSR_TEMT);
        registers.lcr.write(LCR_DLAB | LCR_8N1);
        registers.iir_fcr.write(FCR_ENABLE_AND_CLEAR);
        registers.iir_fcr.write(FCR_THRESHOLD);
        registers.rbr_thr_dll.write(u32::from(divisor & 0xff));
        registers.ier_dlm.write(u32::from(divisor >> 8));
        registers.lcr.modify(|lcr| lcr & !LCR_DLAB);
        registers.ier_dlm.write(0);
        uart.stuck = !uart.wait_for(LSR_THRE);
        uart
    }

    /// Returns whether the transmitter stopped accepting bytes; nothing more is sent then.
    pub fn is_stuck(&self) -> bool {
        self.stuck
    }

    /// Sends a byte.
    pub fn write_byte(&mut self, byte: u8) {
        if self.stuck {
            return;
        }
        if self.wait_for(LSR_THRE) {
            self.registers.rbr_thr_dll.write(u32::from(byte));
        } else {
            self.stuck = true;
        }
    }

    /// Returns the next received byte, if there is one; a byte with a line error is dropped.
    pub fn read_byte(&mut self) -> Option<u8> {
        let status = self.registers.lsr.read();
        if status & LSR_DR == 0 {
            return None;
        }
        let byte = (self.registers.rbr_thr_dll.read() & 0xff) as u8;
        (status & (LSR_PE | LSR_FE | LSR_BI) == 0).then_some(byte)
    }

    fn wait_for(&self, status: u32) -> bool {
        time::wait_until(TRANSMIT_TIMEOUT_US, || self.registers.lsr.read() & status != 0)
    }
}
