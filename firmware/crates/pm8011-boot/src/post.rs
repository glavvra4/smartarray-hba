//! The POST codes: a sign of life that needs neither the UART nor the SRAM.
//!
//! A code is shown on the LEDs of GPIO 0 to 7. A fatal one also goes to the PCIe scratchpad, where the host reads it.

use pm8011_pac::pcie::SCRATCHPAD_BOOT_FATAL;

/// The stages of the start and the ways it ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum PostCode {
    /// The LEDs work, the code runs with a stack.
    Gpio = 0x01,
    /// The MBIC windows are set and the exception vectors are in the SRAM.
    Mbic = 0x02,
    /// The two-wire ports are enabled.
    Twi = 0x03,
    /// The UARTs are set up.
    Uart = 0x04,
    /// The DDR2 initialization begins.
    Ddr = 0x05,
    /// The start is over.
    Running = 0x06,
    /// An exception before the vectors were installed.
    EarlyException = 0xe0,
    /// An exception nobody handles.
    Exception = 0xe1,
    /// A Rust panic.
    Panic = 0xe2,
}

impl PostCode {
    /// Returns the word for the PCIe scratchpad, in the format of the ILA.
    pub const fn scratchpad(self) -> u32 {
        SCRATCHPAD_BOOT_FATAL | self as u32
    }
}

/// Makes GPIO 0 to 7 outputs and turns the LEDs off.
#[cfg(target_arch = "mips")]
pub fn init() {
    use pm8011_pac::gpio::{LED_MODE_MASK, LED_MODE_OUTPUT};

    let gpio = pm8011_pac::periph::gpio();
    gpio.clear[0].write(0xff);
    gpio.mode[0].modify(|mode| (mode & !LED_MODE_MASK) | LED_MODE_OUTPUT);
}

/// Shows a code on the LEDs.
#[cfg(target_arch = "mips")]
pub fn show(code: PostCode) {
    let gpio = pm8011_pac::periph::gpio();
    let bits = code as u32;
    gpio.clear[0].write(!bits & 0xff);
    gpio.set[0].write(bits);
}

/// Shows a fatal code and passes it to the host.
#[cfg(target_arch = "mips")]
pub fn report_fatal(code: PostCode) {
    show(code);
    pm8011_pac::periph::pcie_wrapper().scratchpad.write(code.scratchpad());
}

#[cfg(test)]
mod tests {
    use super::PostCode;

    #[test]
    fn a_fatal_code_reaches_the_host_in_the_format_of_the_ila() {
        assert_eq!(PostCode::Panic.scratchpad(), 0x009f_00e2);
    }
}
