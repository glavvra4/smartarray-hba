//! The console: what is written goes to both UARTs, as in the ILA, and to the sink of the program when it has one.

// The address of the sink becomes a function again.
#![allow(unsafe_code)]

use core::fmt::{self, Write};
use core::mem;
use core::ptr;
use core::sync::atomic::{AtomicBool, AtomicPtr, Ordering};

use pm8011_pac::uart::Port;

use crate::line::LineBuf;
use crate::text::crlf;
use crate::uart::Uart;

/// Takes the text of the console as it is written, with bare line feeds.
///
/// It runs in the handler of an exception too, so it does not print and does not panic.
pub type LogSink = fn(&[u8]);

/// The [`LogSink`], null when there is none.
static SINK: AtomicPtr<()> = AtomicPtr::new(ptr::null_mut());
/// Whether the sink runs.
static IS_IN_SINK: AtomicBool = AtomicBool::new(false);

/// Sends what every console writes from now on to the sink as well.
pub fn set_sink(sink: LogSink) {
    SINK.store(sink as *mut (), Ordering::Relaxed);
}

/// Returns whether the sink was entered and has not returned: an exception now comes from the sink itself.
pub(crate) fn is_in_sink() -> bool {
    IS_IN_SINK.load(Ordering::Relaxed)
}

/// Gives the text to the sink. The report of a fault inside the sink does not enter it again.
fn copy_to_sink(text: &[u8]) {
    let sink = SINK.load(Ordering::Relaxed);
    if sink.is_null() || IS_IN_SINK.swap(true, Ordering::Relaxed) {
        return;
    }
    // SAFETY: a pointer that is not null comes from `set_sink`, which takes a `LogSink`.
    let sink = unsafe { mem::transmute::<*mut (), LogSink>(sink) };
    sink(text);
    IS_IN_SINK.store(false, Ordering::Relaxed);
}

/// Both UARTs as one text output.
pub struct Console {
    uarts: [Uart; 2],
}

impl Console {
    /// Returns the console over UARTs that are already set up, for a handler that has no other.
    pub fn attach() -> Self {
        Self { uarts: [Uart::attach(Port::Uart0), Uart::attach(Port::Uart1)] }
    }

    /// Sets both UARTs up with the divisor.
    pub fn init(divisor: u16) -> Self {
        Self { uarts: [Uart::init(Port::Uart0, divisor), Uart::init(Port::Uart1, divisor)] }
    }

    /// Writes the line and a line feed. Unlike [`Console::line`], it does not bring the code of `core::fmt` into the
    /// program.
    pub fn write_line(&mut self, line: &mut LineBuf) {
        self.write_bytes(line.finish_line());
    }

    /// Writes the text and a line feed.
    pub fn line(&mut self, text: fmt::Arguments<'_>) {
        // `write_str` below always succeeds, so only a `Display` could fail, and there is nobody to tell.
        let _ = self.write_fmt(text);
        let _ = self.write_str("\n");
    }

    /// Returns whether the transmitters of UART0 and UART1 stopped.
    pub fn stuck(&self) -> [bool; 2] {
        self.uarts.each_ref().map(Uart::is_stuck)
    }

    /// Sends back the bytes that UART0 has received.
    pub fn echo(&mut self) {
        let [uart0, _] = &mut self.uarts;
        while let Some(byte) = uart0.read_byte() {
            uart0.write_byte(byte);
            if byte == b'\r' {
                uart0.write_byte(b'\n');
            }
        }
    }

    fn write_bytes(&mut self, text: &[u8]) {
        let uarts = &mut self.uarts;
        crlf(text, &mut |byte| {
            for uart in &mut *uarts {
                uart.write_byte(byte);
            }
        });
        // After the UARTs: they have the text even when the sink fails.
        copy_to_sink(text);
    }
}

impl Write for Console {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        self.write_bytes(text.as_bytes());
        Ok(())
    }
}
