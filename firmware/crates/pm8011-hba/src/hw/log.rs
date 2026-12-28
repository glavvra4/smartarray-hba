//! The log ring in the shared SRAM: the console, the running firmware and the handler of the exceptions write to it,
//! the host reads it.

use core::fmt;
use core::sync::atomic::{AtomicU32, Ordering};

use pm8011_boot::arch::mips;
use pm8011_boot::console;
use pm8011_boot::exception::{self, Fatal};
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::periph;
use pm8011_proto::log::{DEFAULT_LOG_OFFSET, LOG_FLAG_EXCEPTION, LOG_FLAG_PANIC};

use crate::log_ring::{self, RING_WORDS, RingMemory};

/// Where the next byte goes. The copy in the ring is for the host, which can also write to it.
static POSITION: AtomicU32 = AtomicU32::new(0);

/// The words of the ring at [`DEFAULT_LOG_OFFSET`] of the GSM and of BAR0.
struct GsmRing;

fn words() -> &'static [ReadWrite<u32>; RING_WORDS] {
    periph::gsm_words::<DEFAULT_LOG_OFFSET, RING_WORDS>()
}

impl RingMemory for GsmRing {
    fn read(&self, index: usize) -> u32 {
        words().get(index).map_or(0, ReadWrite::read)
    }

    fn write(&self, index: usize, value: u32) {
        if let Some(word) = words().get(index) {
            word.write(value);
        }
    }

    fn sync(&self) {
        mips::sync();
    }
}

/// Starts an empty ring and sends the text of the console and the marks of a panic and an exception to it.
///
/// The vectors are installed: an SRAM that does not answer is reported by the console alone.
pub fn init() {
    log_ring::format(&GsmRing);
    console::set_sink(write);
    exception::set_fatal_notifier(mark);
}

fn write(text: &[u8]) {
    let position = log_ring::append(&GsmRing, POSITION.load(Ordering::Relaxed), text);
    POSITION.store(position, Ordering::Relaxed);
}

/// Writes a line to the ring alone: the UART would hold the loop up for milliseconds.
pub(super) fn event(line: fmt::Arguments<'_>) {
    let position = log_ring::append_line(&GsmRing, POSITION.load(Ordering::Relaxed), line);
    POSITION.store(position, Ordering::Relaxed);
}

fn mark(fatal: Fatal) {
    let flag = match fatal {
        Fatal::Panic => LOG_FLAG_PANIC,
        Fatal::Exception => LOG_FLAG_EXCEPTION,
    };
    log_ring::set_flags(&GsmRing, flag);
}

/// Runs a step that loses the contents of the GSM, and puts the ring back.
pub(super) fn keep_across(reset: impl FnOnce()) {
    let saved = words().each_ref().map(ReadWrite::read);
    reset();
    for (word, value) in words().iter().zip(saved) {
        word.write(value);
    }
    mips::sync();
}
