//! Delays and bounded waits over `CP0 Count`, the high-resolution timer and the timer interrupt.

// Interrupts are enabled here.
#![allow(unsafe_code)]

use core::sync::atomic::{AtomicU32, Ordering};

use pm8011_pac::mbic::Irq;
use pm8011_pac::periph;
use pm8011_pac::timer::{ENABLE_ALL, PRESCALER_10_MHZ};

use crate::arch::mips;
use crate::cause;
use crate::mbic::{self, IrqOutcome};
use crate::stopwatch::{Stopwatch, ticks};

/// The value of `Compare` that is as far away as possible; the start writes it as well.
const COMPARE_IDLE: u32 = 0xffff_ffff;

/// The number of timer interrupts so far.
static TIMER_INTERRUPTS: AtomicU32 = AtomicU32::new(0);

/// Waits for at least the given time.
pub fn udelay(us: u32) {
    let mut watch = Stopwatch::start(mips::read_count());
    while watch.advance(mips::read_count()) < ticks(us) {}
}

/// Polls `done` until it is true or the time is over; returns whether it became true.
#[must_use]
pub fn wait_until(timeout_us: u32, mut done: impl FnMut() -> bool) -> bool {
    wait_until_dyn(timeout_us, &mut done)
}

#[inline(never)]
fn wait_until_dyn(timeout_us: u32, done: &mut dyn FnMut() -> bool) -> bool {
    let mut watch = Stopwatch::start(mips::read_count());
    let limit = ticks(timeout_us);
    while watch.advance(mips::read_count()) < limit {
        if done() {
            return true;
        }
    }
    done()
}

/// Sets the high-resolution timer to 10 MHz.
pub fn init_hr_timer() {
    let timer = periph::hr_timer();
    timer.config.write(PRESCALER_10_MHZ);
    timer.status.write(timer.status.read());
    timer.enable.write(ENABLE_ALL);
}

/// Returns by how much the high-resolution timer advances in the given time.
pub fn hr_timer_advance(us: u32) -> u32 {
    let timer = periph::hr_timer();
    let start = timer.count.read();
    udelay(us);
    timer.count.read().wrapping_sub(start)
}

/// Serves the match of `Count` and `Compare`.
pub(crate) fn on_compare(cause: u32) -> IrqOutcome {
    if cause & cause::TIMER_PENDING == 0 {
        return IrqOutcome::NotMine;
    }
    // The write is what clears the interrupt.
    mips::write_compare(COMPARE_IDLE);
    TIMER_INTERRUPTS.fetch_add(1, Ordering::Relaxed);
    IrqOutcome::Handled
}

/// Lets `Compare` interrupt once and returns whether the handler ran; interrupts are disabled again after it.
///
/// The exception vectors have to be installed.
pub fn timer_interrupt_works() -> bool {
    let before = TIMER_INTERRUPTS.load(Ordering::Relaxed);
    mbic::enable_irq(Irq::CP0_COMPARE, 1);
    // With an external controller the field is the current priority, and 0 lets everything through.
    let mask = if mips::has_external_interrupt_controller() { 0 } else { mips::STATUS_IM_HARDWARE };
    mips::write_compare(mips::read_count().wrapping_add(250_000));
    // SAFETY: the vectors are installed, and the handler masks a source it does not know.
    unsafe {
        mips::write_status(mask);
        mips::enable_interrupts();
    }
    let served = wait_until(10_000, || TIMER_INTERRUPTS.load(Ordering::Relaxed) != before);
    mips::disable_interrupts();
    mbic::disable_irq(Irq::CP0_COMPARE);
    mips::write_compare(COMPARE_IDLE);
    served
}
