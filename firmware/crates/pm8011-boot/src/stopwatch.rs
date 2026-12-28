//! Time over a 32-bit counter that wraps around every 17 seconds.

/// The rate of `CP0 Count`: half of the 500 MHz of the CPU.
pub const COUNT_HZ: u32 = 250_000_000;

/// The number of ticks in a microsecond.
const TICKS_PER_US: u32 = COUNT_HZ / 1_000_000;

/// Returns the number of ticks of `CP0 Count` in a time.
pub const fn ticks(us: u32) -> u64 {
    us as u64 * TICKS_PER_US as u64
}

/// The time since a start, extended to 64 bits.
///
/// It is right while it is advanced at least once per turn of the counter.
#[derive(Debug, Clone)]
pub struct Stopwatch {
    last: u32,
    elapsed: u64,
}

impl Stopwatch {
    /// Starts at the value `now` of the counter.
    pub const fn start(now: u32) -> Self {
        Self { last: now, elapsed: 0 }
    }

    /// Takes the value `now` of the counter and returns the ticks since the start.
    pub fn advance(&mut self, now: u32) -> u64 {
        self.elapsed += u64::from(now.wrapping_sub(self.last));
        self.last = now;
        self.elapsed
    }
}

#[cfg(test)]
mod tests {
    use super::{Stopwatch, ticks};

    #[test]
    fn the_time_survives_turns_of_the_counter() {
        let mut watch = Stopwatch::start(0xffff_fff0);
        assert_eq!(watch.advance(0xffff_fff0), 0);
        assert_eq!(watch.advance(0x10), 0x20);
        assert_eq!(watch.advance(0x0f), 0x1_0000_001f);
    }

    #[test]
    fn long_times_do_not_overflow_the_tick_count() {
        assert_eq!((ticks(1), ticks(u32::MAX)), (250, 1_073_741_823_750));
    }
}
