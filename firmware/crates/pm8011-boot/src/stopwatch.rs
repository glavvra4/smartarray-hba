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

/// The milliseconds since a start.
///
/// It is right while it is advanced at least once per turn of the counter. Unlike a division of
/// [`Stopwatch::advance`], it needs no arithmetic of 64 bits but an addition.
#[derive(Debug, Clone)]
pub struct MsClock {
    last: u32,
    /// The ticks that do not make a millisecond yet.
    rem_ticks: u32,
    now_ms: u64,
}

impl MsClock {
    const TICKS_PER_MS: u32 = COUNT_HZ / 1000;

    /// Starts at the value `now` of the counter.
    pub const fn start(now: u32) -> Self {
        Self { last: now, rem_ticks: 0, now_ms: 0 }
    }

    /// Takes the value `now` of the counter and returns the milliseconds since the start.
    pub fn advance(&mut self, now: u32) -> u64 {
        let passed = now.wrapping_sub(self.last);
        self.last = now;
        // The two rests are below 2^32 together.
        self.rem_ticks += passed % Self::TICKS_PER_MS;
        self.now_ms += u64::from(passed / Self::TICKS_PER_MS);
        if self.rem_ticks >= Self::TICKS_PER_MS {
            self.rem_ticks -= Self::TICKS_PER_MS;
            self.now_ms += 1;
        }
        self.now_ms
    }
}

#[cfg(test)]
mod tests {
    use super::{MsClock, Stopwatch, ticks};

    #[test]
    fn short_steps_add_up_to_milliseconds() {
        let mut clock = MsClock::start(u32::MAX);
        assert_eq!(clock.advance(249_998), 0);
        assert_eq!(clock.advance(249_999), 1);
        // 1.5 ms and 1.5 ms are 3 ms.
        assert_eq!(clock.advance(624_999), 2);
        assert_eq!(clock.advance(999_999), 4);
    }

    #[test]
    fn a_step_of_a_whole_turn_loses_no_milliseconds() {
        let mut clock = MsClock::start(0);
        assert_eq!(clock.advance(u32::MAX), 17_179);
        assert_eq!(clock.advance(u32::MAX - 1), 34_359);
    }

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
