//! The arithmetic of the DQS training: how a delay is stored, which delays are tried and which one is chosen.
//!
//! A delay register has the same delay for the two ends of the range in which the PHY state moves, in steps of the
//! delay line: bits 5:0 for the state 40, bits 13:8 for the state 130. The PHY interpolates between them. Each half is
//! a 6-bit number in two's complement.
//!
//! Source: the ILA, `0xbfc08598..0xbfc08b74`. The search differs from it, see [`search`].

/// The state of the PHY that belongs to the low half of a delay register.
const LOW_STATE: i32 = 40;
/// The distance to the state that belongs to the high half.
const STATE_SPAN: i32 = 90;
/// The smallest and the largest delay.
const DELAY_RANGE: (i32, i32) = (-32, 31);
/// The first and the last shift that is tried; the ILA goes as far.
const SHIFTS: (i32, i32) = (-18, 30);
/// The distance between two shifts.
const SHIFT_STEP: usize = 2;
/// The narrowest window that is accepted. The ILA has the limit in the `initstring`, but the stock one has no value.
const MIN_WIDTH: i32 = 6;

/// The skew of each lane in both sets of delays, a table of the ILA (`0x9fc1f062`).
#[rustfmt::skip]
pub const SKEW: [[i32; 9]; 2] = [
    [510, 450, 120, -330, 1180, 0, 1570, 1570, 390],
    [-1130, -510, -1520, -1130, -900, -1300, -1240, -960, -1300],
];

/// The shifts at which the memory works, with both ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    /// The smallest shift.
    pub low: i32,
    /// The largest shift.
    pub high: i32,
}

impl Window {
    /// Returns the shift in the middle.
    pub const fn centre(self) -> i32 {
        (self.low + self.high) / 2
    }

    const fn width(self) -> i32 {
        self.high - self.low
    }
}

/// Tries all shifts and returns the widest window in which `passes` is true, or `None` when it is too narrow.
///
/// The ILA goes up and down from the shift 0 until the first failure. That finds nothing when 0 itself fails, which is
/// the case the training is for here, so the search covers the whole range.
///
/// # Errors
///
/// The first error of `passes`.
pub fn search<E>(mut passes: impl FnMut(i32) -> Result<bool, E>) -> Result<Option<Window>, E> {
    let (mut best, mut current) = (None::<Window>, None::<Window>);
    let (first, last) = SHIFTS;
    for shift in (first..=last).step_by(SHIFT_STEP) {
        current = passes(shift)?.then(|| Window { low: current.map_or(shift, |window| window.low), high: shift });
        best = match (best, current) {
            (Some(best), Some(current)) if best.width() >= current.width() => Some(best),
            (best, current) => current.or(best),
        };
    }
    Ok(best.filter(|window| window.width() >= MIN_WIDTH))
}

/// Returns the delay a register stands for at a state of the PHY.
pub fn delay(register: u32, state: u32) -> i32 {
    let (low, high) = (decode(register), decode(register >> 8));
    low + divide_rounded((to_signed(state) - LOW_STATE) * (high - low), STATE_SPAN)
}

/// Returns the register for a delay that is `shift` longer, the same at both ends: for a trial at the present state.
pub fn shifted(register: u32, state: u32, shift: i32) -> u32 {
    let delay = encode(delay(register, state) + shift);
    (delay << 8) | delay
}

/// Returns the register for a delay found at a state of the PHY, corrected for the other states and by the skew of the
/// lane (`0xbfc08900`).
pub fn trained(delay: i32, state: u32, skew: i32) -> u32 {
    let state = to_signed(state);
    let (min, max) = DELAY_RANGE;
    let scaled = delay.clamp(min, max) * (46_000 - 220 * state) - state * skew;
    let low = divide_rounded((40 * skew + scaled) / 37, 1000);
    let high = divide_rounded((134 * skew + scaled) / 16, 1000);
    (encode(high) << 8) | encode(low)
}

/// Returns the state as a signed number; it has 9 bits.
fn to_signed(state: u32) -> i32 {
    (state & 0x1ff) as i32
}

/// Decodes the low 6 bits.
fn decode(field: u32) -> i32 {
    ((field << 26) as i32) >> 26
}

/// Encodes a delay in 6 bits, the nearest possible one.
fn encode(delay: i32) -> u32 {
    let (min, max) = DELAY_RANGE;
    (delay.clamp(min, max) as u32) & 0x3f
}

/// Divides by a positive even number and rounds to the nearest integer. As in the ILA, a half is rounded away from
/// zero, but towards it when the divisor is [`STATE_SPAN`].
fn divide_rounded(number: i32, divisor: i32) -> i32 {
    let (quotient, remainder) = (number / divisor, number % divisor);
    let past_middle = if divisor == STATE_SPAN { divisor / 2 + 1 } else { divisor / 2 };
    if remainder.abs() >= past_middle { quotient + remainder.signum() } else { quotient }
}

#[cfg(test)]
mod tests {
    use super::{Window, delay, search, shifted, trained};
    use core::convert::Infallible;

    #[test]
    fn a_delay_is_interpolated_between_its_two_values() {
        // From 1 at the state 40 to 10 at the state 130.
        for (state, expected) in [(40, 1), (85, 5), (86, 6), (130, 10)] {
            assert_eq!(delay(0x0a01, state), expected, "{state}");
        }
        // Down from 10 to 1.
        for (state, expected) in [(40, 10), (85, 6), (86, 5), (130, 1)] {
            assert_eq!(delay(0x010a, state), expected, "{state}");
        }
    }

    #[test]
    fn a_delay_has_a_sign() {
        assert_eq!((delay(0x003d, 40), delay(0x3e3e, 100), delay(0x2020, 40)), (-3, -2, -32));
    }

    #[test]
    fn a_shifted_delay_is_the_same_at_both_ends() {
        assert_eq!(shifted(0x0808, 85, 4), 0x0c0c);
        assert_eq!(shifted(0x0808, 85, -10), 0x3e3e);
    }

    #[test]
    fn a_shifted_delay_stops_at_the_end_of_the_range() {
        assert_eq!((shifted(0x1f1f, 85, 2), shifted(0x2020, 85, -2)), (0x1f1f, 0x2020));
    }

    #[test]
    fn a_trained_delay_is_the_same_at_the_state_it_was_found_at() {
        assert_eq!(trained(10, 40, 0), 0x170a);
        assert_eq!(delay(0x170a, 40), 10);
        // The skew of the first lane.
        assert_eq!(trained(10, 40, 510), 0x1a0a);
    }

    fn window(works: impl Fn(i32) -> bool) -> Option<Window> {
        search(|shift| Ok::<_, Infallible>(works(shift))).unwrap()
    }

    #[test]
    fn the_widest_window_is_found() {
        assert_eq!(window(|shift| (-4..=9).contains(&shift)), Some(Window { low: -4, high: 8 }));
        assert_eq!(window(|shift| !(-10..=12).contains(&shift)), Some(Window { low: 14, high: 30 }));
        assert_eq!(window(|_| true), Some(Window { low: -18, high: 30 }));
    }

    #[test]
    fn a_window_that_is_too_narrow_does_not_count() {
        assert_eq!(window(|shift| (0..=6).contains(&shift)), Some(Window { low: 0, high: 6 }));
        assert_eq!(window(|shift| (0..=5).contains(&shift)), None);
        assert_eq!(window(|_| false), None);
    }

    #[test]
    fn an_error_ends_the_search() {
        assert_eq!(search(|shift| if shift < 0 { Ok(true) } else { Err(shift) }), Err(0));
    }

    #[test]
    fn the_centre_is_between_the_ends() {
        assert_eq!(Window { low: -4, high: 8 }.centre(), 2);
    }
}
