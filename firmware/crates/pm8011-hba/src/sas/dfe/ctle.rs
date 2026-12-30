//! The gain of the CTLE, the analog equalizer before the DFE: the steps of `aap2.mem` `0x9c85d2b4`.
//!
//! The stock firmware compares sums with constants of type `double` (`0x9c872210..0x9c87229f`). The comparisons here
//! are the same ones multiplied by a power of ten, so they need no floating point; a test compares both for all inputs.

/// The corrections of `h1` and `h2` by the amplitude of the signal (`aap2.mem` `0x9c8720f0`).
const AMPLITUDE_CORRECTIONS: [(i8, i8); 32] = [
    (24, 3),
    (21, 2),
    (18, 1),
    (16, 1),
    (16, 1),
    (17, 1),
    (13, 0),
    (12, 0),
    (11, 0),
    (11, 0),
    (8, -1),
    (8, -1),
    (5, 0),
    (3, 1),
    (3, 0),
    (2, 1),
    (0, 0),
    (0, 0),
    (0, 0),
    (0, 0),
    (0, 0),
    (0, 0),
    (0, 0),
    (0, 0),
    (-1, 0),
    (-1, -1),
    (-2, -1),
    (-2, -1),
    (-2, -1),
    (-3, -2),
    (-3, -2),
    (-4, -2),
];

/// A gain of the CTLE by its code in the stock firmware, in the order of the steps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CtleGain {
    /// The first step.
    G0x0a,
    /// The second step.
    G0x13,
    /// The third step, where the adaptation at 6 Gbit/s starts.
    G0x1d,
    /// The fourth step.
    G0x26,
    /// The last step.
    G0x25,
}

/// What a gain sets in the registers of the SERDES.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) struct GainFields {
    /// The bits of `A+0x14` in [`GainFields::MASK_014`].
    pub(super) bits_014: u32,
    /// The bits of `A+0x38` in [`GainFields::MASK_038`].
    pub(super) bits_038: u32,
    /// By how much the gain moves the phase of the receiver.
    pub(super) phase_delta: i32,
}

impl GainFields {
    /// The bits of the gain in `A+0x14`.
    pub(super) const MASK_014: u32 = 0x05e0;
    /// The bits of the gain in `A+0x38`.
    pub(super) const MASK_038: u32 = 0xf000;
}

impl CtleGain {
    /// The gain that the adaptation at 6 Gbit/s starts with.
    pub const START_6G: Self = Self::G0x1d;

    /// Returns the code, the value of [`pm8011_proto::sas::PhyInfoEntry::dfe_ctle_gain`].
    pub const fn code(self) -> u8 {
        match self {
            Self::G0x0a => 0x0a,
            Self::G0x13 => 0x13,
            Self::G0x1d => 0x1d,
            Self::G0x26 => 0x26,
            Self::G0x25 => 0x25,
        }
    }

    /// Returns what the gain sets in the registers.
    pub(super) const fn fields(self) -> GainFields {
        let (bits_014, bits_038, phase_delta) = match self {
            Self::G0x0a => (0x00c0, 0xc000, 0),
            Self::G0x13 => (0x00a0, 0x4000, 0),
            Self::G0x1d => (0x0020, 0xc000, -1),
            Self::G0x26 => (0x0000, 0xc000, -1),
            Self::G0x25 => (0x0000, 0x0000, -1),
        };
        GainFields { bits_014, bits_038, phase_delta }
    }

    /// Returns the gain after a step: this one or a neighbour, by the first two taps and the amplitude of the signal.
    #[must_use]
    pub fn next(self, h1: i8, h2: i8, dlev: u8) -> Self {
        let (correction1, correction2) = AMPLITUDE_CORRECTIONS[usize::from(dlev.min(31))];
        let s1 = i32::from(h1) + i32::from(correction1);
        let s2 = i32::from(h2) + i32::from(correction2);
        match self {
            Self::G0x0a if 10 * s1 >= -109 => Self::G0x13,
            Self::G0x13 if 10 * s1 >= 1 && 10 * s2 >= -69 && 131 * s1 + 100 * s2 > -193 => Self::G0x1d,
            Self::G0x13 if 10 * s1 < -99 => Self::G0x0a,
            Self::G0x1d if 10_000 * s1 + 4_286 * s2 >= 142_300 => Self::G0x26,
            Self::G0x1d if 10 * s1 < 71 || 10 * s2 < -69 => Self::G0x13,
            Self::G0x26 if 3_939 * s1 + 10_000 * s2 >= 158_800 || 10 * s1 >= 261 || 10 * s2 >= 61 => Self::G0x25,
            Self::G0x26 if 6_364 * s1 + 10_000 * s2 < 95_200 => Self::G0x1d,
            Self::G0x25 if 10 * s2 < 61 && 10 * s1 < 301 => Self::G0x26,
            Self::G0x0a | Self::G0x13 | Self::G0x1d | Self::G0x26 | Self::G0x25 => self,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{AMPLITUDE_CORRECTIONS, CtleGain};

    const GAINS: [CtleGain; 5] = [CtleGain::G0x0a, CtleGain::G0x13, CtleGain::G0x1d, CtleGain::G0x26, CtleGain::G0x25];

    /// The step as the stock firmware computes it, with its constants of type `double`.
    fn stock_next(gain: CtleGain, h1: i8, h2: i8, dlev: u8) -> CtleGain {
        let (correction1, correction2) = AMPLITUDE_CORRECTIONS[usize::from(dlev)];
        let s1 = f64::from(h1) + f64::from(correction1);
        let s2 = f64::from(h2) + f64::from(correction2);
        // Whether the gain goes up, whether it goes down, and both neighbours.
        let (goes_up, goes_down, up, down) = match gain {
            CtleGain::G0x0a => (s1 >= -10.9, false, CtleGain::G0x13, gain),
            CtleGain::G0x13 => {
                let goes_up = s1 >= 0.1 && s2 >= -6.9 && 1.31 * s1 + s2 > -1.93;
                (goes_up, s1 < -9.9, CtleGain::G0x1d, CtleGain::G0x0a)
            }
            CtleGain::G0x1d => {
                let goes_down = s1 < 7.1 || s2 < -6.9;
                (s1 + 0.4286 * s2 >= 14.23, goes_down, CtleGain::G0x26, CtleGain::G0x13)
            }
            CtleGain::G0x26 => {
                let goes_up = 0.3939 * s1 + s2 >= 15.88 || s1 >= 26.1 || s2 >= 6.1;
                (goes_up, 0.6364 * s1 + s2 < 9.52, CtleGain::G0x25, CtleGain::G0x1d)
            }
            CtleGain::G0x25 => (false, s2 < 6.1 && s1 < 30.1, gain, CtleGain::G0x26),
        };
        if goes_up {
            up
        } else if goes_down {
            down
        } else {
            gain
        }
    }

    #[test]
    fn the_integer_step_is_the_stock_one_for_every_reading() {
        let mut readings = 0_u32;
        for gain in GAINS {
            for h1 in -32..=31 {
                for h2 in -16..=15 {
                    for dlev in 0..32 {
                        let expected = stock_next(gain, h1, h2, dlev);
                        assert_eq!(gain.next(h1, h2, dlev), expected, "{gain:?} h1={h1} h2={h2} dlev={dlev}");
                        readings += 1;
                    }
                }
            }
        }
        assert_eq!(readings, 327_680);
    }

    #[test]
    fn a_step_moves_the_gain_to_a_neighbour_or_leaves_it() {
        // The amplitude 16 corrects nothing.
        for (gain, h1, h2, expected) in [
            (CtleGain::G0x0a, -11, 0, CtleGain::G0x0a),
            (CtleGain::G0x0a, -10, 0, CtleGain::G0x13),
            (CtleGain::G0x13, -10, 0, CtleGain::G0x0a),
            (CtleGain::G0x13, 0, 0, CtleGain::G0x13),
            (CtleGain::G0x13, 1, 0, CtleGain::G0x1d),
            (CtleGain::G0x1d, 7, 0, CtleGain::G0x13),
            (CtleGain::G0x1d, 8, 0, CtleGain::G0x1d),
            (CtleGain::G0x1d, 15, 0, CtleGain::G0x26),
            (CtleGain::G0x26, 14, 0, CtleGain::G0x1d),
            (CtleGain::G0x26, 15, 0, CtleGain::G0x26),
            (CtleGain::G0x26, 27, 0, CtleGain::G0x25),
            (CtleGain::G0x25, 31, 0, CtleGain::G0x25),
            (CtleGain::G0x25, 30, 0, CtleGain::G0x26),
        ] {
            assert_eq!(gain.next(h1, h2, 16), expected, "{gain:?} h1={h1} h2={h2}");
        }
        // Without an amplitude the correction is the greatest one.
        assert_eq!(CtleGain::G0x1d.next(0, 0, 0), CtleGain::G0x26);
    }
}
