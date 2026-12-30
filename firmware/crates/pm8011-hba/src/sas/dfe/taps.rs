//! The taps of the DFE behind `P+0x14`: their addresses and the width of their values (`aap2.mem`
//! `0x9c85d108..0x9c85d2a4`).

use pm8011_pac::sas::{DFE_TAP_ADDR_SHIFT, DFE_TAP_BUSY, DFE_TAP_DATA_MASK, DFE_TAP_READ, PhyId};

use super::{DfeError, DfeHw, Register, modify, poll};

/// How many times an access to a tap is polled, 1 µs apart.
const TAP_POLLS: u32 = 80;
/// The mask of the address of the tap in a read.
const ADDRESS_MASK: u32 = 0x1f << DFE_TAP_ADDR_SHIFT;
/// The sign of a value.
const SIGN: u32 = 0x20;

/// A tap by its number in the stock firmware. The number 5 is not used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Tap {
    /// The offsets of the slicers.
    Offset0,
    Offset1,
    Offset2,
    Offset3,
    Offset4,
    Offset6,
    /// The taps of the feedback, by the bit they correct.
    H1,
    H2,
    H3,
    H4,
    H5,
    /// The amplitude of the signal.
    Dlev,
}

impl Tap {
    /// All taps in the order of their numbers.
    pub(super) const ALL: [Self; 12] = [
        Self::Offset0,
        Self::Offset1,
        Self::Offset2,
        Self::Offset3,
        Self::Offset4,
        Self::Offset6,
        Self::H1,
        Self::H2,
        Self::H3,
        Self::H4,
        Self::H5,
        Self::Dlev,
    ];

    /// Returns the address of the tap in the hardware.
    const fn address(self) -> u32 {
        match self {
            Self::Offset6 => 0,
            Self::Offset4 => 1,
            Self::Offset1 => 2,
            Self::Offset0 => 3,
            Self::Offset3 => 4,
            Self::Offset2 => 5,
            Self::H1 => 6,
            Self::H2 => 7,
            Self::H3 => 8,
            Self::H4 => 9,
            Self::H5 => 10,
            Self::Dlev => 12,
        }
    }

    /// Returns the value in a word of `P+0x14`. Every tap but the amplitude has a sign.
    const fn decode(self, raw: u32) -> i32 {
        let positive_mask = match self {
            Self::Dlev => return (raw & 0x1f) as i32,
            Self::H1 => 0x1f,
            Self::Offset6 | Self::H2 => 0x0f,
            Self::Offset0
            | Self::Offset1
            | Self::Offset2
            | Self::Offset3
            | Self::Offset4
            | Self::H3
            | Self::H4
            | Self::H5 => 0x07,
        };
        if raw & SIGN != 0 { (raw | !DFE_TAP_DATA_MASK) as i32 } else { (raw & positive_mask) as i32 }
    }
}

/// Writes the value of a tap.
pub(super) fn write_tap(hw: &mut impl DfeHw, phy: PhyId, tap: Tap, value: i32) -> Result<(), DfeError> {
    let access = (tap.address() << DFE_TAP_ADDR_SHIFT) | (value as u32 & DFE_TAP_DATA_MASK) | DFE_TAP_BUSY;
    modify(hw, phy, Register::TapControl, DFE_TAP_READ | ADDRESS_MASK | DFE_TAP_DATA_MASK, access);
    wait_for_tap(hw, phy).map(|_| ())
}

/// Reads the value of a tap.
pub(super) fn read_tap(hw: &mut impl DfeHw, phy: PhyId, tap: Tap) -> Result<i32, DfeError> {
    let access = DFE_TAP_READ | (tap.address() << DFE_TAP_ADDR_SHIFT) | DFE_TAP_BUSY;
    modify(hw, phy, Register::TapControl, ADDRESS_MASK, access);
    wait_for_tap(hw, phy).map(|raw| tap.decode(raw))
}

/// Waits for the end of an access and returns the register after it.
fn wait_for_tap(hw: &mut impl DfeHw, phy: PhyId) -> Result<u32, DfeError> {
    let mut raw = 0;
    let has_ended = poll(hw, TAP_POLLS, |hw| {
        raw = hw.read(phy, Register::TapControl);
        raw & DFE_TAP_BUSY == 0
    });
    if has_ended { Ok(raw) } else { Err(DfeError::TapAccess) }
}

#[cfg(test)]
mod tests {
    use super::Tap;

    #[test]
    fn a_tap_has_its_own_width_and_all_but_the_amplitude_a_sign() {
        for (tap, raw, value) in [
            (Tap::Dlev, 0x603f, 31),
            (Tap::Dlev, 0x20, 0),
            (Tap::H1, 0x1f, 31),
            (Tap::H1, 0x20, -32),
            (Tap::H2, 0x1f, 15),
            (Tap::Offset6, 0x31, -15),
            (Tap::H2, 0x30, -16),
            (Tap::H3, 0x0f, 7),
            (Tap::H5, 0x38, -8),
            (Tap::Offset0, 0x39, -7),
            (Tap::Offset4, 0x2407, 7),
        ] {
            assert_eq!(tap.decode(raw), value, "{tap:?} {raw:#x}");
        }
    }
}
