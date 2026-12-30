//! The parameters of the SAS block that a board has in its `boot_cfg`.
//!
//! The `boot_cfg` differs from board to board, so nothing here is a constant of one of them: a field that is missing
//! has the default of the stock firmware (`aap2.mem` `0x80341840`). The fields are big-endian (`aap2.mem` `0x80320354`,
//! `0x8032036c`, `0x80320390`).

use pm8011_boot::overrides::INITSTRING_MAGIC;

use super::itct::DEFAULT_WORD1_LO;

/// The default of [`SasBootConfig::transport_30b8`].
const DEFAULT_TRANSPORT_30B8: u16 = 5;

/// The offset of the words with the parameters `0xb0d`, `0xb1c` and `0xb1e`.
const PARAMETERS: u32 = 0x0b0c;
/// The offset of the words with the flag of the overrides, `0x1300`, and the two registers behind it.
const OVERRIDES: u32 = 0x1300;
/// The value of the flag that makes the overrides valid.
const OVERRIDES_VALID: u8 = 1;

/// The values of two registers of every PHY that take the place of those of the `initstring` (`aap2.mem`
/// `0x80352e24..0x80352ecc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SsplOverrides {
    /// The value of `P+0x1004`, from `0x1301`.
    pub setup_1004: u32,
    /// The value of `P+0x107c`, from `0x1305`.
    pub setup_107c: u32,
}

/// The parameters of the SAS block of a board.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SasBootConfig {
    /// The byte `0xb0d`; the stock firmware takes it for a mode of the ITCT, and 0 is the normal one.
    pub itct_override_mode: u8,
    /// Bits 15:0 of the second word of every ITCT entry, from `0xb1c` (`aap2.mem` `0x803439e4`, `0x80342df0`).
    pub itct_word1_lo: u16,
    /// The value of `P+0x30b8`, from `0xb1e` (`aap2.mem` `0x803439f0`, `0x80342330`).
    pub transport_30b8: u16,
    /// The overrides of the registers of the PHYs, `None` for a board that has none.
    pub sspl_overrides: Option<SsplOverrides>,
}

impl SasBootConfig {
    /// Reads the parameters with `read(offset, bytes)`, whose offsets are from the start of the `boot_cfg`.
    ///
    /// The offsets and the lengths that `read` gets are multiples of 4, as the mapped flash needs them. Without the
    /// signature of a `boot_cfg` the result is the default.
    pub fn parse(mut read: impl FnMut(u32, &mut [u8])) -> Self {
        let mut signature = [0; 8];
        read(0, &mut signature);
        if !signature.starts_with(&INITSTRING_MAGIC) {
            return Self::default();
        }
        let mut parameters = [0; 0x14];
        read(PARAMETERS, &mut parameters);
        let [_, itct_override_mode, .., word1_hi, word1_lo, transport_hi, transport_lo] = parameters;
        let mut overrides = [0; 12];
        read(OVERRIDES, &mut overrides);
        let [flag, a0, a1, a2, a3, b0, b1, b2, b3, ..] = overrides;
        Self {
            itct_override_mode,
            itct_word1_lo: non_zero_or(u16::from_be_bytes([word1_hi, word1_lo]), DEFAULT_WORD1_LO),
            transport_30b8: non_zero_or(u16::from_be_bytes([transport_hi, transport_lo]), DEFAULT_TRANSPORT_30B8),
            sspl_overrides: (flag == OVERRIDES_VALID).then_some(SsplOverrides {
                setup_1004: u32::from_be_bytes([a0, a1, a2, a3]),
                setup_107c: u32::from_be_bytes([b0, b1, b2, b3]),
            }),
        }
    }
}

impl Default for SasBootConfig {
    fn default() -> Self {
        Self {
            itct_override_mode: 0,
            itct_word1_lo: DEFAULT_WORD1_LO,
            transport_30b8: DEFAULT_TRANSPORT_30B8,
            sspl_overrides: None,
        }
    }
}

/// Returns `(P+0x30d4, P+0x3050)` RX credit layout and count for queue `0x7f` depth and PHY count, matching
/// `aap2.mem` `0x803421a4` (`s4 = depth_7f - 80`) and `0x803422c4..0x80342318`.
pub const fn rx_credit_registers(depth_7f: u16, num_phys: u16) -> (u32, u32) {
    if num_phys == 0 {
        return (0, 0);
    }
    let available = depth_7f.saturating_sub(80);
    let twice = num_phys.saturating_mul(2);
    if available < twice {
        return (0, 0);
    }
    let mut hi = (available / twice).saturating_sub(1);
    if hi > 5 {
        hi = 5;
    }
    let rest = available.saturating_sub((hi + 1).saturating_mul(num_phys));
    let lo = (rest / num_phys).saturating_sub(1);
    let layout = ((hi as u32) << 24) | ((lo as u32) << 8);
    let count = if lo > 8 { 8 } else { lo as u32 };
    (layout, count)
}

/// Returns the value of a parameter, where 0 stands for the default.
const fn non_zero_or(value: u16, default: u16) -> u16 {
    if value == 0 { default } else { value }
}

#[cfg(test)]
mod tests {
    use super::{SasBootConfig, SsplOverrides, rx_credit_registers};

    /// Returns a `boot_cfg` with the parameters of the P212.
    fn p212() -> [u8; 0x1400] {
        let mut bytes = [0; 0x1400];
        bytes[..5].copy_from_slice(&[0x00, 0xa5, 0x5a, 0x96, 0x69]);
        bytes[0x0b1c..0x0b20].copy_from_slice(&[0x00, 0x14, 0x00, 0x05]);
        bytes[0x1300..0x1309].copy_from_slice(&[0x01, 0xd7, 0x32, 0x24, 0x00, 0x05, 0x00, 0x48, 0x00]);
        bytes
    }

    fn parse(bytes: &[u8]) -> SasBootConfig {
        SasBootConfig::parse(|offset, dst| {
            assert!(offset.is_multiple_of(4) && dst.len().is_multiple_of(4), "{offset:#x}, {}", dst.len());
            dst.copy_from_slice(&bytes[offset as usize..][..dst.len()]);
        })
    }

    const DEFAULT: SasBootConfig =
        SasBootConfig { itct_override_mode: 0, itct_word1_lo: 0x000a, transport_30b8: 5, sspl_overrides: None };

    #[test]
    fn the_parameters_of_the_p212_are_big_endian() {
        let overrides = SsplOverrides { setup_1004: 0xd732_2400, setup_107c: 0x0500_4800 };
        let expected = SasBootConfig { itct_word1_lo: 0x0014, sspl_overrides: Some(overrides), ..DEFAULT };
        assert_eq!(parse(&p212()), expected);
    }

    #[test]
    fn every_parameter_has_a_place_of_its_own() {
        let mut bytes = p212();
        bytes[0x0b0c..0x0b0f].copy_from_slice(&[0xff, 0x02, 0xff]);
        bytes[0x0b1c..0x0b20].copy_from_slice(&[0x12, 0x34, 0x56, 0x78]);
        bytes[0x1300] = 0;
        let expected = SasBootConfig {
            itct_override_mode: 2,
            itct_word1_lo: 0x1234,
            transport_30b8: 0x5678,
            sspl_overrides: None,
        };
        assert_eq!(parse(&bytes), expected);
    }

    #[test]
    fn only_the_flag_1_makes_the_overrides_valid() {
        for flag in [0x00, 0x02, 0xff] {
            let mut bytes = p212();
            bytes[0x1300] = flag;
            assert_eq!(parse(&bytes).sspl_overrides, None, "{flag:#x}");
        }
    }

    #[test]
    fn a_parameter_of_0_has_the_default() {
        let mut bytes = p212();
        bytes[0x0b1c..0x0b20].fill(0);
        bytes[0x1300] = 0;
        assert_eq!(parse(&bytes), DEFAULT);
    }

    #[test]
    fn a_boot_cfg_without_the_signature_has_only_defaults() {
        let mut bytes = p212();
        bytes[4] = 0;
        assert_eq!(parse(&bytes), DEFAULT);
        assert_eq!(parse(&[0xff; 0x1400]), DEFAULT);
    }

    #[test]
    fn rx_credit_registers_follow_stock_formula_for_each_queue_depth() {
        // P212 / stock depth 256, 8 PHYs: s4 = 176 -> hi = 5, lo = 15, count = min(15, 8) = 8.
        assert_eq!(rx_credit_registers(256, 8), ((5 << 24) | (15 << 8), 8));
        // Depth 192, 8 PHYs: s4 = 112 -> hi = 5, lo = 7, count = 7.
        assert_eq!(rx_credit_registers(192, 8), ((5 << 24) | (7 << 8), 7));
        // Depth 128, 8 PHYs: s4 = 48 -> hi = 2, lo = 2, count = 2.
        assert_eq!(rx_credit_registers(128, 8), ((2 << 24) | (2 << 8), 2));
        // Degenerate / too-small depths stay safe without underflow or division by zero.
        assert_eq!(rx_credit_registers(80, 8), (0, 0));
        assert_eq!(rx_credit_registers(256, 0), (0, 0));
    }
}
