//! The address windows of core 2: the values that `mbic::init` writes.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 4.1, and the ILA, `0xbfc069a0..0xbfc06bb8`.

/// The limits and bases of [`pm8011_pac::mbic::RegisterBlock::windows`], in units of 64 KiB.
///
/// The base of the window of the MBIC itself is not in the specification, which gives `0x1ca1` only: `0x1ca0` is the
/// block the registers are in.
pub(crate) const WINDOWS: [(u32, u32); 7] = [
    (0x1f67, 0x1f40),
    (0x1c67, 0x1c40),
    (0x1fef, 0x1fe8),
    (0x1fbf, 0x1f80),
    (0x1fff, 0x1ff0),
    (0x1ca1, 0x1ca0),
    (0x1bff, 0x1800),
];
/// The limits and bases of [`pm8011_pac::mbic::RegisterBlock::memory_windows`]: the DDR2 and the boot area.
pub(crate) const MEMORY_WINDOWS: [(u32, u32); 2] = [(0x17ff, 0), (0x1fdf, 0x1fc0)];

/// Returns the value of a register of [`pm8011_pac::mbic::Window`] for a unit of 64 KiB.
pub(crate) const fn encode_window_bound(unit_64k: u32) -> u32 {
    unit_64k << 16
}

#[cfg(test)]
mod tests {
    use super::{MEMORY_WINDOWS, WINDOWS, encode_window_bound};

    #[test]
    fn the_registers_get_the_values_of_the_ila() {
        let encode = |(limit, base)| (encode_window_bound(limit), encode_window_bound(base));
        let windows = [
            (0x1f67_0000, 0x1f40_0000),
            (0x1c67_0000, 0x1c40_0000),
            (0x1fef_0000, 0x1fe8_0000),
            (0x1fbf_0000, 0x1f80_0000),
            (0x1fff_0000, 0x1ff0_0000),
            (0x1ca1_0000, 0x1ca0_0000),
            (0x1bff_0000, 0x1800_0000),
        ];
        assert_eq!(WINDOWS.map(encode), windows);
        assert_eq!(MEMORY_WINDOWS.map(encode), [(0x17ff_0000, 0), (0x1fdf_0000, 0x1fc0_0000)]);
    }
}
