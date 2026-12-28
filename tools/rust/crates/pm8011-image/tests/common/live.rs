//! A dump of the flash as the stock firmware leaves it on a card.

/// Returns the dump with `first` in the first bank and the firmware of `second` in the second one.
///
/// In place of the second ILA is the sector of the selector with its balance byte, and the end of the bank is erased.
pub(crate) fn dump(first: &[u8], second: &[u8], selector: u8) -> Vec<u8> {
    let mut bytes = first.to_vec();
    bytes.resize(0x80_0000, 0xff);
    bytes[0x40_0000] = selector;
    bytes[0x40_ffff] = 0x55;
    bytes[0x41_0000..0x79_0000].copy_from_slice(&second[0x1_0000..0x39_0000]);
    bytes
}
