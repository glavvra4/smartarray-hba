//! The checksums of the SEEPROM and of the SPD.

/// Returns the CRC-16/ARC: the reflected polynomial `0xa001`, initial value 0.
///
/// The ILA protects the header of the SEEPROM with it (`0xbfc066cc`).
pub fn crc16_arc(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0, |crc, byte| {
        (0..8).fold(crc ^ u16::from(*byte), |crc, _| {
            let shifted = crc >> 1;
            if crc & 1 == 0 { shifted } else { shifted ^ 0xa001 }
        })
    })
}

/// Returns the sum of the bytes modulo 256, the checksum of an SPD.
pub fn sum8(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

#[cfg(test)]
mod tests {
    use super::crc16_arc;

    #[test]
    fn the_crc_matches_the_published_check_value() {
        assert_eq!(crc16_arc(b"123456789"), 0xbb3d);
    }

    #[test]
    fn a_byte_gives_its_entry_of_the_table_in_the_ila() {
        for (byte, entry) in [(0, 0x0000), (1, 0xc0c1), (2, 0xc181), (3, 0x0140)] {
            assert_eq!(crc16_arc(&[byte]), entry, "{byte}");
        }
    }
}
