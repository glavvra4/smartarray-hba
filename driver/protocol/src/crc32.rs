//! The CRC-32 of IEEE 802.3 (reflected polynomial `0xedb88320`): the checksum of `ECHO_DMA`.

const POLYNOMIAL: u32 = 0xedb8_8320;
const TABLE: [u32; 256] = table();

const fn table() -> [u32; 256] {
    let mut table = [0; 256];
    let mut index = 0;
    while index < table.len() {
        let mut crc = index as u32;
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 1 == 0 { crc >> 1 } else { (crc >> 1) ^ POLYNOMIAL };
            bit += 1;
        }
        table[index] = crc;
        index += 1;
    }
    table
}

/// Returns the CRC-32 of the bytes.
pub fn crc32(bytes: &[u8]) -> u32 {
    crc32_update(0, bytes)
}

/// Returns the CRC-32 of data whose beginning has the CRC-32 `crc` and whose rest is `bytes`.
///
/// The CRC-32 of no data is 0, so 0 starts a calculation. The firmware counts a long transfer part by part with it.
pub fn crc32_update(crc: u32, bytes: &[u8]) -> u32 {
    !bytes.iter().fold(!crc, |state, byte| TABLE[usize::from(state.to_le_bytes()[0] ^ *byte)] ^ (state >> 8))
}

#[cfg(test)]
mod tests {
    use super::{crc32, crc32_update};

    #[test]
    fn the_crc_matches_the_published_check_value() {
        assert_eq!(crc32(b"123456789"), 0xcbf4_3926);
        assert_eq!(crc32(b""), 0);
    }

    #[test]
    fn a_crc_continues_over_the_parts_of_the_data() {
        assert_eq!(crc32_update(crc32(b"1234"), b"56789"), 0xcbf4_3926);
    }
}
