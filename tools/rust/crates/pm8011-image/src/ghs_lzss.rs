//! The LZSS of the Green Hills startup code, which unpacks `.data` of the ILA (`0xbfc0d8ec`).
//!
//! A flag byte, least significant bit first, describes the next eight tokens: 1 is a literal byte, 0 is a match of two
//! bytes with a 12-bit position in a ring of 4096 bytes and a 4-bit length.

use crate::Error;

const RING: usize = 0x1000;
/// Where the ring is written first.
const RING_START: usize = 0xfee;
const MIN_MATCH: usize = 3;

/// Returns the unpacked data of a whole compressed blob; the end of the input ends the data.
///
/// A match may start before the output and takes zeros there: the startup code reads the memory below the destination,
/// which it has cleared, and the strings of the stock ILA rely on it.
///
/// # Errors
///
/// [`Error::TruncatedStream`] when the input ends in the middle of a match.
pub fn decompress(input: &[u8]) -> Result<Vec<u8>, Error> {
    let mut out = Vec::new();
    let mut input = input.iter().copied();
    while let Some(flags) = input.next() {
        for bit in 0..8 {
            let Some(first) = input.next() else { return Ok(out) };
            if flags >> bit & 1 == 1 {
                out.push(first);
            } else {
                let second = input.next().ok_or(Error::TruncatedStream { unpacked: out.len() })?;
                copy_match(&mut out, first, second);
            }
        }
    }
    Ok(out)
}

fn copy_match(out: &mut Vec<u8>, first: u8, second: u8) {
    let length = usize::from(second & 0x0f) + MIN_MATCH;
    let position = usize::from(first) | usize::from(second & 0xf0) << 4;
    let write_position = (RING_START + out.len()) % RING;
    // The position about to be written holds the oldest byte of the ring.
    let distance = match (write_position + RING - position) % RING {
        0 => RING,
        distance => distance,
    };
    for _ in 0..length {
        let byte = out.len().checked_sub(distance).map_or(0, |source| out[source]);
        out.push(byte);
    }
}

#[cfg(test)]
mod tests {
    use super::decompress;
    use crate::Error;

    #[test]
    fn literals_and_matches_are_unpacked() {
        let cases: [(&str, &[u8], &[u8]); 5] = [
            // The start of the strings of the stock ILA.
            ("a match from before the output", b"\xdf - OK\xeb\xf3FA", b" - OK\0\0\0 - FA"),
            ("an empty input", b"", b""),
            ("the end of the input inside a flag group", b"\xff - O", b" - O"),
            // Ring position 0xfee is the first output byte; the match overlaps its own output.
            ("a match", b"\x07abc\xee\xf2", b"abcabcab"),
            ("a second flag byte", b"\xffabcdefgh\x01i", b"abcdefghi"),
        ];
        for (case, input, expected) in cases {
            assert_eq!(decompress(input).as_deref(), Ok(expected), "{case}");
        }
    }

    #[test]
    fn a_match_reaches_across_the_whole_ring() {
        // 4096 literals, then a match at the position about to be written: the byte 4096 back, output byte 0.
        let mut input = Vec::new();
        let mut expected: Vec<u8> = (0..4096_u32).map(|i| (i * 7 / 5) as u8).collect();
        for chunk in expected.chunks(8) {
            input.push(0xff);
            input.extend_from_slice(chunk);
        }
        input.extend_from_slice(b"\x00\xee\xf0");
        expected.extend_from_within(..3);
        assert_eq!(decompress(&input), Ok(expected));
    }

    #[test]
    fn a_match_cut_in_half_is_refused() {
        assert_eq!(decompress(b"\x01a\xee"), Err(Error::TruncatedStream { unpacked: 1 }));
    }
}
