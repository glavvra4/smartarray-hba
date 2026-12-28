//! A hexadecimal dump for the console.

use core::fmt;

/// Bytes that are displayed as lines of an offset and up to 16 bytes, separated by `\n`.
pub struct HexDump<'a>(pub &'a [u8]);

impl fmt::Display for HexDump<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (index, line) in self.0.chunks(16).enumerate() {
            if index != 0 {
                f.write_str("\n")?;
            }
            write!(f, "{:04x}:", index * 16)?;
            for byte in line {
                write!(f, " {byte:02x}")?;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::string::ToString;

    use super::HexDump;

    #[test]
    fn a_line_has_16_bytes_and_the_last_one_the_rest() {
        let bytes = [0xa5; 17];
        let expected = "0000: a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5 a5\n0010: a5";
        assert_eq!(HexDump(&bytes).to_string(), expected);
        assert_eq!(HexDump(&[]).to_string(), "");
    }
}
