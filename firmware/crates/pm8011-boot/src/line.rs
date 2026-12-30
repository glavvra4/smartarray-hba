//! A line of text that is put together without `core::fmt`.
//!
//! The formatting of the standard library takes kilobytes of code, and the slot of the program in the flash is small.
//! The text here is ASCII, the numbers are plain, and nothing allocates or panics, so the handler of an exception uses
//! it as well.

/// The most bytes of a line with its line feed. The longest report of the firmware fits.
const CAPACITY: usize = 128;

/// A line that grows from the left to the right. What does not fit is dropped.
///
/// The methods return the line again, so that a report is one expression.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LineBuf {
    bytes: [u8; CAPACITY],
    length: usize,
}

impl LineBuf {
    /// Returns an empty line.
    pub const fn new() -> Self {
        Self { bytes: [0; CAPACITY], length: 0 }
    }

    /// Returns a line that starts with a text.
    ///
    /// This one and the methods for fields are never inlined: nearly every report uses them, and one copy of each
    /// keeps the program small.
    #[inline(never)]
    pub fn with(text: &str) -> Self {
        let mut line = Self::new();
        line.put_str(text);
        line
    }

    /// Appends a byte. The last place stays free for the line feed.
    pub fn put_byte(&mut self, byte: u8) -> &mut Self {
        if self.length < CAPACITY - 1 {
            self.bytes[self.length] = byte;
            self.length += 1;
        }
        self
    }

    /// Appends a text.
    pub fn put_str(&mut self, text: &str) -> &mut Self {
        for byte in text.bytes() {
            self.put_byte(byte);
        }
        self
    }

    /// Appends a decimal number.
    pub fn put_u32_dec(&mut self, value: u32) -> &mut Self {
        let mut divisor = 1_000_000_000;
        while divisor > 1 && value < divisor {
            divisor /= 10;
        }
        while divisor > 0 {
            self.put_byte(b'0' + (value / divisor % 10) as u8);
            divisor /= 10;
        }
        self
    }

    /// Appends a hexadecimal number with as many digits as it needs. No method for such numbers appends `0x`.
    pub fn put_hex(&mut self, value: u32) -> &mut Self {
        self.put_digits(value, (32 - (value | 1).leading_zeros()).div_ceil(4))
    }

    /// Appends a hexadecimal number of two digits.
    pub fn put_hex_u8(&mut self, value: u8) -> &mut Self {
        self.put_digits(u32::from(value), 2)
    }

    /// Appends a hexadecimal number of four digits.
    pub fn put_hex_u16(&mut self, value: u16) -> &mut Self {
        self.put_digits(u32::from(value), 4)
    }

    /// Appends a hexadecimal number of eight digits.
    pub fn put_hex_u32(&mut self, value: u32) -> &mut Self {
        self.put_digits(value, 8)
    }

    /// Appends a hexadecimal number of sixteen digits.
    pub fn put_hex_u64(&mut self, value: u64) -> &mut Self {
        self.put_hex_u32((value >> 32) as u32).put_hex_u32(value as u32)
    }

    /// Appends a label and the number of [`LineBuf::put_u32_dec`].
    #[inline(never)]
    pub fn put_dec_field(&mut self, label: &str, value: u32) -> &mut Self {
        self.put_str(label).put_u32_dec(value)
    }

    /// Appends a label and the number of [`LineBuf::put_hex`].
    #[inline(never)]
    pub fn put_hex_field(&mut self, label: &str, value: u32) -> &mut Self {
        self.put_str(label).put_hex(value)
    }

    /// Returns the text.
    pub fn as_str(&self) -> &str {
        // Only a text that is not ASCII and was cut inside of a character has no value here.
        str::from_utf8(self.bytes.get(..self.length).unwrap_or_default()).unwrap_or_default()
    }

    /// Ends the line with a line feed and returns all of it.
    pub fn finish_line(&mut self) -> &[u8] {
        if let Some(place) = self.bytes.get_mut(self.length) {
            *place = b'\n';
        }
        self.bytes.get(..=self.length).unwrap_or_default()
    }

    /// Appends the lowest digits of a number, the highest of them first.
    fn put_digits(&mut self, value: u32, count: u32) -> &mut Self {
        for place in (0..count).rev() {
            let digit = ((value >> (place * 4)) & 0xf) as u8;
            self.put_byte(if digit < 10 { b'0' + digit } else { b'a' + digit - 10 });
        }
        self
    }
}

impl Default for LineBuf {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::LineBuf;

    #[test]
    fn a_decimal_number_has_no_zeros_in_front() {
        for (value, text) in [(0, "0"), (7, "7"), (10, "10"), (4096, "4096"), (u32::MAX, "4294967295")] {
            assert_eq!(LineBuf::new().put_u32_dec(value).as_str(), text);
        }
    }

    #[test]
    fn a_hexadecimal_number_has_the_digits_of_its_type() {
        assert_eq!(LineBuf::new().put_hex_u8(0x0a).as_str(), "0a");
        assert_eq!(LineBuf::new().put_hex_u16(0x90f).as_str(), "090f");
        assert_eq!(LineBuf::new().put_hex_u32(0xbf80_0024).as_str(), "bf800024");
        assert_eq!(LineBuf::new().put_hex_u64(0x5001_4380_20ad_1ca0).as_str(), "5001438020ad1ca0");
    }

    #[test]
    fn a_short_hexadecimal_number_has_only_the_digits_it_needs() {
        for (value, text) in [(0, "0"), (0xf, "f"), (0x10, "10"), (0x100, "100"), (u32::MAX, "ffffffff")] {
            assert_eq!(LineBuf::new().put_hex(value).as_str(), text);
        }
    }

    #[test]
    fn a_field_is_its_label_and_the_number_in_its_base() {
        let mut line = LineBuf::with("IO");
        line.put_dec_field(" h=", 26).put_hex_field(" st=0x", 26);
        assert_eq!(line.as_str(), "IO h=26 st=0x1a");
    }

    #[test]
    fn a_line_ends_with_one_line_feed() {
        let mut line = LineBuf::new();
        line.put_str("PHY ").put_u32_dec(3).put_byte(b':');
        assert_eq!(line.finish_line(), b"PHY 3:\n");
        assert_eq!(line.finish_line(), b"PHY 3:\n");
        assert_eq!(LineBuf::new().finish_line(), b"\n");
    }

    #[test]
    fn a_line_that_is_too_long_loses_its_end_and_keeps_its_line_feed() {
        let mut line = LineBuf::new();
        for _ in 0..50 {
            line.put_str("abc");
        }
        assert_eq!(line.as_str().len(), 127);
        let bytes = line.finish_line();
        assert_eq!((bytes.len(), &bytes[..4], &bytes[124..]), (128, &b"abca"[..], &b"bca\n"[..]));
    }
}
