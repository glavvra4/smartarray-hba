//! The text convention of a serial console.

/// Gives the bytes of the text to `put` with a carriage return before every line feed.
pub fn crlf(text: &[u8], put: &mut dyn FnMut(u8)) {
    for byte in text {
        if *byte == b'\n' {
            put(b'\r');
        }
        put(*byte);
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::crlf;

    #[test]
    fn a_carriage_return_precedes_every_line_feed() {
        let mut sent = Vec::new();
        crlf(b"a\n\nb", &mut |byte| sent.push(byte));
        assert_eq!(sent, *b"a\r\n\r\nb");
    }
}
