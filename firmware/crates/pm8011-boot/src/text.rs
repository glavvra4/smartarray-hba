//! The text convention of a serial console.

/// Returns the bytes of the text with a carriage return before every line feed.
pub fn crlf(text: &str) -> impl Iterator<Item = u8> {
    text.bytes().flat_map(|byte| (byte == b'\n').then_some(b'\r').into_iter().chain([byte]))
}

#[cfg(test)]
mod tests {
    use super::crlf;

    #[test]
    fn a_carriage_return_precedes_every_line_feed() {
        assert!(crlf("a\n\nb").eq(*b"a\r\n\r\nb"));
    }
}
