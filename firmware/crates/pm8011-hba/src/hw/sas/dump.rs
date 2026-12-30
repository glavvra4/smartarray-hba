//! The words of the hardware as lines of the log.

use pm8011_boot::line::LineBuf;
use pm8011_pac::mmio::ReadWrite;

use crate::hw::log;

/// Logs two hexadecimal numbers with their labels.
#[inline(never)]
pub(super) fn log_pair(first_label: &str, first: u32, second_label: &str, second: u32) {
    log::event(LineBuf::new().put_hex_field(first_label, first).put_hex_field(second_label, second));
}

/// Logs the first `count` words of an entry of the IOST or the ITCT.
pub(super) fn log_entry(table: &str, index: u16, entry: &[ReadWrite<u32>], count: usize) {
    let mut words = [0u32; 5];
    let n = count.min(entry.len()).min(words.len());
    for i in 0..n {
        words[i] = entry[i].read();
    }
    log_hex_words(table, u32::from(index), &words[..n]);
}

/// Logs `<tag><id>: <w0> <w1> ...` in compact hex.
#[inline(never)]
pub(super) fn log_hex_words(tag: &str, id: u32, words: &[u32]) {
    let mut line = LineBuf::new();
    line.put_dec_field(tag, id).put_byte(b':');
    for &word in words {
        line.put_hex_field(" ", word);
    }
    log::event(&mut line);
}
