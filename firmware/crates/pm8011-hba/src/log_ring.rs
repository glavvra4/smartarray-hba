//! The log ring of [`pm8011_proto::log`] on the side of the firmware.
//!
//! The functions keep no state: the caller holds the position, because the host can write to the ring itself. They work
//! by whole words, do not allocate and do not panic, so the handler of an exception can use them.

use core::mem::offset_of;

use pm8011_proto::log::{DEFAULT_LOG_SIZE, LOG_FLAG_WRAPPED, LOG_MAGIC, LogRingHeader};

/// The number of words in the ring with its header.
pub const RING_WORDS: usize = DEFAULT_LOG_SIZE as usize / 4;
/// The number of bytes of text in the ring.
pub const CAPACITY: u32 = DEFAULT_LOG_SIZE - LogRingHeader::SIZE as u32;

const HEADER_WORDS: usize = LogRingHeader::SIZE / 4;
const MAGIC: usize = offset_of!(LogRingHeader, magic) / 4;
const CAPACITY_WORD: usize = offset_of!(LogRingHeader, capacity) / 4;
const WRITE_POS: usize = offset_of!(LogRingHeader, write_pos) / 4;
const FLAGS: usize = offset_of!(LogRingHeader, flags) / 4;

/// The position that starts again from 0: a multiple of the capacity, so the place of the next byte does not jump.
const WRAP: u32 = (u32::MAX / CAPACITY) * CAPACITY;

// The text goes in by whole words, so the position comes to WRAP exactly.
const _: () = assert!(CAPACITY.is_multiple_of(4));

/// The [`RING_WORDS`] words of the ring, which the host reads at any time.
pub trait RingMemory {
    /// Reads a word.
    fn read(&self, index: usize) -> u32;
    /// Writes a word.
    fn write(&self, index: usize, value: u32);
    /// Makes the host see the writes before it in front of those after it.
    fn sync(&self);
}

/// Starts an empty ring. The magic comes last: the host never sees it over an old header.
///
/// Every word is written, so [`append`] never reads one that the SRAM holds from its power-on.
pub fn format(memory: &impl RingMemory) {
    for index in 0..RING_WORDS {
        memory.write(index, 0);
    }
    memory.write(CAPACITY_WORD, CAPACITY);
    memory.sync();
    memory.write(MAGIC, LOG_MAGIC);
    memory.sync();
}

/// Writes the text at a position, shows the new position to the host and returns it.
///
/// `position` is 0 or what the last call returned. The text that fills the ring for the first time sets
/// [`LOG_FLAG_WRAPPED`]: the position alone tells that only until it starts again from 0.
pub fn append(memory: &impl RingMemory, mut position: u32, mut text: &[u8]) -> u32 {
    let was_filled = position >= CAPACITY;
    let mut starts_again = false;
    while !text.is_empty() {
        let place = (position % CAPACITY) as usize;
        let (index, start) = (HEADER_WORDS + place / 4, place % 4);
        let (bytes, rest) = text.split_at(text.len().min(4 - start));
        // A whole word needs nothing of the old one.
        let mut word = if bytes.len() == 4 { [0; 4] } else { memory.read(index).to_le_bytes() };
        for (byte, value) in word[start..].iter_mut().zip(bytes) {
            *byte = *value;
        }
        memory.write(index, u32::from_le_bytes(word));
        position = position.wrapping_add(bytes.len() as u32);
        if position >= WRAP {
            position -= WRAP;
            starts_again = true;
        }
        text = rest;
    }
    memory.sync();
    memory.write(WRITE_POS, position);
    memory.sync();
    if starts_again || (!was_filled && position >= CAPACITY) {
        set_flags(memory, LOG_FLAG_WRAPPED);
    }
    position
}

/// Sets bits of [`LogRingHeader::flags`].
pub fn set_flags(memory: &impl RingMemory, flags: u32) {
    memory.write(FLAGS, memory.read(FLAGS) | flags);
    memory.sync();
}

#[cfg(test)]
mod tests {
    extern crate std;

    use core::cell::RefCell;
    use std::string::String;
    use std::vec;
    use std::vec::Vec;

    use pm8011_proto::log::{LOG_FLAG_WRAPPED, LOG_MAGIC, LogRingHeader, extract_log};

    use super::{CAPACITY, RING_WORDS, RingMemory, WRAP, append, format, set_flags};

    /// The words of the ring and the indices of the writes between two calls of `sync`.
    struct MockMemory {
        words: RefCell<Vec<u32>>,
        writes: RefCell<Vec<Vec<usize>>>,
    }

    impl MockMemory {
        /// Returns a formatted ring over memory with old contents.
        fn formatted() -> Self {
            let memory = Self { words: RefCell::new(vec![0xeeee_eeee; RING_WORDS]), writes: RefCell::default() };
            format(&memory);
            *memory.writes.borrow_mut() = vec![Vec::new()];
            memory
        }

        fn header(&self) -> LogRingHeader {
            let words = self.words.borrow();
            LogRingHeader { magic: words[0], capacity: words[1], write_pos: words[2], flags: words[3] }
        }

        /// Returns the text as the host gets it.
        fn text(&self) -> String {
            let data: Vec<u8> = self.words.borrow()[4..].iter().flat_map(|word| word.to_le_bytes()).collect();
            let mut out = vec![0; data.len()];
            let len = extract_log(&self.header(), &data, &mut out);
            out.truncate(len);
            String::from_utf8(out).unwrap()
        }
    }

    impl RingMemory for MockMemory {
        fn read(&self, index: usize) -> u32 {
            self.words.borrow()[index]
        }

        fn write(&self, index: usize, value: u32) {
            self.words.borrow_mut()[index] = value;
            if let Some(group) = self.writes.borrow_mut().last_mut() {
                group.push(index);
            }
        }

        fn sync(&self) {
            self.writes.borrow_mut().push(Vec::new());
        }
    }

    #[test]
    fn a_new_ring_has_a_valid_header_and_no_text() {
        let memory = MockMemory::formatted();
        let expected = LogRingHeader { magic: LOG_MAGIC, capacity: 8176, write_pos: 0, flags: 0 };
        assert_eq!((memory.header(), memory.text().as_str()), (expected, ""));
        assert!(memory.words.borrow()[4..].iter().all(|word| *word == 0));
    }

    #[test]
    fn the_host_reads_the_text_however_it_was_split() {
        let memory = MockMemory::formatted();
        let mut position = 0;
        for piece in ["a", "", "bcdefgh", "ij", "klmnopqrstu", "v\n"] {
            position = append(&memory, position, piece.as_bytes());
        }
        assert_eq!((position, memory.header().write_pos), (23, 23));
        assert_eq!(memory.text(), "abcdefghijklmnopqrstuv\n");
    }

    #[test]
    fn a_ring_that_was_filled_is_full_after_the_position_has_started_again() {
        let memory = MockMemory::formatted();
        let position = append(&memory, 0, &[b'.'; CAPACITY as usize - 1]);
        assert_eq!(memory.header().flags, 0);
        append(&memory, position, b".");
        assert_eq!(memory.header().flags, LOG_FLAG_WRAPPED);
        // The position starts again after the first byte.
        let position = append(&memory, WRAP - 1, &[b'x'; 41]);
        assert_eq!((position, memory.header().write_pos), (40, 40));
        assert_eq!(memory.header().flags, LOG_FLAG_WRAPPED);
        let text = memory.text();
        assert_eq!(text.len(), CAPACITY as usize);
        assert!(text.ends_with(&"x".repeat(41)), "{text}");
        assert_eq!(text.matches('x').count(), 41);
    }

    #[test]
    fn a_full_ring_keeps_the_newest_text() {
        let memory = MockMemory::formatted();
        let mut position = 0;
        let mut all = String::new();
        for line in 0..1000 {
            let line = std::format!("line {line}\n");
            position = append(&memory, position, line.as_bytes());
            all.push_str(&line);
        }
        assert!(all.len() > CAPACITY as usize);
        assert_eq!(position as usize, all.len());
        assert_eq!(memory.text(), all[all.len() - CAPACITY as usize..]);
    }

    #[test]
    fn a_text_longer_than_the_ring_leaves_its_end() {
        let memory = MockMemory::formatted();
        let text: String = ('a'..='z').cycle().take(CAPACITY as usize + 5).collect();
        append(&memory, 0, text.as_bytes());
        assert_eq!(memory.text(), text[5..]);
    }

    #[test]
    fn the_position_is_shown_after_the_text_and_wraps_around() {
        let memory = MockMemory::formatted();
        assert_eq!(append(&memory, 0xffff_ffde, b"abcd"), 2);
        let writes = memory.writes.borrow();
        // The last word of the text, the first one, the position, the flags.
        assert_eq!(*writes, [vec![2047_usize, 4], vec![2], vec![3], vec![]]);
    }

    #[test]
    fn the_flags_add_up() {
        let memory = MockMemory::formatted();
        set_flags(&memory, 1);
        set_flags(&memory, 2);
        assert_eq!(memory.header().flags, 3);
    }
}
