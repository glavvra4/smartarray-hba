//! The log ring of [`pm8011_proto::log`] on the side of the firmware.
//!
//! The functions keep no state: the caller holds the position, because the host can write to the ring itself. They work
//! by whole words, do not allocate and do not panic, so the handler of an exception can use them.

use core::fmt::{self, Write as _};
use core::mem::offset_of;

use pm8011_proto::log::{DEFAULT_LOG_SIZE, LOG_MAGIC, LogRingHeader};

/// The number of words in the ring with its header.
pub const RING_WORDS: usize = DEFAULT_LOG_SIZE as usize / 4;
/// The number of bytes of text in the ring.
pub const CAPACITY: u32 = DEFAULT_LOG_SIZE - LogRingHeader::SIZE as u32;

const HEADER_WORDS: usize = LogRingHeader::SIZE / 4;
const MAGIC: usize = offset_of!(LogRingHeader, magic) / 4;
const CAPACITY_WORD: usize = offset_of!(LogRingHeader, capacity) / 4;
const WRITE_POS: usize = offset_of!(LogRingHeader, write_pos) / 4;
const FLAGS: usize = offset_of!(LogRingHeader, flags) / 4;

// A position that wraps around at 2^32 stays aligned with the words.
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
pub fn append(memory: &impl RingMemory, mut position: u32, mut text: &[u8]) -> u32 {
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
        text = rest;
    }
    memory.sync();
    memory.write(WRITE_POS, position);
    memory.sync();
    position
}

/// Writes a line and its end at a position, as [`append`] does, and returns the new position.
pub fn append_line(memory: &impl RingMemory, position: u32, line: fmt::Arguments<'_>) -> u32 {
    let mut writer = LineWriter { memory, position };
    // The ring takes any text; only a value that cannot be formatted fails, and it leaves the line short.
    let _ = writer.write_fmt(line);
    append(memory, writer.position, b"\n")
}

/// The ring as the target of a formatted text.
struct LineWriter<'a, M> {
    memory: &'a M,
    position: u32,
}

impl<M: RingMemory> fmt::Write for LineWriter<'_, M> {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        self.position = append(self.memory, self.position, text.as_bytes());
        Ok(())
    }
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

    use pm8011_proto::log::{LOG_MAGIC, LogRingHeader, extract_log};

    use super::{CAPACITY, RING_WORDS, RingMemory, append, append_line, format, set_flags};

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
    fn a_formatted_line_goes_on_from_the_position() {
        let memory = MockMemory::formatted();
        let position = append(&memory, 0, b"HBA\n");
        assert_eq!(append_line(&memory, position, format_args!("PHY {}: {}", 3, "down")), 16);
        assert_eq!((memory.header().write_pos, memory.text().as_str()), (16, "HBA\nPHY 3: down\n"));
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
        assert_eq!(append(&memory, u32::MAX - 1, b"abcd"), 2);
        let writes = memory.writes.borrow();
        assert!(!writes[0].contains(&2) && writes[0].len() == 2, "{writes:?}");
        assert_eq!(writes[1..], [vec![2_usize], vec![]]);
    }

    #[test]
    fn the_flags_add_up() {
        let memory = MockMemory::formatted();
        set_flags(&memory, 1);
        set_flags(&memory, 2);
        assert_eq!(memory.header().flags, 3);
    }
}
