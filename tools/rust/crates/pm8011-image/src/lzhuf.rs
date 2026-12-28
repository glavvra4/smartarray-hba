//! LZHUF (Haruyasu Yoshizaki, 1989), the codec of the `CPQ_LZH` containers: LZSS over a window of 4096 bytes whose
//! literals and match lengths go through an adaptive Huffman code, and match distances through a fixed prefix code.
//!
//! The packer and the unpacker change [`Tree`] in lockstep, so both use the same type and nothing else touches it.

use crate::{Error, MAX_UNPACKED_SIZE};

/// The size of the window.
const N: usize = 4096;
/// The longest match.
const F: usize = 60;
/// A match is longer than this.
const THRESHOLD: usize = 2;
/// The number of symbols: 256 literals and the match lengths.
const N_CHAR: usize = 256 - THRESHOLD + F;
/// The number of tree nodes.
const T: usize = N_CHAR * 2 - 1;
/// The root of the tree.
const R: usize = T - 1;
/// The root frequency at which the tree is rebuilt with halved frequencies.
const MAX_FREQ: u32 = 0x8000;
/// The symbol of a match of length zero, were there one.
const LENGTH_BASE: usize = 255 - THRESHOLD;
/// The number of low distance bits, stored as they are.
const LOW_BITS: usize = 6;

/// The fixed code of the upper six bits of a distance.
struct DistanceCode {
    /// The code of each value, aligned to the top of the byte.
    code: [u8; 64],
    /// The code length of each value.
    length: [u8; 64],
    /// The value whose code starts the byte.
    value: [u8; 256],
}

/// The code lengths grow with the value; the codes of one length are consecutive.
const DISTANCE: DistanceCode = {
    let mut table = DistanceCode { code: [0; 64], length: [0; 64], value: [0; 256] };
    let mut prefix = 0;
    let mut value = 0;
    while value < 64 {
        let length = match value {
            0 => 3,
            1..4 => 4,
            4..12 => 5,
            12..24 => 6,
            24..48 => 7,
            _ => 8,
        };
        table.code[value] = prefix as u8;
        table.length[value] = length;
        let end = prefix + (1 << (8 - length));
        while prefix < end {
            table.value[prefix] = value as u8;
            prefix += 1;
        }
        value += 1;
    }
    table
};

/// The adaptive Huffman tree. Nodes are sorted by frequency, siblings are neighbours, the first at an even index.
struct Tree {
    /// The frequency of each node, then a sentinel above all of them.
    freq: [u32; T + 1],
    /// The first child of each node, or `T` plus the symbol of a leaf.
    son: [usize; T],
    /// The parent of each node, then the leaf of each symbol.
    parent: [usize; T + N_CHAR],
}

impl Tree {
    fn new() -> Self {
        let mut tree = Self { freq: [0; T + 1], son: [0; T], parent: [0; T + N_CHAR] };
        for symbol in 0..N_CHAR {
            tree.freq[symbol] = 1;
            tree.son[symbol] = symbol + T;
            tree.parent[symbol + T] = symbol;
        }
        for node in N_CHAR..T {
            let child = (node - N_CHAR) * 2;
            tree.freq[node] = tree.freq[child] + tree.freq[child + 1];
            tree.son[node] = child;
            tree.parent[child] = node;
            tree.parent[child + 1] = node;
        }
        tree.freq[T] = u32::MAX;
        tree
    }

    /// Halves the frequencies of the leaves and builds the tree over them anew.
    fn rebuild(&mut self) {
        let mut leaves = 0;
        for node in 0..T {
            if self.son[node] >= T {
                self.freq[leaves] = self.freq[node].div_ceil(2);
                self.son[leaves] = self.son[node];
                leaves += 1;
            }
        }
        for node in N_CHAR..T {
            let child = (node - N_CHAR) * 2;
            let freq = self.freq[child] + self.freq[child + 1];
            // After the nodes of the same frequency: the order is part of the format.
            let at = self.freq[..node].partition_point(|&other| other <= freq);
            self.freq.copy_within(at..node, at + 1);
            self.freq[at] = freq;
            self.son.copy_within(at..node, at + 1);
            self.son[at] = child;
        }
        for node in 0..T {
            self.adopt(node);
        }
    }

    /// Points the children of `node`, or the leaf of its symbol, back at it.
    fn adopt(&mut self, node: usize) {
        let son = self.son[node];
        self.parent[son] = node;
        if son < T {
            self.parent[son + 1] = node;
        }
    }

    /// Counts one more `symbol`, swapping nodes to keep them sorted.
    fn update(&mut self, symbol: usize) {
        if self.freq[R] == MAX_FREQ {
            self.rebuild();
        }
        let mut node = self.parent[symbol + T];
        loop {
            self.freq[node] += 1;
            let freq = self.freq[node];
            let mut last = node;
            while freq > self.freq[last + 1] {
                last += 1;
            }
            if last != node {
                self.freq.swap(node, last);
                self.son.swap(node, last);
                self.adopt(node);
                self.adopt(last);
                node = last;
            }
            if node == R {
                return;
            }
            node = self.parent[node];
        }
    }
}

struct BitReader<'a> {
    bytes: &'a [u8],
    /// The number of bits read.
    position: usize,
}

impl BitReader<'_> {
    fn bit(&mut self) -> Option<usize> {
        let byte = self.bytes.get(self.position / 8)?;
        let bit = byte >> (7 - self.position % 8) & 1;
        self.position += 1;
        Some(usize::from(bit))
    }

    fn bits(&mut self, count: usize) -> Option<usize> {
        (0..count).try_fold(0, |value, _| Some(value << 1 | self.bit()?))
    }

    fn symbol(&mut self, tree: &mut Tree) -> Option<usize> {
        let mut node = tree.son[R];
        while node < T {
            node = tree.son[node + self.bit()?];
        }
        tree.update(node - T);
        Some(node - T)
    }

    /// Returns how far before the previous byte a match starts.
    fn distance(&mut self) -> Option<usize> {
        // The shortest code and the low bits take nine bits, so eight are always there to look the code up.
        let prefix = self.bits(8)?;
        let value = usize::from(DISTANCE.value[prefix]);
        let rest = usize::from(DISTANCE.length[value]) + LOW_BITS - 8;
        let low = (prefix << rest | self.bits(rest)?) & ((1 << LOW_BITS) - 1);
        Some(value << LOW_BITS | low)
    }
}

/// Returns the `expected_len` bytes unpacked from the start of `input` and the length of the stream in bytes.
///
/// The stream does not mark its end, so `input` may go on after it.
///
/// # Errors
///
/// - [`Error::UnpackedSizeTooLarge`] when `expected_len` is above [`MAX_UNPACKED_SIZE`];
/// - [`Error::TruncatedStream`] when the input ends before the data;
/// - [`Error::OutputOverrun`] when a match runs past `expected_len`.
pub fn decompress(input: &[u8], expected_len: usize) -> Result<(Vec<u8>, usize), Error> {
    if expected_len > MAX_UNPACKED_SIZE {
        return Err(Error::UnpackedSizeTooLarge { size: expected_len });
    }
    let mut out = Vec::with_capacity(expected_len);
    let mut tree = Tree::new();
    let mut reader = BitReader { bytes: input, position: 0 };
    while out.len() < expected_len {
        let unpacked = out.len();
        let symbol = reader.symbol(&mut tree).ok_or(Error::TruncatedStream { unpacked })?;
        if let Ok(literal) = u8::try_from(symbol) {
            out.push(literal);
            continue;
        }
        let distance = reader.distance().ok_or(Error::TruncatedStream { unpacked })? + 1;
        let length = symbol - LENGTH_BASE;
        if length > expected_len - out.len() {
            return Err(Error::OutputOverrun { expected: expected_len });
        }
        for _ in 0..length {
            // The window starts filled with spaces.
            let byte = out.len().checked_sub(distance).map_or(b' ', |source| out[source]);
            out.push(byte);
        }
    }
    Ok((out, reader.position.div_ceil(8)))
}

#[derive(Default)]
struct BitWriter {
    bytes: Vec<u8>,
    /// The number of bits written.
    position: usize,
}

impl BitWriter {
    fn bit(&mut self, bit: usize) {
        if self.position.is_multiple_of(8) {
            self.bytes.push(0);
        }
        if let Some(last) = self.bytes.last_mut() {
            *last |= u8::from(bit & 1 == 1) << (7 - self.position % 8);
        }
        self.position += 1;
    }

    fn bits(&mut self, value: usize, count: usize) {
        for shift in (0..count).rev() {
            self.bit(value >> shift);
        }
    }

    fn symbol(&mut self, tree: &mut Tree, symbol: usize) {
        // A code fits any `usize`: it is at most 21 bits long. The brother of a parent weighs no less than the child,
        // so the frequencies on the way up grow at least as the Fibonacci numbers 1, 2, 3, 5, …, and the root, at most
        // `MAX_FREQ`, is below the one after 21 steps, 46368.
        let (mut code, mut length) = (0, 0);
        let mut node = tree.parent[symbol + T];
        while node != R {
            // Siblings differ in the lowest bit of the index. The bit next to the root goes out first.
            code |= (node & 1) << length;
            length += 1;
            node = tree.parent[node];
        }
        self.bits(code, length);
        tree.update(symbol);
    }

    fn distance(&mut self, distance: usize) {
        let value = distance >> LOW_BITS;
        let length = usize::from(DISTANCE.length[value]);
        self.bits(usize::from(DISTANCE.code[value]) >> (8 - length), length);
        self.bits(distance, LOW_BITS);
    }
}

/// The positions of the input by a hash of their first three bytes, latest first.
struct MatchFinder<'a> {
    input: &'a [u8],
    /// The latest position of each hash.
    head: Vec<Option<usize>>,
    /// The previous position of the same hash, by position modulo the window.
    previous: Vec<Option<usize>>,
}

/// A repetition of earlier data.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Match {
    length: usize,
    /// How far before the match its source starts, 1 for the previous byte.
    distance: usize,
}

impl<'a> MatchFinder<'a> {
    const HASH_BITS: u32 = 14;
    /// As in the original packer, a match never starts in the part of the ring its look-ahead overwrites.
    const MAX_DISTANCE: usize = N - F;

    fn new(input: &'a [u8]) -> Self {
        Self { input, head: vec![None; 1 << Self::HASH_BITS], previous: vec![None; N] }
    }

    fn hash(&self, at: usize) -> Option<usize> {
        let [a, b, c] = crate::read::array(self.input, at)?;
        let hash = u32::from_le_bytes([a, b, c, 0]).wrapping_mul(0x9e37_79b1) >> (32 - Self::HASH_BITS);
        Some(hash as usize)
    }

    fn insert(&mut self, at: usize) {
        if let Some(hash) = self.hash(at) {
            self.previous[at % N] = self.head[hash].replace(at);
        }
    }

    /// Returns the longest match at `at` in the whole window, the nearest among equals.
    ///
    /// The spaces the window starts with are not looked at: only an input that starts with a run of them would gain.
    fn longest(&self, at: usize) -> Option<Match> {
        let limit = F.min(self.input.len() - at);
        let mut best = None;
        let mut best_length = THRESHOLD;
        let mut candidate = self.head[self.hash(at)?];
        while let Some(start) = candidate.filter(|start| at - start <= Self::MAX_DISTANCE) {
            // A longer match has the byte after the best one, and most candidates do not: the walk over a long chain
            // stays cheap. The byte is there, as the best match is below the limit.
            if self.input[start + best_length] == self.input[at + best_length] {
                let length = (0..limit).take_while(|i| self.input[start + i] == self.input[at + i]).count();
                if length > best_length {
                    best_length = length;
                    best = Some(Match { length, distance: at - start });
                }
                if length == limit {
                    break;
                }
            }
            candidate = self.previous[start % N];
        }
        best
    }
}

/// What the packer does with a match when the next position has a longer one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Parsing {
    /// Takes the match, as the original packer.
    Greedy,
    /// Writes one literal and takes the longer match.
    Lazy,
}

/// Returns the compressed stream of `input`, which [`decompress`] unpacks given the length of `input`.
///
/// The input is packed with both kinds of [`Parsing`], and the shorter stream is returned: the lazy one is usually
/// shorter, but the adaptive code gives no guarantee of it.
///
/// # Errors
///
/// [`Error::UnpackedSizeTooLarge`] when the input is above [`MAX_UNPACKED_SIZE`].
pub fn compress(input: &[u8]) -> Result<Vec<u8>, Error> {
    if input.len() > MAX_UNPACKED_SIZE {
        return Err(Error::UnpackedSizeTooLarge { size: input.len() });
    }
    let (greedy, lazy) = (pack(input, Parsing::Greedy), pack(input, Parsing::Lazy));
    Ok(if lazy.len() < greedy.len() { lazy } else { greedy })
}

fn pack(input: &[u8], parsing: Parsing) -> Vec<u8> {
    let mut tree = Tree::new();
    let mut writer = BitWriter::default();
    let mut finder = MatchFinder::new(input);
    let mut at = 0;
    let mut current = finder.longest(at);
    while let Some(literal) = input.get(at) {
        finder.insert(at);
        let longer = match (parsing, current) {
            (Parsing::Lazy, Some(found)) if found.length < F => {
                finder.longest(at + 1).filter(|next| next.length > found.length)
            }
            _ => None,
        };
        match current {
            Some(Match { length, distance }) if longer.is_none() => {
                writer.symbol(&mut tree, LENGTH_BASE + length);
                writer.distance(distance - 1);
                for position in at + 1..at + length {
                    finder.insert(position);
                }
                at += length;
                current = finder.longest(at);
            }
            _ => {
                writer.symbol(&mut tree, usize::from(*literal));
                at += 1;
                current = longer.or_else(|| finder.longest(at));
            }
        }
    }
    writer.bytes
}

#[cfg(test)]
mod tests {
    use super::{BitReader, BitWriter, LENGTH_BASE, Parsing, Tree, compress, decompress, pack};
    use crate::{Error, MAX_UNPACKED_SIZE};

    /// Returns `length` bytes of the xorshift32 generator.
    fn noise(length: usize) -> Vec<u8> {
        let mut state = 0x2545_f491_u32;
        let mut next = || {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            (state >> 24) as u8
        };
        (0..length).map(|_| next()).collect()
    }

    /// Returns bytes like those of a firmware file: a header, code of 32-bit words where a few instructions with a few
    /// registers prevail and short sequences come again, a table of addresses, zeros.
    fn program(length: usize) -> Vec<u8> {
        let mut bytes = b"\x7fELF\x01\x01\x01\0\0\0\0\0\0\0\0\0".to_vec();
        for [kind, registers, low, high] in noise(length * 2 / 3).as_chunks().0 {
            let word = match kind {
                0..60 => 0x8fa0_0000 | u32::from(registers & 7) << 16 | u32::from(low & 0x7c),
                60..100 => 0xafa0_0000 | u32::from(registers & 7) << 16 | u32::from(low & 0x7c),
                100..150 => 0x2400_0000 | u32::from(registers & 0x63) << 16 | u32::from(low & 0x1f),
                150..180 => 0x0c02_0000 | u32::from(*low) << 4,
                180..200 => 0x0000_0021 | u32::from(*registers) << 11,
                200..240 => {
                    // The sequence that came some words before, as in the next function.
                    let start = bytes.len().saturating_sub(16 + usize::from(*low) * 8);
                    let end = bytes.len().min(start + 8 + usize::from(high & 0x1c));
                    bytes.extend_from_within(start..end);
                    0
                }
                _ => u32::from_le_bytes([*kind, *registers, *low, *high]),
            };
            bytes.extend_from_slice(&word.to_le_bytes());
        }
        for index in 0..256_u32 {
            bytes.extend_from_slice(&(0x9c60_0000 + index * 0x34).to_le_bytes());
        }
        bytes.resize(length, 0);
        bytes
    }

    #[test]
    fn a_packed_input_unpacks_to_itself() {
        let text = b"PMC ILA: ILA version: 02.31\n".repeat(700);
        // Runs of noise repeated at every distance around the edge of the window, 3 to 100 bytes long.
        let mut far = noise(4200);
        for i in 0..200 {
            let start = far.len() - (3940 + i);
            far.extend_from_within(start..start + 3 + i % 98);
        }
        let cases: [(&str, Vec<u8>); 8] = [
            ("empty", Vec::new()),
            ("one byte", b"a".to_vec()),
            ("too short for a match", b"aa".to_vec()),
            ("one run longer than the longest match", vec![0; 200]),
            ("text longer than the window", text),
            ("matches around the edge of the window", far),
            // Over 0x8000 symbols: the tree is rebuilt, more than once.
            ("noise", noise(100_000)),
            ("skewed noise", noise(200_000).into_iter().map(|byte| byte & byte >> 3).collect()),
        ];
        for (case, input) in cases {
            assert_round_trip(&input, case);
        }
    }

    fn assert_round_trip(input: &[u8], case: &str) {
        for (kind, packed) in [
            ("greedy", pack(input, Parsing::Greedy)),
            ("lazy", pack(input, Parsing::Lazy)),
            ("the shorter", compress(input).unwrap()),
        ] {
            let unpacked = decompress(&packed, input.len());
            assert!(unpacked.is_ok_and(|(data, length)| data == input && length == packed.len()), "{case}: {kind}");
        }
    }

    #[test]
    fn an_input_of_any_kind_and_length_unpacks_to_itself() {
        type Generator = fn(usize) -> Vec<u8>;
        let kinds: [(&str, Generator); 5] = [
            ("noise", noise),
            ("zeros", |length| vec![0; length]),
            ("spaces, as the window starts", |length| vec![b' '; length]),
            ("a short period", |length| b"abcab".iter().copied().cycle().take(length).collect()),
            ("a program", program),
        ];
        for (kind, generate) in kinds {
            // The longest match and the window, one less and one more among them.
            for length in [0, 1, 2, 3, 4, 59, 60, 61, 4035, 4036, 4037, 4095, 4096, 4097, 65_536] {
                assert_round_trip(&generate(length), &format!("{kind}, {length} B"));
            }
        }
    }

    #[test]
    fn a_longer_match_at_the_next_byte_is_taken() {
        // At the end "abc" matches, and "bcdefgh" one byte later.
        let input = b"abc-bcdefgh-abcdefgh";
        let (greedy, lazy) = (pack(input, Parsing::Greedy), pack(input, Parsing::Lazy));
        assert!(lazy.len() < greedy.len(), "{} and {}", lazy.len(), greedy.len());
        assert!(compress(input) == Ok(lazy));
    }

    #[test]
    fn the_stream_is_shorter_than_the_greedy_one_for_a_program_and_never_longer() {
        let input = program(65_536);
        let (greedy, best) = (pack(&input, Parsing::Greedy).len(), compress(&input).unwrap().len());
        assert!(best < greedy, "{best} and {greedy}");

        // One of the rare inputs whose lazy stream is the longer one.
        let input: Vec<u8> = noise(112).iter().map(|byte| byte & 0x11).collect();
        let (greedy, lazy) = (pack(&input, Parsing::Greedy), pack(&input, Parsing::Lazy));
        assert!(greedy.len() < lazy.len(), "{} and {}", greedy.len(), lazy.len());
        assert!(compress(&input) == Ok(greedy));
    }

    #[test]
    fn a_match_may_start_in_the_spaces_before_the_data() {
        let (mut tree, mut writer) = (Tree::new(), BitWriter::default());
        writer.symbol(&mut tree, usize::from(b'a'));
        // From two bytes before the data, through the first byte, into the match itself.
        writer.symbol(&mut tree, LENGTH_BASE + 4);
        writer.distance(3 - 1);
        // The farthest distance the format has.
        writer.symbol(&mut tree, LENGTH_BASE + 3);
        writer.distance(4096 - 1);
        let length = writer.bytes.len();
        assert_eq!(decompress(&writer.bytes, 8), Ok((b"a  a    ".to_vec(), length)));
    }

    #[test]
    fn a_code_longer_than_two_bytes_is_written_whole() {
        // Counts that grow as the Fibonacci numbers, from the sum of the other symbols on, make a deep tree.
        let mut tree = Tree::new();
        let (mut count, mut next) = (290, 400);
        for symbol in 0..9 {
            for _ in 0..count {
                tree.update(symbol);
            }
            (count, next) = (next, count + next);
        }
        let mut reader_tree = Tree { ..tree };
        let mut writer = BitWriter::default();
        writer.symbol(&mut tree, 300);
        assert_eq!(writer.position, 18);
        let mut reader = BitReader { bytes: &writer.bytes, position: 0 };
        assert_eq!((reader.symbol(&mut reader_tree), reader.position), (Some(300), 18));
    }

    #[test]
    fn a_stream_of_the_stock_packer_is_unpacked() {
        // The start of the stream of the stock `aap1.mem`, an ELF header.
        let stream = [0x0b, 0xe8, 0xf6, 0x3a, 0x58, 0xdc, 0x1b, 0xf8, 0xc9, 0x10, 0x06, 0x3a, 0xfb, 0x29, 0x76];
        let expected = b"\x7fELF\x01\x01\x01\0\0\0\0\0\0\0\0\0";
        assert_eq!(decompress(&stream, 16).map(|(data, _)| data).as_deref(), Ok(expected.as_slice()));
    }

    #[test]
    fn repeated_data_is_packed_as_matches() {
        // 100 matches of 60 bytes at 9 bits of distance and a few of length; literals alone take over 700 bytes.
        let length = compress(&[0; 6000]).unwrap().len();
        assert!(length < 200, "{length}");
    }

    #[test]
    fn the_code_stays_the_same_after_the_tree_is_rebuilt() {
        // The digest was taken from the packer whose tree unpacks all eight segments of the stock image.
        let digest = crate::sha256(&pack(&noise(100_000), Parsing::Greedy));
        assert_eq!(digest[..4], [0xeb, 0x00, 0x75, 0x49]);
    }

    #[test]
    fn a_cut_stream_is_refused() {
        let packed = compress(b"abcdefgh").unwrap();
        assert_eq!(decompress(&packed[..4], 8), Err(Error::TruncatedStream { unpacked: 3 }));
        assert_eq!(decompress(&[], 1), Err(Error::TruncatedStream { unpacked: 0 }));
    }

    #[test]
    fn a_match_past_the_expected_size_is_refused() {
        let packed = compress(&[b'a'; 20]).unwrap();
        assert_eq!(decompress(&packed, 19), Err(Error::OutputOverrun { expected: 19 }));
    }

    #[test]
    fn an_unpacked_size_above_the_limit_is_refused() {
        let size = MAX_UNPACKED_SIZE + 1;
        assert_eq!(decompress(&[], size), Err(Error::UnpackedSizeTooLarge { size }));
        assert_eq!(compress(&vec![0; size]), Err(Error::UnpackedSizeTooLarge { size }));
    }
}
