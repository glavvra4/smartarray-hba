//! The geometry of the primary caches, decoded from `CP0 Config1`.
//!
//! The assembly of `src/firmware/start.rs` decodes the same fields by itself, because it runs before there is a stack.

/// The geometry of a cache.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CacheGeometry {
    /// The size of a line in bytes, a power of two.
    pub line: u32,
    /// The number of sets per way.
    pub sets: u32,
    /// The number of ways.
    pub ways: u32,
}

impl CacheGeometry {
    /// Returns the geometry of the instruction cache, or `None` when there is none.
    pub const fn instruction(config1: u32) -> Option<Self> {
        Self::from_fields((config1 >> 22) & 7, (config1 >> 19) & 7, (config1 >> 16) & 7)
    }

    /// Returns the geometry of the data cache, or `None` when there is none.
    pub const fn data(config1: u32) -> Option<Self> {
        Self::from_fields((config1 >> 13) & 7, (config1 >> 10) & 7, (config1 >> 7) & 7)
    }

    /// Returns the size of the cache in bytes.
    pub const fn size(self) -> u32 {
        self.line * self.sets * self.ways
    }

    const fn from_fields(sets: u32, line: u32, ways: u32) -> Option<Self> {
        match line {
            0 => None,
            _ => Some(Self { line: 2 << line, sets: 64 << sets, ways: ways + 1 }),
        }
    }
}

/// Returns the first address of every line that the range touches; `line` is a power of two.
///
/// The range does not wrap around the address space.
pub fn lines(start: u32, length: u32, line: u32) -> impl Iterator<Item = u32> {
    let first = start & !(line - 1);
    let count = if length == 0 { 0 } else { (start - first + length).div_ceil(line) };
    (0..count).map(move |index| first + index * line)
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::{CacheGeometry, lines};

    #[test]
    fn the_caches_are_decoded_from_their_own_fields() {
        // I$: 256 sets, 32 bytes, 4 ways. D$: 128 sets, 16 bytes, 2 ways.
        let config1 = (2 << 22) | (4 << 19) | (3 << 16) | (1 << 13) | (3 << 10) | (1 << 7);
        let instruction = CacheGeometry::instruction(config1).unwrap();
        assert_eq!(instruction, CacheGeometry { line: 32, sets: 256, ways: 4 });
        assert_eq!(instruction.size(), 0x8000);
        assert_eq!(CacheGeometry::data(config1), Some(CacheGeometry { line: 16, sets: 128, ways: 2 }));
    }

    #[test]
    fn a_line_field_of_zero_means_no_cache() {
        assert_eq!((CacheGeometry::instruction(0x7 << 22), CacheGeometry::data(0x7 << 13)), (None, None));
    }

    #[test]
    fn every_touched_line_is_visited_once() {
        let visited = |start, length| lines(start, length, 32).collect::<Vec<_>>();
        assert!(visited(0x11f, 0).is_empty());
        assert_eq!(visited(0x11f, 1), [0x100]);
        assert_eq!(visited(0x11f, 2), [0x100, 0x120]);
        assert_eq!(visited(0x100, 0x40), [0x100, 0x120]);
    }
}
