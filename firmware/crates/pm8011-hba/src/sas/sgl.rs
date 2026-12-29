//! The lists of the data of a command (SGL) and the references the hardware finds them by (BST).
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 7.8. An entry of the host is an entry of the hardware, so a checked list
//! is copied to the DDR2 as it is.

use pm8011_proto::queue::{MAX_SGL_ENTRIES, SglEntry};

use crate::identity::AddressLimit;

/// The size of a list in bytes.
pub const LIST_SIZE: usize = MAX_SGL_ENTRIES as usize * SglEntry::SIZE;
/// The number of lists in the DDR2; a command that finds none has to wait.
pub const LIST_COUNT: usize = 256;
/// The mask of a DDR2 address in a reference.
const DDR_MASK: u32 = 0x3fff_ffff;

/// A list of the host that keeps to the protocol.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SglList<'a> {
    raw: &'a [[u8; SglEntry::SIZE]],
}

impl<'a> SglList<'a> {
    /// Checks a list for the length of the data, `None` when it breaks a rule of the protocol (5.1).
    ///
    /// An address of all ones is refused with every other range that goes past the limit.
    pub fn parse(raw: &'a [u8], data_len: u32, limit: AddressLimit) -> Option<Self> {
        let (raw, rest) = raw.as_chunks::<{ SglEntry::SIZE }>();
        if raw.is_empty() || !rest.is_empty() || raw.len() > usize::from(MAX_SGL_ENTRIES) {
            return None;
        }
        let mut total = 0;
        for (index, raw_entry) in raw.iter().enumerate() {
            let entry = SglEntry::from_bytes(raw_entry);
            let address = address(&entry);
            let flags = if index + 1 == raw.len() { SglEntry::LAST } else { 0 };
            let has_length = (1..=SglEntry::MAX_LEN).contains(&entry.len);
            if entry.flags != flags || !has_length || !limit.reaches(address, u64::from(entry.len)) {
                return None;
            }
            // 64 entries of 24 bits do not overflow.
            total += entry.len;
        }
        (total == data_len).then_some(Self { raw })
    }

    /// Returns the address of the data when it is in one piece: the hardware needs no list then.
    pub fn single(&self) -> Option<u64> {
        match self.raw {
            [entry] => Some(address(&SglEntry::from_bytes(entry))),
            _ => None,
        }
    }

    /// Returns the words of the list.
    pub fn words(&self) -> impl Iterator<Item = u32> {
        self.raw.as_flattened().as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word))
    }
}

/// Returns the address of an entry.
fn address(entry: &SglEntry) -> u64 {
    (u64::from(entry.addr_hi) << 32) | u64::from(entry.addr_lo)
}

/// Returns the entry of the table of references for a list at an address of the CPU in kseg0: the pool 0, in the DDR2.
/// The reference to it is its number.
pub const fn bst_entry(list: u32) -> [u32; 2] {
    [list & DDR_MASK, 0]
}

/// Which lists in the DDR2 are used.
#[derive(Debug, Clone, Default)]
pub struct ListPool {
    used: [u32; LIST_COUNT / 32],
}

impl ListPool {
    /// Takes a free list, `None` when there is none.
    pub fn allocate(&mut self) -> Option<u16> {
        let (index, word) = self.used.iter_mut().enumerate().find(|(_, word)| **word != u32::MAX)?;
        let bit = word.trailing_ones();
        *word |= 1 << bit;
        Some(index as u16 * 32 + bit as u16)
    }

    /// Gives a list back.
    pub fn free(&mut self, slot: u16) {
        self.used[usize::from(slot / 32)] &= !(1 << (slot % 32));
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use pm8011_proto::queue::SglEntry;

    use super::{ListPool, SglList, bst_entry};
    use crate::identity::AddressLimit;

    const LAST: u32 = 0x4000_0000;

    /// Returns the bytes of a list of addresses, lengths and flags.
    fn list(entries: &[(u64, u32, u32)]) -> Vec<u8> {
        let entry = |(address, len, flags): &(u64, u32, u32)| {
            let (addr_lo, addr_hi) = (*address as u32, (*address >> 32) as u32);
            SglEntry { addr_lo, addr_hi, len: *len, flags: *flags }.to_bytes()
        };
        entries.iter().flat_map(entry).collect()
    }

    #[test]
    fn a_list_that_keeps_to_the_protocol_is_copied_as_it_is() {
        let raw = list(&[(0x1000, 0x200, 0), (0xffff_f000, 0x1000, LAST)]);
        let parsed = SglList::parse(&raw, 0x1200, AddressLimit::BELOW_4_GIB).unwrap();
        let words: Vec<u32> = parsed.words().collect();
        assert_eq!(words, [0x1000, 0, 0x200, 0, 0xffff_f000, 0, 0x1000, LAST]);
        assert_eq!(parsed.single(), None);
    }

    #[test]
    fn a_list_of_one_entry_is_a_plain_buffer() {
        let raw = list(&[(0x12_3456_7890, 0xff_ffff, LAST)]);
        let parsed = SglList::parse(&raw, 0xff_ffff, AddressLimit::HOST_64_BIT).unwrap();
        assert_eq!(parsed.single(), Some(0x12_3456_7890));
    }

    #[test]
    fn a_list_that_breaks_a_rule_is_refused() {
        type Case = (&'static str, &'static [(u64, u32, u32)], u32);
        let cases: [Case; 10] = [
            ("empty", &[], 0),
            ("no last entry", &[(0x1000, 8, 0)], 8),
            ("two last entries", &[(0x1000, 8, LAST), (0x2000, 8, LAST)], 16),
            ("a chain", &[(0x1000, 8, 0x8000_0000), (0x2000, 8, LAST)], 16),
            ("an empty entry", &[(0x1000, 0, 0), (0x2000, 8, LAST)], 8),
            ("a long entry", &[(0x1000, 0x0100_0000, LAST)], 0x0100_0000),
            ("another length of the data", &[(0x1000, 8, LAST)], 9),
            ("null host address", &[(0, 8, LAST)], 8),
            ("the reserved address", &[(u64::MAX, 1, LAST)], 1),
            ("an unknown flag", &[(0x1000, 8, LAST | 1)], 8),
        ];
        for (name, entries, data_len) in cases {
            assert_eq!(SglList::parse(&list(entries), data_len, AddressLimit::HOST_64_BIT), None, "{name}");
        }
        let high = list(&[(0xffff_fff9, 8, LAST)]);
        assert!(SglList::parse(&high, 8, AddressLimit::HOST_64_BIT).is_some());
        assert_eq!(SglList::parse(&high, 8, AddressLimit::BELOW_4_GIB), None);
    }

    #[test]
    fn a_list_has_at_most_64_entries() {
        for (count, is_right) in [(64, true), (65, false)] {
            let mut entries = Vec::from_iter((1..=count).map(|index| (0x1000 * index, 1, 0)));
            entries[count as usize - 1].2 = LAST;
            let parsed = SglList::parse(&list(&entries), count as u32, AddressLimit::HOST_64_BIT).is_some();
            assert_eq!(parsed, is_right, "{count}");
        }
    }

    #[test]
    fn a_reference_has_the_physical_address_of_the_list() {
        assert_eq!(bst_entry(0x8018_2400), [0x0018_2400, 0]);
    }

    #[test]
    fn a_list_is_given_out_once() {
        let mut pool = ListPool::default();
        assert!((0..256).all(|slot| pool.allocate() == Some(slot)));
        assert_eq!(pool.allocate(), None);
        pool.free(77);
        assert_eq!((pool.allocate(), pool.allocate()), (Some(77), None));
    }
}
