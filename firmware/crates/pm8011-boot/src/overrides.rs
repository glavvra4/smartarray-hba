//! The table of register corrections of a board in its `initstring`.
//!
//! A record is: its length in 32-bit words (0 ends the table), a key, the number of repeats less one, a mark, the
//! stride of the repeats as a big-endian `u16`, two unused bytes, then pairs of a big-endian address and value. The ILA
//! applies the records of one key at a time (`0xbfc0c26c`).

use core::iter;

/// The first bytes of an `initstring`.
pub const INITSTRING_MAGIC: [u8; 5] = [0x00, 0xa5, 0x5a, 0x96, 0x69];
/// The offset of the table in the `initstring`.
pub const TABLE_OFFSET: u32 = 0x1608;
/// The key of the records for the DDR2, whatever the module.
pub const KEY_DDR: u8 = 0xf0;
/// The key of the records for the SERDES of PCIe.
pub const KEY_PCIE: u8 = 7;
/// The key of the records for the SERDES and the PHYs of SAS.
pub const KEY_SAS: u8 = 6;

/// The place and the value of the mark in the first record; a table without it is not valid.
const MARK: (usize, u8) = (3, 0xa5);
/// The size of a record without pairs.
const RECORD_HEADER: usize = 8;

/// A register and the value to write.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RegisterWrite {
    /// The address in kseg1.
    pub address: u32,
    /// The value.
    pub value: u32,
}

/// Returns the writes of the records with a key, in the order of the table.
///
/// A table without the mark has none, and a record that is cut off ends the table.
pub fn register_writes(table: &[u8], key: u8) -> impl Iterator<Item = RegisterWrite> {
    records(table).filter(move |record| record[1] == key).flat_map(|record| {
        let stride = word(&record[4..6]);
        (0..=u32::from(record[2])).flat_map(move |repeat| {
            record[RECORD_HEADER..].as_chunks::<8>().0.iter().map(move |pair| {
                let address = word(&pair[..4]).wrapping_add(stride * repeat);
                RegisterWrite { address, value: word(&pair[4..]) }
            })
        })
    })
}

/// Returns the records, each with its header.
fn records(table: &[u8]) -> impl Iterator<Item = &[u8]> {
    let (place, mark) = MARK;
    let mut rest = if table.get(place) == Some(&mark) { table } else { &[] };
    iter::from_fn(move || {
        let length = usize::from(*rest.first()?) * 4;
        if length < RECORD_HEADER {
            return None;
        }
        let (record, tail) = rest.split_at_checked(length)?;
        rest = tail;
        Some(record)
    })
}

/// Reads a big-endian number of up to four bytes.
fn word(bytes: &[u8]) -> u32 {
    bytes.iter().fold(0, |word, byte| (word << 8) | u32::from(*byte))
}

#[cfg(test)]
mod tests {
    use super::{KEY_DDR, RegisterWrite, register_writes};

    /// The first and the last record of the stock flash and the end of the table.
    #[rustfmt::skip]
    const STOCK: [u8; 36] = [
        0x02, 0x01, 0x00, 0xa5, 0x01, 0x00, 0x00, 0x00, // key 1, no pairs
        0x06, 0xf0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, // key 0xf0, two pairs
        0xbf, 0x80, 0x00, 0xc0, 0x00, 0x00, 0x6e, 0x81,
        0xbf, 0x80, 0x00, 0xcc, 0x00, 0x00, 0xee, 0x81,
        0x00, 0x00, 0x00, 0x00,
    ];

    #[test]
    fn the_stock_table_has_two_writes_for_the_ddr2() {
        let expected = [
            RegisterWrite { address: 0xbf80_00c0, value: 0x0000_6e81 },
            RegisterWrite { address: 0xbf80_00cc, value: 0x0000_ee81 },
        ];
        assert!(register_writes(&STOCK, KEY_DDR).eq(expected));
        assert_eq!(register_writes(&STOCK, 0x01).count(), 0);
    }

    #[test]
    fn a_table_without_the_mark_has_no_writes() {
        let mut table = STOCK;
        table[3] = 0xff;
        assert_eq!(register_writes(&table, KEY_DDR).count(), 0);
        assert_eq!(register_writes(&[], KEY_DDR).count(), 0);
    }

    #[test]
    fn a_record_that_is_cut_off_is_not_applied() {
        assert_eq!(register_writes(&STOCK[..31], KEY_DDR).count(), 0);
    }

    #[test]
    fn a_repeated_record_moves_by_its_stride() {
        // Three repeats, 0x100 apart.
        let table = [4, 7, 2, 0xa5, 0x01, 0x00, 0, 0, 0xbf, 0x81, 0x20, 0xb4, 0, 0, 0, 9];
        let addresses = register_writes(&table, 7).map(|write| write.address);
        assert!(addresses.eq([0xbf81_20b4, 0xbf81_21b4, 0xbf81_22b4]));
    }
}
