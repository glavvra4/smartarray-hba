//! The table of register corrections of a board in its `initstring`.
//!
//! A record is: its length in 32-bit words (0 ends the table), a key, the number of repeats less one, a mark, the
//! stride of the repeats as a big-endian `u16`, two unused bytes, then pairs of a big-endian address and value. The ILA
//! applies the records of one key at a time (`0xbfc0c26c`).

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

/// Gives the writes of the records with a key to `apply`, in the order of the table.
///
/// A table without the mark has none, and a record that is cut off ends the table.
pub fn for_each_register_write(table: &[u8], key: u8, apply: &mut dyn FnMut(RegisterWrite)) {
    let (place, mark) = MARK;
    let mut rest = if table.get(place) == Some(&mark) { table } else { &[] };
    while let Some(length) = rest.first().map(|words| usize::from(*words) * 4)
        && length >= RECORD_HEADER
        && let Some((record, tail)) = rest.split_at_checked(length)
        && let Some((header, pairs)) = record.split_first_chunk::<RECORD_HEADER>()
    {
        rest = tail;
        if header[1] != key {
            continue;
        }
        let stride = u32::from(u16::from_be_bytes([header[4], header[5]]));
        for repeat in 0..=u32::from(header[2]) {
            for [a0, a1, a2, a3, v0, v1, v2, v3] in pairs.as_chunks::<8>().0 {
                let address = u32::from_be_bytes([*a0, *a1, *a2, *a3]).wrapping_add(stride * repeat);
                apply(RegisterWrite { address, value: u32::from_be_bytes([*v0, *v1, *v2, *v3]) });
            }
        }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::{KEY_DDR, RegisterWrite, for_each_register_write};

    fn register_writes(table: &[u8], key: u8) -> Vec<RegisterWrite> {
        let mut writes = Vec::new();
        for_each_register_write(table, key, &mut |write| writes.push(write));
        writes
    }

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
        assert_eq!(register_writes(&STOCK, KEY_DDR), expected);
        assert_eq!(register_writes(&STOCK, 0x01), []);
    }

    #[test]
    fn a_table_without_the_mark_has_no_writes() {
        let mut table = STOCK;
        table[3] = 0xff;
        assert_eq!(register_writes(&table, KEY_DDR), []);
        assert_eq!(register_writes(&[], KEY_DDR), []);
    }

    #[test]
    fn a_record_that_is_cut_off_is_not_applied() {
        assert_eq!(register_writes(&STOCK[..31], KEY_DDR), []);
    }

    #[test]
    fn a_repeated_record_moves_by_its_stride() {
        // Three repeats, 0x100 apart.
        let table = [4, 7, 2, 0xa5, 0x01, 0x00, 0, 0, 0xbf, 0x81, 0x20, 0xb4, 0, 0, 0, 9];
        let expected =
            [0xbf81_20b4, 0xbf81_21b4, 0xbf81_22b4].map(|address| RegisterWrite { address, value: 0x0000_0009 });
        assert_eq!(register_writes(&table, 7), expected);
    }
}
