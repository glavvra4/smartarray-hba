//! The log ring: what the firmware prints, readable through BAR0 without the UART.
//!
//! The ring lies in the GSM and stays readable after the firmware has stopped on a fault. A host that has no valid
//! [`crate::cfg::CfgTable`] looks for the ring at [`DEFAULT_LOG_OFFSET`].

use crate::wire::wire_struct;

/// The value of [`LogRingHeader::magic`], `LOG1` in the memory.
pub const LOG_MAGIC: u32 = u32::from_le_bytes(*b"LOG1");
/// The bit of [`LogRingHeader::flags`]: the firmware stopped on a panic.
pub const LOG_FLAG_PANIC: u32 = 1 << 0;
/// The bit of [`LogRingHeader::flags`]: the firmware stopped on an exception of the CPU.
pub const LOG_FLAG_EXCEPTION: u32 = 1 << 1;
/// The offset of the ring in BAR0 when there is no table that tells it.
pub const DEFAULT_LOG_OFFSET: u32 = 0x2000;
/// The size of the ring with its header.
pub const DEFAULT_LOG_SIZE: u32 = 0x2000;

wire_struct! {
    /// The start of the ring; the text follows it. The host reads both by aligned 32-bit words.
    #[repr(C)]
    pub struct LogRingHeader [16] {
        /// [`LOG_MAGIC`].
        0x00 => magic: u32,
        /// The size of the text in bytes, the size of the ring without the header.
        0x04 => capacity: u32,
        /// The number of bytes ever written, modulo 2^32. The next byte goes to `write_pos % capacity`.
        0x08 => write_pos: u32,
        /// [`LOG_FLAG_PANIC`] and [`LOG_FLAG_EXCEPTION`].
        0x0c => flags: u32,
    }
}

/// Copies the text of the ring to `out` from the oldest byte to the newest one and returns its length.
///
/// `data` is what follows the header. A shorter `out` gets the newest bytes. The length is 0 for a header without the
/// magic or with a capacity that is 0 or above the length of `data`.
pub fn extract_log(header: &LogRingHeader, data: &[u8], out: &mut [u8]) -> usize {
    let capacity = header.capacity as usize;
    if header.magic != LOG_MAGIC || capacity == 0 {
        return 0;
    }
    let Some(ring) = data.get(..capacity) else { return 0 };
    let written = header.write_pos as usize;
    let len = written.min(capacity).min(out.len());
    let start = (written - len) % capacity;
    let until_end = len.min(capacity - start);
    out[..until_end].copy_from_slice(&ring[start..start + until_end]);
    out[until_end..len].copy_from_slice(&ring[..len - until_end]);
    len
}

#[cfg(test)]
mod tests {
    use super::{LOG_MAGIC, LogRingHeader, extract_log};
    use crate::wire::image;

    fn header(write_pos: u32) -> LogRingHeader {
        LogRingHeader { magic: LOG_MAGIC, capacity: 8, write_pos, flags: 0 }
    }

    /// Returns the text of a ring as a buffer of `N` bytes gets it, with its length.
    fn extract<const N: usize>(header: &LogRingHeader, data: &[u8]) -> ([u8; N], usize) {
        let mut out = [b'.'; N];
        let len = extract_log(header, data, &mut out);
        (out, len)
    }

    #[test]
    fn the_header_has_its_image() {
        let header = LogRingHeader { magic: LOG_MAGIC, capacity: 0x1ff0, write_pos: 0x0102_0304, flags: 0x0506_0708 };
        let raw = image(&[(0x00, b"LOG1\xf0\x1f\x00\x00"), (0x08, &[0x04, 0x03, 0x02, 0x01, 0x08, 0x07, 0x06, 0x05])]);
        assert_eq!((header.to_bytes(), LogRingHeader::from_bytes(&raw)), (raw, header));
    }

    #[test]
    fn the_text_goes_from_the_oldest_byte_to_the_newest() {
        for (write_pos, data, text, len) in [
            (0, b"\0\0\0\0\0\0\0\0", b"........", 0),
            (3, b"abc\0\0\0\0\0", b"abc.....", 3),
            (8, b"abcdefgh", b"abcdefgh", 8),
            (11, b"ijkdefgh", b"defghijk", 8),
            (16, b"ijklmnop", b"ijklmnop", 8),
        ] {
            assert_eq!(extract::<8>(&header(write_pos), data), (*text, len), "{write_pos}");
        }
    }

    #[test]
    fn a_short_buffer_gets_the_newest_bytes() {
        assert_eq!(extract::<4>(&header(11), b"ijkdefgh"), (*b"hijk", 4));
        assert_eq!(extract::<2>(&header(3), b"abc\0\0\0\0\0"), (*b"bc", 2));
    }

    #[test]
    fn a_ring_that_cannot_be_read_has_no_text() {
        let data = b"abcdefgh";
        for wrong in [
            LogRingHeader { magic: 0, ..header(8) },
            LogRingHeader { capacity: 0, ..header(8) },
            LogRingHeader { capacity: 9, ..header(8) },
        ] {
            assert_eq!(extract::<8>(&wrong, data), (*b"........", 0), "{wrong:?}");
        }
    }
}
