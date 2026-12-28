//! The log of the firmware, read through BAR0 without a queue: it is there after the firmware has stopped, too.

use pm8011_proto::cfg::Capabilities;
use pm8011_proto::log::{
    DEFAULT_LOG_OFFSET, DEFAULT_LOG_SIZE, LOG_FLAG_EXCEPTION, LOG_FLAG_PANIC, LOG_MAGIC, LogRingHeader, extract_log,
};

use super::{ClientError, find_table, read_bar};
use crate::transport::BarTransport;

/// What the firmware has printed and how it has stopped.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct FirmwareLog {
    /// The text from the oldest line to the newest one, safe for a terminal.
    pub(crate) text: String,
    /// Whether the firmware has stopped on a panic.
    pub(crate) has_panic: bool,
    /// Whether the firmware has stopped on an exception of the CPU.
    pub(crate) has_exception: bool,
}

impl FirmwareLog {
    /// Makes the log of its text, the oldest byte first, and the flags of its header.
    pub(crate) fn from_text(text: &[u8], flags: u32) -> Self {
        Self {
            text: text.iter().filter(|byte| **byte != b'\r').map(|byte| shown(*byte)).collect(),
            has_panic: flags & LOG_FLAG_PANIC != 0,
            has_exception: flags & LOG_FLAG_EXCEPTION != 0,
        }
    }

    /// Reads the log where the table tells, or at its default place when there is no table or no log there.
    ///
    /// # Errors
    ///
    /// [`ClientError::NoLog`] when neither place has the magic of the log.
    pub(crate) fn read<T: BarTransport>(transport: &mut T) -> Result<Self, ClientError> {
        // A firmware that has stopped early has no table, so every reason of its absence leads to the default place.
        let told = match find_table(transport) {
            Ok((table, _)) if Capabilities::from_raw(table.capabilities).contains(Capabilities::LOG_RING) => {
                read_ring(transport, table.log_offset, table.log_size)
            }
            Ok(_) | Err(_) => None,
        };
        told.or_else(|| read_ring(transport, DEFAULT_LOG_OFFSET, DEFAULT_LOG_SIZE)).ok_or(ClientError::NoLog)
    }
}

/// Reads the ring of `size` bytes with its header, `None` when it is not there.
fn read_ring<T: BarTransport>(transport: &mut T, offset: u32, size: u32) -> Option<FirmwareLog> {
    let is_aligned = offset.is_multiple_of(4) && size.is_multiple_of(4);
    let is_in_bar = u64::from(offset) + u64::from(size) <= transport.bar_len();
    let data_len = (size as usize).checked_sub(LogRingHeader::SIZE)?;
    if !is_aligned || !is_in_bar {
        return None;
    }
    let mut raw = [0; LogRingHeader::SIZE];
    read_bar(transport, offset, &mut raw);
    let header = LogRingHeader::from_bytes(&raw);
    if header.magic != LOG_MAGIC || header.capacity == 0 || header.capacity as usize > data_len {
        return None;
    }

    let mut data = vec![0; data_len];
    read_bar(transport, offset + LogRingHeader::SIZE as u32, &mut data);
    let mut text = vec![0; data_len];
    let len = extract_log(&header, &data, &mut text);
    Some(FirmwareLog::from_text(&text[..len], header.flags))
}

/// Returns the character of a byte; what could control the terminal becomes `?`.
fn shown(byte: u8) -> char {
    let is_shown = matches!(byte, b'\n' | b'\t' | b' ') || byte.is_ascii_graphic();
    if is_shown { char::from(byte) } else { '?' }
}
