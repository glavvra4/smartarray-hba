//! The microcode of the sequencer (WCS) that the owner of the board supplies.
//!
//! Nothing in the data tells the revision or that the table is right: the owner compares its SHA-256
//! (`docs/recovery-runbook.md`, 1.4), and the console shows its CRC-32.

use core::fmt;

use pm8011_boot::line::LineBuf;
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::crc32::crc32_update;
use pm8011_proto::queue::StatusCode;
use pm8011_proto::sas::{WCS_SIZE, WcsRefusal};

use crate::transport::TransportOutcome;

/// The number of words in a table.
pub const WCS_WORDS: usize = WCS_SIZE / 4;

/// Why there is no microcode to load.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WcsError {
    /// The stock firmware has no table for the revision of the chip.
    Revision,
    /// The table has another length; the value is the number of its bytes.
    Length(usize),
    /// Every word is the same: the place of the table was not filled.
    Empty,
}

impl WcsError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        match self {
            Self::Revision => line.put_str("there is no microcode for this revision of the chip"),
            Self::Length(length) => {
                line.put_str("the microcode has ").put_u32_dec(*length as u32).put_str(" bytes instead of ");
                line.put_u32_dec(WCS_SIZE as u32)
            }
            Self::Empty => line.put_str("no microcode was supplied"),
        };
    }
}

impl fmt::Display for WcsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for WcsError {}

impl From<WcsError> for TransportOutcome {
    fn from(error: WcsError) -> Self {
        let refusal = match error {
            WcsError::Revision => WcsRefusal::Revision,
            WcsError::Length(_) => WcsRefusal::Length,
            WcsError::Empty => WcsRefusal::Empty,
        };
        Self { status: StatusCode::InvalidParam, residual: 0, detail: refusal as u32 }
    }
}

/// A table that may be loaded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WcsImage {
    words: [u32; WCS_WORDS],
}

impl WcsImage {
    /// Checks the bytes of a table for the revision of the chip that will run it.
    ///
    /// # Errors
    ///
    /// The first rule that the table breaks.
    pub fn parse(bytes: &[u8], revision: Option<AsicRevision>) -> Result<Self, WcsError> {
        match revision {
            Some(AsicRevision::RevB | AsicRevision::RevC) => {}
            Some(AsicRevision::RevA) | None => return Err(WcsError::Revision),
        }
        if bytes.len() != WCS_SIZE {
            return Err(WcsError::Length(bytes.len()));
        }
        let mut words = [0; WCS_WORDS];
        for (word, raw) in words.iter_mut().zip(bytes.as_chunks::<4>().0) {
            *word = u32::from_le_bytes(*raw);
        }
        if words.iter().all(|word| *word == words[0]) {
            return Err(WcsError::Empty);
        }
        Ok(Self { words })
    }

    /// Returns the words in the order of their addresses.
    pub const fn words(&self) -> &[u32; WCS_WORDS] {
        &self.words
    }

    /// Returns the CRC-32 of the bytes of the table.
    pub fn crc32(&self) -> u32 {
        self.words.iter().fold(0, |crc, word| crc32_update(crc, &word.to_le_bytes()))
    }
}

#[cfg(test)]
mod tests {
    use pm8011_pac::spc::AsicRevision;
    use pm8011_proto::crc32::crc32;

    use super::{WcsError, WcsImage};

    /// Returns a table that is no microcode.
    fn table() -> [u8; 2048] {
        core::array::from_fn(|index| index as u8)
    }

    #[test]
    fn a_table_is_read_as_little_endian_words() {
        for revision in [AsicRevision::RevB, AsicRevision::RevC] {
            let image = WcsImage::parse(&table(), Some(revision)).unwrap();
            assert_eq!((image.words()[0], image.words()[511]), (0x0302_0100, 0xfffe_fdfc));
            assert_eq!(image.crc32(), crc32(&table()));
        }
    }

    #[test]
    fn a_table_that_cannot_run_is_refused() {
        let revision = Some(AsicRevision::RevC);
        assert_eq!(WcsImage::parse(&table(), Some(AsicRevision::RevA)), Err(WcsError::Revision));
        assert_eq!(WcsImage::parse(&table(), None), Err(WcsError::Revision));
        assert_eq!(WcsImage::parse(&table()[..2044], revision), Err(WcsError::Length(2044)));
        assert_eq!(WcsImage::parse(&[], revision), Err(WcsError::Length(0)));
        for filler in [0x00, 0xff] {
            assert_eq!(WcsImage::parse(&[filler; 2048], revision), Err(WcsError::Empty), "{filler:#x}");
        }
    }
}
