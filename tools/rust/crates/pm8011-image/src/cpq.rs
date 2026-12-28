//! The `CPQ_LZH` container: a header of 29 bytes with the name and the unpacked size, then an LZHUF stream.

use std::fmt;

use crate::checksum::sum8;
use crate::{Error, MAX_UNPACKED_SIZE, lzhuf, read};

const MAGIC: &[u8; 7] = b"CPQ_LZH";
const NAME: usize = 0x07;
/// The length of the name field, the final NUL included.
const NAME_LEN: usize = 13;
const META: usize = 0x14;
const UNPACKED_SIZE: usize = 0x19;
const STREAM: usize = 0x1d;

/// The name of a container: 1 to 12 printable ASCII characters that make a plain file name, without path separators.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ContainerName(String);

impl ContainerName {
    /// Checks a name.
    ///
    /// # Errors
    ///
    /// [`Error::BadContainerName`] when the name is not one a container can have.
    pub fn new(name: &str) -> Result<Self, Error> {
        let plain = name.bytes().all(|byte| byte.is_ascii_graphic() && byte != b'/' && byte != b'\\');
        if plain && (1..NAME_LEN).contains(&name.len()) && name != "." && name != ".." {
            Ok(Self(name.to_owned()))
        } else {
            Err(Error::BadContainerName)
        }
    }

    fn from_field(field: &[u8; NAME_LEN]) -> Result<Self, Error> {
        let text = str::from_utf8(field).map_err(|_| Error::BadContainerName)?;
        let name = text.trim_end_matches('\0');
        // A name without the final NUL fills the field and fails the length check of `new`.
        Self::new(name)
    }

    /// Returns the name as text.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

impl fmt::Display for ContainerName {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.pad(&self.0)
    }
}

/// A `CPQ_LZH` container with a valid header; the stream is checked by [`CpqLzhContainer::decompress`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CpqLzhContainer<'a> {
    offset: usize,
    name: ContainerName,
    meta: [u8; 5],
    unpacked_size: usize,
    stream: &'a [u8],
}

impl<'a> CpqLzhContainer<'a> {
    /// Parses the container at `offset` of `bytes`.
    ///
    /// # Errors
    ///
    /// - [`Error::BadContainerMagic`], [`Error::TruncatedContainer`] and [`Error::BadContainerName`], in that order;
    /// - [`Error::UnpackedSizeTooLarge`] when the claimed size is above [`MAX_UNPACKED_SIZE`].
    pub fn parse(bytes: &'a [u8], offset: usize) -> Result<Self, Error> {
        let container = bytes.get(offset..).unwrap_or_default();
        if !container.starts_with(MAGIC) {
            return Err(Error::BadContainerMagic);
        }
        let name = ContainerName::from_field(&read::array(container, NAME).ok_or(Error::TruncatedContainer)?)?;
        let meta = read::array(container, META).ok_or(Error::TruncatedContainer)?;
        let size = read::u32_le(container, UNPACKED_SIZE).ok_or(Error::TruncatedContainer)?;
        let unpacked_size = usize::try_from(size).unwrap_or(usize::MAX);
        if unpacked_size > MAX_UNPACKED_SIZE {
            return Err(Error::UnpackedSizeTooLarge { size: unpacked_size });
        }
        Ok(Self { offset, name, meta, unpacked_size, stream: container.get(STREAM..).unwrap_or_default() })
    }

    /// Returns all containers of `bytes` in order.
    ///
    /// The magic without a valid name after it is a string literal of the code that looks for containers and is
    /// skipped; any other damage of a header is an error.
    pub(crate) fn find_all(bytes: &'a [u8]) -> Result<Vec<Self>, Error> {
        let mut found = Vec::new();
        for (offset, window) in bytes.windows(MAGIC.len()).enumerate() {
            if window != MAGIC {
                continue;
            }
            match Self::parse(bytes, offset) {
                Ok(container) => found.push(container),
                Err(Error::BadContainerName) => {}
                Err(error) => return Err(error),
            }
        }
        Ok(found)
    }

    /// Returns the bytes of a container with the packed `payload`.
    ///
    /// The first byte of `meta` is the checksum of the payload: whatever is passed there is replaced. The meaning of
    /// the others is not established; in the stock `.mem` and `.stp` containers they are `00 00 7b 30`.
    ///
    /// # Errors
    ///
    /// - [`Error::BadContainerName`] when a container cannot have the name;
    /// - [`Error::UnpackedSizeTooLarge`] when the payload is above [`MAX_UNPACKED_SIZE`].
    pub fn encode(name: &str, meta: [u8; 5], payload: &[u8]) -> Result<Vec<u8>, Error> {
        let name = ContainerName::new(name)?;
        let too_large = || Error::UnpackedSizeTooLarge { size: payload.len() };
        let size = u32::try_from(payload.len()).map_err(|_| too_large())?;
        if payload.len() > MAX_UNPACKED_SIZE {
            return Err(too_large());
        }
        let mut container = MAGIC.to_vec();
        container.extend_from_slice(name.as_str().as_bytes());
        container.resize(META, 0);
        container.push(sum8(payload));
        container.extend_from_slice(&meta[1..]);
        container.extend_from_slice(&size.to_le_bytes());
        container.extend_from_slice(&lzhuf::compress(payload));
        Ok(container)
    }

    /// Returns the offset of the container in the bytes it was parsed from.
    pub fn offset(&self) -> usize {
        self.offset
    }

    /// Returns the offset of the compressed stream in the same bytes.
    pub(crate) fn stream_offset(&self) -> usize {
        self.offset + STREAM
    }

    /// Returns the name of the component.
    pub fn name(&self) -> &ContainerName {
        &self.name
    }

    /// Returns the five header bytes between the name and the size: the 8-bit sum of the unpacked data, then four of
    /// unknown meaning.
    pub fn meta(&self) -> [u8; 5] {
        self.meta
    }

    /// Returns the size of the unpacked data the header claims.
    pub fn unpacked_size(&self) -> usize {
        self.unpacked_size
    }

    /// Returns the unpacked data and the length of the compressed stream.
    ///
    /// # Errors
    ///
    /// - those of [`lzhuf::decompress`]: the stream does not match the claimed size;
    /// - [`Error::ContainerChecksum`] when the data does not match the checksum of the header.
    pub fn decompress(&self) -> Result<(Vec<u8>, usize), Error> {
        let (data, stream_len) = lzhuf::decompress(self.stream, self.unpacked_size)?;
        let (stored, actual) = (self.meta[0], sum8(&data));
        if stored != actual {
            return Err(Error::ContainerChecksum { stored, actual });
        }
        Ok((data, stream_len))
    }
}

#[cfg(test)]
mod tests {
    use super::CpqLzhContainer;
    use crate::{Error, MAX_UNPACKED_SIZE};

    const META: [u8; 5] = [0, 0, 0, 0x7b, 0x30];

    #[test]
    fn an_encoded_container_has_the_stock_header_and_parses_back() {
        let mut bytes = b"....".to_vec();
        bytes.extend(CpqLzhContainer::encode("aap1_zmr.mem", META, b"payload").unwrap());
        // The bytes of "payload" sum to 0x2ea.
        assert_eq!(bytes[4..33], *b"CPQ_LZHaap1_zmr.mem\0\xea\0\0\x7b\x30\x07\0\0\0");

        let container = CpqLzhContainer::parse(&bytes, 4).unwrap();
        assert_eq!(container.name().as_str(), "aap1_zmr.mem");
        assert_eq!((container.offset(), container.unpacked_size()), (4, 7));
        assert_eq!(container.meta(), [0xea, 0, 0, 0x7b, 0x30]);
        assert_eq!(container.decompress(), Ok((b"payload".to_vec(), bytes.len() - 33)));
    }

    #[test]
    fn data_that_does_not_match_the_header_checksum_is_refused() {
        let mut bytes = CpqLzhContainer::encode("a.mem", META, b"payload").unwrap();
        bytes[0x14] = 0xef;
        let container = CpqLzhContainer::parse(&bytes, 0).unwrap();
        assert_eq!(container.decompress(), Err(Error::ContainerChecksum { stored: 0xef, actual: 0xea }));
    }

    #[test]
    fn a_damaged_header_is_refused() {
        let good = CpqLzhContainer::encode("a.mem", META, b"payload").unwrap();
        let with = |at: usize, patch: &[u8]| {
            let mut bytes = good.clone();
            bytes[at..at + patch.len()].copy_from_slice(patch);
            bytes
        };
        let size = MAX_UNPACKED_SIZE + 1;
        let cases = [
            ("the magic", with(6, b"X"), Error::BadContainerMagic),
            ("nothing", Vec::new(), Error::BadContainerMagic),
            ("an empty name", with(7, b"\0\x0e\x01\0\0"), Error::BadContainerName),
            ("a name without NUL", with(7, b"abcdefghijklm"), Error::BadContainerName),
            ("bytes after the NUL", with(13, b"x"), Error::BadContainerName),
            ("a path", with(7, b"../a"), Error::BadContainerName),
            ("the parent directory", with(7, b"..\0\0\0"), Error::BadContainerName),
            ("a line feed", with(8, b"\n"), Error::BadContainerName),
            ("not ASCII", with(7, "é".as_bytes()), Error::BadContainerName),
            ("cut in the name", good[..19].to_vec(), Error::TruncatedContainer),
            ("cut in the size", good[..28].to_vec(), Error::TruncatedContainer),
            ("the size", with(0x19, &(size as u32).to_le_bytes()), Error::UnpackedSizeTooLarge { size }),
        ];
        for (case, bytes, error) in cases {
            assert_eq!(CpqLzhContainer::parse(&bytes, 0), Err(error), "{case}");
        }
    }

    #[test]
    fn a_container_that_would_not_parse_is_not_encoded() {
        assert_eq!(CpqLzhContainer::encode("thirteen.char", META, b""), Err(Error::BadContainerName));
        let size = MAX_UNPACKED_SIZE + 1;
        assert_eq!(CpqLzhContainer::encode("a", META, &vec![0; size]), Err(Error::UnpackedSizeTooLarge { size }));
    }
}
