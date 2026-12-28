//! The header of the `boot_cfg` in the SEEPROM: where the memory module of the board is.
//!
//! Source: the ILA, `0xbfc02140` for the place, `0xbfc066cc` for the CRC, `0xbfc041d0` and `0xbfc041f0` for the module.

use core::fmt;

use pm8011_pac::twi::Port;

use crate::checksum::crc16_arc;
use crate::transfer::{BusAddress, Device, Offset};

/// The SEEPROM of the board.
pub const SEEPROM: Device = Device { port: Port::Twi0, address: BusAddress::SEEPROM };
/// The offset of the header in the SEEPROM.
pub const HEADER_OFFSET: Offset = Offset::Byte(0x04);
/// The size of the header with its CRC.
pub const HEADER_SIZE: usize = 0x3c;

/// The version of the header the ILA knows, and its place.
const VERSION: (usize, u8) = (0x1a, 0x87);
/// The byte with the port of the module: bit 0 says that there is one, bits 2:1 are the number of the port.
const MODULE_PORT: usize = 0x22;
/// The byte with the bus address of the module.
const MODULE_ADDRESS: usize = 0x23;
/// The offset of the CRC, which has its high byte first.
const CRC: usize = HEADER_SIZE - 2;

/// Why a header is refused. The ILA goes on with its defaults then.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HeaderError {
    /// The CRC-16 does not match.
    Crc {
        /// The CRC of the bytes before it.
        calculated: u16,
        /// The CRC in the header.
        stored: u16,
    },
    /// The layout has another version.
    Version(u8),
}

impl fmt::Display for HeaderError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Crc { calculated, stored } => {
                write!(f, "bad CRC-16: calculated {calculated:#06x}, stored {stored:#06x}")
            }
            Self::Version(version) => write!(f, "unknown header version {version:#04x}"),
        }
    }
}

impl core::error::Error for HeaderError {}

/// A header with a good CRC and the known version.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header([u8; HEADER_SIZE]);

impl Header {
    /// Checks the bytes of a header.
    ///
    /// # Errors
    ///
    /// The first rule the header breaks.
    pub fn parse(bytes: [u8; HEADER_SIZE]) -> Result<Self, HeaderError> {
        let calculated = crc16_arc(&bytes[..CRC]);
        let stored = u16::from_be_bytes([bytes[CRC], bytes[CRC + 1]]);
        if calculated != stored {
            return Err(HeaderError::Crc { calculated, stored });
        }
        let (place, version) = VERSION;
        if bytes[place] != version {
            return Err(HeaderError::Version(bytes[place]));
        }
        Ok(Self(bytes))
    }

    /// Returns the bytes of the header.
    pub const fn bytes(&self) -> &[u8; HEADER_SIZE] {
        &self.0
    }

    /// Returns the place of the SPD, or `None` when the board has no module on a port of the chip.
    pub fn memory_module(&self) -> Option<Device> {
        module(self.0[MODULE_PORT], self.0[MODULE_ADDRESS])
    }
}

/// The place of the SPD when there is no valid header, from the defaults of the ILA: bytes `0x22` and `0x23` are `0x03`
/// and `0xaa`.
pub const DEFAULT_MODULE: Device = Device { port: Port::Twi1, address: BusAddress::from_byte(0xaa) };

/// Decodes the bytes [`MODULE_PORT`] and [`MODULE_ADDRESS`].
fn module(port: u8, address: u8) -> Option<Device> {
    let port = match port & 0x7 {
        0b001 => Port::Twi0,
        0b011 => Port::Twi1,
        _ => return None,
    };
    Some(Device { port, address: BusAddress::from_byte(address) })
}

#[cfg(test)]
mod tests {
    use super::{DEFAULT_MODULE, HEADER_SIZE, Header, HeaderError, module};
    use crate::transfer::{BusAddress, Device};
    use pm8011_pac::twi::Port;

    /// Returns a header that is zero but for the version, the module and the CRC.
    fn header() -> [u8; HEADER_SIZE] {
        let mut bytes = [0; HEADER_SIZE];
        (bytes[0x1a], bytes[0x22], bytes[0x23]) = (0x87, 0x03, 0xaa);
        let crc = crate::checksum::crc16_arc(&bytes[..0x3a]);
        [bytes[0x3a], bytes[0x3b]] = [(crc >> 8) as u8, crc as u8];
        bytes
    }

    #[test]
    fn a_valid_header_names_the_module() {
        let header = Header::parse(header()).unwrap();
        let module = Device { port: Port::Twi1, address: BusAddress::from_byte(0xaa) };
        assert_eq!(header.memory_module(), Some(module));
    }

    #[test]
    fn a_changed_byte_breaks_the_crc() {
        let mut bytes = header();
        bytes[0x23] ^= 1;
        assert!(matches!(Header::parse(bytes), Err(HeaderError::Crc { .. })));
    }

    #[test]
    fn a_header_of_zeros_has_a_good_crc_but_no_version() {
        assert_eq!(Header::parse([0; HEADER_SIZE]), Err(HeaderError::Version(0)));
    }

    #[test]
    fn the_port_byte_has_a_presence_bit_and_a_port_number() {
        assert_eq!(module(0x03, 0xaa), Some(DEFAULT_MODULE));
        assert_eq!(module(0x01, 0xa2).map(|device| device.port), Some(Port::Twi0));
        for absent in [0x00, 0x02, 0x05, 0x07] {
            assert_eq!(module(absent, 0xaa), None, "{absent:#x}");
        }
    }
}
