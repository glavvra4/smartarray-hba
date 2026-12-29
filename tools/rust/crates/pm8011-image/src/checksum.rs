//! The checksums of the boot chain. None of them is cryptographic: the ILA does not check a signature.

use std::ops::Range;

use crate::Error;
use crate::image::IMAGE_SIZE;

/// What the ILA sums (`0xbfc015ac`): `0x380000` bytes from flash address `0x98010000`, the boot block excluded.
///
/// The stock firmware writes the same region of a bank (`re/firmware-layout/stock-6.64-layout.md`, 3.7).
pub const ILA_REGION: Range<usize> = 0x1_0000..0x39_0000;
/// The byte that brings the sum to zero: the last one of the region, alone in an erased sector of the stock image.
pub const ILA_BALANCE: usize = ILA_REGION.end - 1;

/// Returns the sum of the bytes modulo 256.
pub fn sum8(bytes: &[u8]) -> u8 {
    bytes.iter().fold(0, |sum, byte| sum.wrapping_add(*byte))
}

/// Returns the 8-bit sum the ILA calculates over a flash image (`CHK checksum of img:`); it is 0 in the stock image.
///
/// The region is `0x010000..0x390000`; what a short input lacks of it counts as zeros.
pub fn ila_image_checksum8(image: &[u8]) -> u8 {
    sum8(&image[ILA_REGION.start.min(image.len())..ILA_REGION.end.min(image.len())])
}

/// Changes the last byte of the region of [`ila_image_checksum8`] so that the sum is 0, and returns the byte.
///
/// # Errors
///
/// [`Error::ImageSize`] when the image is not 4 MiB long.
pub fn recalculate_checksum8(image: &mut [u8]) -> Result<u8, Error> {
    if image.len() != IMAGE_SIZE {
        return Err(Error::ImageSize { actual: image.len() });
    }
    let balance = image[ILA_BALANCE].wrapping_sub(ila_image_checksum8(image));
    image[ILA_BALANCE] = balance;
    Ok(balance)
}

/// Returns the CRC-32/BZIP2: polynomial `0x04c11db7`, initial value and final XOR `0xffffffff`, no reflection.
///
/// It is the checksum in the trailers of [`crate::FIRMWARE_SLOTS`], not the CRC-32 of zlib, which is reflected.
pub fn crc32_bzip2(bytes: &[u8]) -> u32 {
    !bytes.iter().fold(u32::MAX, |crc, byte| {
        (0..8).fold(crc ^ u32::from(*byte) << 24, |crc, _| {
            if crc & 0x8000_0000 == 0 { crc << 1 } else { crc << 1 ^ 0x04c1_1db7 }
        })
    })
}

/// Returns the IEEE 802.3 CRC-32: reflected polynomial `0xedb88320`, initial value and final XOR `0xffffffff`.
///
/// It is the checksum used by the flash-resident WCS package (`driver/protocol/src/crc32.rs`).
pub fn crc32_ieee(bytes: &[u8]) -> u32 {
    const POLYNOMIAL: u32 = 0xedb8_8320;
    const TABLE: [u32; 256] = {
        let mut table = [0; 256];
        let mut index = 0;
        while index < table.len() {
            let mut crc = index as u32;
            let mut bit = 0;
            while bit < 8 {
                crc = if crc & 1 == 0 { crc >> 1 } else { (crc >> 1) ^ POLYNOMIAL };
                bit += 1;
            }
            table[index] = crc;
            index += 1;
        }
        table
    };
    !bytes.iter().fold(u32::MAX, |state, byte| TABLE[usize::from(state.to_le_bytes()[0] ^ *byte)] ^ (state >> 8))
}

/// Returns the CRC-16/CCITT-FALSE: polynomial `0x1021`, initial value `0xffff`, no reflection.
///
/// It is not the CRC-16 of the SEEPROM: the ILA checks that one (`0xbfc02140`) with the CRC-16/ARC, polynomial
/// `0x8005` reflected, which is `crc16_arc` of `firmware/crates/pm8011-boot`. No structure of the flash image is known
/// to use this variant.
pub fn crc16_ccitt(bytes: &[u8]) -> u16 {
    bytes.iter().fold(0xffff, |crc, byte| {
        (0..8).fold(crc ^ u16::from(*byte) << 8, |crc, _| if crc & 0x8000 == 0 { crc << 1 } else { crc << 1 ^ 0x1021 })
    })
}

#[cfg(test)]
mod tests {
    use super::{IMAGE_SIZE, crc16_ccitt, crc32_bzip2, crc32_ieee, ila_image_checksum8, recalculate_checksum8};
    use crate::Error;

    #[test]
    fn the_ila_sum_covers_its_region_only() {
        let mut image = vec![0; IMAGE_SIZE];
        for (offset, byte) in [(0xffff, 1), (0x1_0000, 0xf0), (0x38_ffff, 0x22), (0x39_0000, 4)] {
            image[offset] = byte;
        }
        assert_eq!(ila_image_checksum8(&image), 0x12);
        assert_eq!(ila_image_checksum8(&image[..0x1_0001]), 0xf0);
        assert_eq!(ila_image_checksum8(&[1; 16]), 0);
    }

    #[test]
    fn the_recalculated_byte_brings_the_ila_sum_to_zero() {
        let mut image = vec![0xff; IMAGE_SIZE];
        image[0x1_0000] = 0x33;
        // 0x37fffe bytes 0xff sum to 2, 0x33 more is 0x35.
        assert_eq!(recalculate_checksum8(&mut image), Ok(0xcb));
        assert_eq!((image[0x38_ffff], ila_image_checksum8(&image)), (0xcb, 0));
        assert_eq!(recalculate_checksum8(&mut image[1..]), Err(Error::ImageSize { actual: IMAGE_SIZE - 1 }));
    }

    #[test]
    fn the_crcs_match_the_published_check_values() {
        assert_eq!(crc32_bzip2(b"123456789"), 0xfc89_1918);
        assert_eq!(crc32_ieee(b"123456789"), 0xcbf4_3926);
        assert_eq!(crc32_ieee(b""), 0);
        assert_eq!(crc16_ccitt(b"123456789"), 0x29b1);
    }
}
