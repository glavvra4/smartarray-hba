//! The slots of the executable components and the CRC-32 in their trailers.
//!
//! The layout comes from `re/firmware-layout/stock-6.64-layout.md`, 3.2 and 3.3: all six stored values of the stock
//! 6.64 match. The code of the ILA that calculates the value is not in the image, so that it does it this way is a
//! conclusion.

use std::ops::Range;

use crate::checksum::{crc32_bzip2, ila_image_checksum8};
use crate::{BootCfgSlot, Error, IMAGE_SIZE};

/// The distance from the balance byte of a slot, the first byte the contents may not take, to the end of the slot.
const BALANCE: usize = 0x211;
/// The distance from the end of the bytes under the CRC to the end of the slot. The balance byte is under the CRC.
const CRC_REGION_END: usize = 0x210;
/// The distance from the stored CRC to the end of the slot.
const STORED_CRC: usize = 0x208;

/// A slot of the image that ends with a trailer.
///
/// Only [`FIRMWARE_SLOTS`] has values of the type: each lies inside the image and is longer than its trailer.
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct SlotSpec {
    /// The name of the container in the slot; the uncompressed IOP image has none and is described.
    pub name: &'static str,
    /// The offset of the first byte in the image.
    pub start: usize,
    /// The offset after the last byte of the trailer.
    pub end: usize,
}

/// The slots with a trailer, in the order of their offsets.
pub static FIRMWARE_SLOTS: [SlotSpec; 6] = [
    SlotSpec { name: "firmware.stp", start: 0x01_0100, end: 0x0b_0000 },
    SlotSpec { name: "uncompressed IOP", start: 0x0b_0000, end: 0x1c_0000 },
    SlotSpec { name: "aap2.mem", start: 0x20_0000, end: 0x24_0000 },
    SlotSpec { name: "aap2_zmr.mem", start: 0x24_0000, end: 0x28_0000 },
    SlotSpec { name: "aap1.mem", start: 0x29_0000, end: 0x2a_0000 },
    SlotSpec { name: "aap1_zmr.mem", start: 0x2a_0000, end: 0x2b_0000 },
];

/// The slots of the records of `boot_cfg` in their order: AAP1, AAP2, IOP.
static BOOT_CFG_SLOTS: [&SlotSpec; 3] = [&FIRMWARE_SLOTS[4], &FIRMWARE_SLOTS[2], &FIRMWARE_SLOTS[0]];

/// Checks that the records of `boot_cfg` describe the slots `aap1.mem`, `aap2.mem` and `firmware.stp`.
///
/// # Errors
///
/// [`Error::SlotTable`] with the first record that has another address or length.
pub fn verify_boot_cfg_slots(records: &[BootCfgSlot; 3]) -> Result<(), Error> {
    let matches = |record: &BootCfgSlot, slot: &SlotSpec| {
        let start = record.offset().and_then(|offset| usize::try_from(offset).ok());
        start == Some(slot.start) && usize::try_from(record.size) == Ok(slot.end - slot.start)
    };
    match records.iter().zip(BOOT_CFG_SLOTS).find(|(record, slot)| !matches(record, slot)) {
        Some((BootCfgSlot { flash_addr, size, .. }, slot)) => {
            Err(Error::SlotTable { slot: slot.name, flash_addr: *flash_addr, size: *size })
        }
        None => Ok(()),
    }
}

impl SlotSpec {
    /// Returns the slot the offset lies in, `None` where no slot has a trailer.
    pub fn containing(offset: usize) -> Option<&'static Self> {
        FIRMWARE_SLOTS.iter().find(|slot| (slot.start..slot.end).contains(&offset))
    }

    /// Returns the offset the contents of the slot end before.
    pub(crate) fn contents_end(&self) -> usize {
        self.end - BALANCE
    }

    fn crc_region(&self) -> Range<usize> {
        self.start..self.end - CRC_REGION_END
    }

    fn stored_crc(&self) -> Range<usize> {
        let start = self.end - STORED_CRC;
        start..start + size_of::<u32>()
    }
}

/// The two values of the CRC of a slot; the slot is intact when they are equal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotCrcReport {
    /// The value in the trailer.
    pub stored: u32,
    /// The value calculated over the slot.
    pub actual: u32,
}

/// Returns the CRC-32 stored in the trailer of the slot and the one of its bytes. A mismatch is not an error.
///
/// # Errors
///
/// [`Error::ImageSize`] when the image is not 4 MiB long.
pub fn verify_slot_crc(image: &[u8], slot: &SlotSpec) -> Result<SlotCrcReport, Error> {
    if image.len() != IMAGE_SIZE {
        return Err(Error::ImageSize { actual: image.len() });
    }
    let mut stored = [0; 4];
    stored.copy_from_slice(&image[slot.stored_crc()]);
    Ok(SlotCrcReport { stored: u32::from_be_bytes(stored), actual: crc32_bzip2(&image[slot.crc_region()]) })
}

/// Writes the CRC-32 of the slot to its trailer and returns it.
///
/// The bytes of the CRC are in the region of [`crate::checksum::ila_image_checksum8`]: recalculate that sum afterwards.
///
/// # Errors
///
/// [`Error::ImageSize`] when the image is not 4 MiB long.
pub fn update_slot_crc(image: &mut [u8], slot: &SlotSpec) -> Result<u32, Error> {
    let crc = verify_slot_crc(image, slot)?.actual;
    image[slot.stored_crc()].copy_from_slice(&crc.to_be_bytes());
    Ok(crc)
}

/// Checks both kinds of sums the ILA may check: the 8-bit one of the image and the CRC-32 of every slot.
///
/// # Errors
///
/// - [`Error::ImageSize`] when the image is not 4 MiB long;
/// - [`Error::ImageChecksum`] when the 8-bit sum is not 0;
/// - [`Error::SlotChecksum`] with the first slot whose CRC-32 does not match its trailer.
pub fn verify_checksums(image: &[u8]) -> Result<(), Error> {
    if image.len() != IMAGE_SIZE {
        return Err(Error::ImageSize { actual: image.len() });
    }
    let sum = ila_image_checksum8(image);
    if sum != 0 {
        return Err(Error::ImageChecksum { actual: sum });
    }
    for slot in &FIRMWARE_SLOTS {
        let SlotCrcReport { stored, actual } = verify_slot_crc(image, slot)?;
        if stored != actual {
            return Err(Error::SlotChecksum { slot: slot.name, stored, actual });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{FIRMWARE_SLOTS, SlotSpec, update_slot_crc, verify_boot_cfg_slots, verify_checksums, verify_slot_crc};
    use crate::checksum::recalculate_checksum8;
    use crate::{BootCfgSlot, Error, IMAGE_SIZE};

    #[test]
    fn a_record_of_boot_cfg_has_the_address_and_the_length_of_its_slot() {
        let record = |flash_addr, size| BootCfgSlot { flash_addr, size, checksum_addr: 0, extra_word: 0 };
        // The records of the P212 (`re/firmware-layout/stock-6.64-layout.md`, 3.2).
        let good = [record(0xb829_0000, 0x1_0000), record(0xb820_0000, 0x4_0000), record(0xb801_0100, 0x9_ff00)];
        assert_eq!(verify_boot_cfg_slots(&good), Ok(()));

        let cases = [
            ("another address", 0, "aap1.mem", 0xb82a_0000, 0x1_0000),
            ("another length", 1, "aap2.mem", 0xb820_0000, 0x4_0001),
            ("an address in the second bank", 2, "firmware.stp", 0xb841_0100, 0x9_ff00),
            ("an address below the flash", 2, "firmware.stp", 0x0001_0100, 0x9_ff00),
        ];
        for (case, index, slot, flash_addr, size) in cases {
            let mut records = good;
            records[index] = record(flash_addr, size);
            let error = Error::SlotTable { slot, flash_addr, size };
            assert_eq!(verify_boot_cfg_slots(&records), Err(error), "{case}");
        }
    }

    #[test]
    fn an_image_is_intact_when_its_sum_and_every_slot_are() {
        let mut image = vec![0xff; IMAGE_SIZE];
        for slot in &FIRMWARE_SLOTS {
            update_slot_crc(&mut image, slot).unwrap();
        }
        recalculate_checksum8(&mut image).unwrap();
        assert_eq!(verify_checksums(&image), Ok(()));

        image[0x30_0000] = 1;
        assert_eq!(verify_checksums(&image), Err(Error::ImageChecksum { actual: 2 }));
        image[0x30_0000] = 0xff;
        for slot in &FIRMWARE_SLOTS {
            // Two changes that keep the 8-bit sum.
            image[slot.start] = 0xfe;
            image[slot.start + 1] = 0;
            let crc = verify_slot_crc(&image, slot).unwrap();
            let error = Error::SlotChecksum { slot: slot.name, stored: crc.stored, actual: crc.actual };
            assert_eq!(verify_checksums(&image), Err(error));
            image[slot.start..slot.start + 2].fill(0xff);
        }
    }

    #[test]
    fn the_crc_covers_the_slot_up_to_its_balance_byte() {
        let slot = &FIRMWARE_SLOTS[4];
        let mut image = vec![0xff; IMAGE_SIZE];
        let crc = update_slot_crc(&mut image, slot).unwrap();
        assert_eq!(image[0x29_fdf8..0x29_fdfc], crc.to_be_bytes());
        assert!(image[..0x29_fdf8].iter().chain(&image[0x29_fdfc..]).all(|byte| *byte == 0xff));

        let cases = [
            ("the byte before the slot", 0x28_ffff, false),
            ("the first byte", 0x29_0000, true),
            ("the balance byte", 0x29_fdef, true),
            ("the byte after the balance", 0x29_fdf0, false),
        ];
        for (case, offset, covered) in cases {
            image[offset] ^= 1;
            let report = verify_slot_crc(&image, slot).unwrap();
            image[offset] ^= 1;
            assert_eq!((report.stored, report.actual != crc), (crc, covered), "{case}");
        }
    }

    #[test]
    fn an_offset_belongs_to_the_slot_around_it() {
        let cases = [
            (0x01_00ff, None),
            (0x01_0100, Some("firmware.stp")),
            (0x0a_ffff, Some("firmware.stp")),
            (0x0b_0000, Some("uncompressed IOP")),
            (0x1c_0000, None),
        ];
        for (offset, name) in cases {
            assert_eq!(SlotSpec::containing(offset).map(|slot| slot.name), name, "{offset:#x}");
        }
    }

    #[test]
    fn an_image_of_another_size_has_no_slots() {
        let mut image = vec![0xff; IMAGE_SIZE + 1];
        for actual in [0, IMAGE_SIZE - 1, IMAGE_SIZE + 1] {
            let error = Error::ImageSize { actual };
            assert_eq!(verify_slot_crc(&image[..actual], &FIRMWARE_SLOTS[0]), Err(error.clone()));
            assert_eq!(update_slot_crc(&mut image[..actual], &FIRMWARE_SLOTS[0]), Err(error.clone()));
            assert_eq!(verify_checksums(&image[..actual]), Err(error));
        }
    }
}
