//! The slots of the executable components and the CRC-32 in their trailers.
//!
//! The layout comes from `re/firmware-layout/stock-6.64-layout.md`, 3.2 and 3.3: all six stored values of the stock
//! 6.64 match. The code of the ILA that calculates the value is not in the image, so that it does it this way is a
//! conclusion.
//!
//! The slots of the three programs come from the records of `boot_cfg`, as for the ILA. A record that differs from the
//! P212 counts only when the image proves it: the named container is there, and the CRC-32 of the trailer matches. The
//! three programs may have exchanged their known slots in any order, even twice; then it is enough that no other container
//! is there, and the CRC-32 may tell of damage.

use std::ops::Range;

use crate::checksum::{ILA_BALANCE, ILA_REGION, crc32_bzip2, ila_image_checksum8};
use crate::image::BOOT_CFG;
use crate::{BootCfg, BootCfgSlot, CpqLzhContainer, Error, IMAGE_SIZE, IlaCore};

/// The distance from the balance byte of a slot, the first byte the contents may not take, to the end of the slot.
pub(crate) const BALANCE: usize = 0x211;
/// The distance from the end of the bytes under the CRC to the end of the slot. The balance byte is under the CRC.
pub(crate) const CRC_REGION_END: usize = 0x210;
/// The distance from the stored CRC to the end of the slot.
const STORED_CRC: usize = 0x208;

/// A slot of the image that ends with a trailer.
///
/// Only [`FIRMWARE_SLOTS`] and [`SlotLayout`] have values of the type: each lies inside the image and is longer than its
/// trailer.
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

/// The slots with a trailer of the P212 with the firmware 6.64, in the order of their offsets.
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

/// The slots with a trailer of one image or bank.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotLayout {
    slots: Vec<SlotSpec>,
    table: Result<(), Error>,
}

impl SlotLayout {
    /// Returns the slots the `boot_cfg` of the image describes, or [`FIRMWARE_SLOTS`] when its records are not valid.
    ///
    /// `boot_cfg` has no records of the uncompressed IOP image and of the programs of the ZMR mode. They are where the
    /// P212 has them, unless a slot of a record takes the place.
    pub fn of_image(image: &[u8]) -> Self {
        let recorded = BootCfg::parse(image, BOOT_CFG).and_then(|boot_cfg| recorded_slots(image, &boot_cfg.slots));
        let (mut slots, table) = match recorded {
            Ok(slots) => (slots, Ok(())),
            Err(error) => (BOOT_CFG_SLOTS.map(SlotSpec::clone).to_vec(), Err(error)),
        };
        for known in &FIRMWARE_SLOTS {
            if !slots.iter().any(|slot| slot.name == known.name || slot.overlaps(known)) {
                slots.push(known.clone());
            }
        }
        slots.sort_by_key(|slot| slot.start);
        Self { slots, table }
    }

    /// Returns the slots in the order of their offsets.
    pub fn slots(&self) -> &[SlotSpec] {
        &self.slots
    }

    /// Returns the slots the records of `boot_cfg` describe, in the order of the records: AAP1, AAP2, IOP.
    ///
    /// # Errors
    ///
    /// Those of [`SlotLayout::verify_boot_cfg`].
    pub(crate) fn core_slots(&self) -> Result<[SlotSpec; 3], Error> {
        self.table.clone()?;
        let [aap1, aap2, iop] = IlaCore::ALL.map(|core| self.slots.iter().find(|slot| slot.name == core.container()));
        // A valid table has given a slot to every core.
        let missing = Error::BadBootCfg { offset: BOOT_CFG };
        let (Some(aap1), Some(aap2), Some(iop)) = (aap1, aap2, iop) else { return Err(missing) };
        Ok([aap1.clone(), aap2.clone(), iop.clone()])
    }

    /// Returns the slot the offset lies in, `None` where no slot has a trailer.
    pub fn containing(&self, offset: usize) -> Option<&SlotSpec> {
        self.slots.iter().find(|slot| (slot.start..slot.end).contains(&offset))
    }

    /// Checks that the slots come from the records of `boot_cfg`.
    ///
    /// # Errors
    ///
    /// - [`Error::BadBootCfg`] when the image has no `boot_cfg`;
    /// - [`Error::SlotTable`] with the first record that describes no slot of the image.
    pub fn verify_boot_cfg(&self) -> Result<(), Error> {
        self.table.clone()
    }
}

/// Returns the slots of all records: `aap1.mem`, `aap2.mem` and `firmware.stp`.
fn recorded_slots(image: &[u8], records: &[BootCfgSlot; 3]) -> Result<Vec<SlotSpec>, Error> {
    let mut slots: Vec<SlotSpec> = Vec::new();
    for (record, known) in records.iter().zip(BOOT_CFG_SLOTS) {
        let slot = recorded_slot(image, record, known).filter(|slot| !slots.iter().any(|other| other.overlaps(slot)));
        let BootCfgSlot { flash_addr, size, .. } = *record;
        slots.push(slot.ok_or(Error::SlotTable { slot: known.name, flash_addr, size })?);
    }
    Ok(slots)
}

/// Returns the slot of the record when it is the known one or the image has such a slot.
fn recorded_slot(image: &[u8], record: &BootCfgSlot, known: &SlotSpec) -> Option<SlotSpec> {
    let start = usize::try_from(record.offset()?).ok()?;
    let size = usize::try_from(record.size).ok()?;
    let slot = SlotSpec { name: known.name, start, end: start.checked_add(size)? };
    // The known slot may be damaged: that is a matter of its CRC, not of the table.
    if slot == *known {
        return Some(slot);
    }
    if size <= BALANCE || start < ILA_REGION.start || slot.end > ILA_BALANCE {
        return None;
    }
    let container = CpqLzhContainer::parse(image, start);
    if container.as_ref().is_ok_and(|container| container.name().as_str() != slot.name) {
        return None;
    }
    // An exchanged slot may be damaged as well as the known one, the header of its container included.
    if BOOT_CFG_SLOTS.iter().any(|other| (other.start, other.end) == (slot.start, slot.end)) {
        return Some(slot);
    }
    container.ok()?;
    let crc = verify_slot_crc(image, &slot).ok()?;
    (crc.stored == crc.actual).then_some(slot)
}

impl SlotSpec {
    /// Returns the length of the longest container the slot can hold.
    pub(crate) fn capacity(&self) -> usize {
        self.contents_end() - self.start
    }

    fn overlaps(&self, other: &Self) -> bool {
        self.start < other.end && other.start < self.end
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

/// Checks both kinds of sums the ILA may check: the 8-bit one of the image and the CRC-32 of every slot of its
/// [`SlotLayout`].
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
    for slot in SlotLayout::of_image(image).slots() {
        let SlotCrcReport { stored, actual } = verify_slot_crc(image, slot)?;
        if stored != actual {
            return Err(Error::SlotChecksum { slot: slot.name, stored, actual });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{FIRMWARE_SLOTS, SlotLayout, SlotSpec, update_slot_crc, verify_checksums, verify_slot_crc};
    use crate::checksum::recalculate_checksum8;
    use crate::{CpqLzhContainer, Error, IMAGE_SIZE};

    /// The records of the P212 (`re/firmware-layout/stock-6.64-layout.md`, 3.2).
    const RECORDS: [(u32, u32); 3] = [(0xb829_0000, 0x1_0000), (0xb820_0000, 0x4_0000), (0xb801_0100, 0x9_ff00)];

    /// Returns an erased image with a `boot_cfg` of the records.
    fn image_with(records: [(u32, u32); 3]) -> Vec<u8> {
        let mut image = vec![0xff; IMAGE_SIZE];
        image[0x28_0000..0x28_0005].copy_from_slice(b"\x00\xa5\x5a\x96\x69");
        for (index, (flash_addr, size)) in records.into_iter().enumerate() {
            let record = 0x28_1010 + index * 0x18;
            image[record..record + 4].copy_from_slice(&flash_addr.to_be_bytes());
            image[record + 4..record + 8].copy_from_slice(&size.to_be_bytes());
        }
        image
    }

    /// Puts a container and the CRC-32 of a slot into the image.
    fn put_slot(image: &mut [u8], container: &str, start: usize, end: usize) {
        let container = CpqLzhContainer::encode(container, [0; 5], b"program").unwrap();
        image[start..start + container.len()].copy_from_slice(&container);
        update_slot_crc(image, &SlotSpec { name: "", start, end }).unwrap();
    }

    fn names_and_ranges(layout: &SlotLayout) -> Vec<(&'static str, usize, usize)> {
        layout.slots().iter().map(|slot| (slot.name, slot.start, slot.end)).collect()
    }

    #[test]
    fn the_records_of_the_p212_give_its_slots_even_when_they_are_damaged() {
        let layout = SlotLayout::of_image(&image_with(RECORDS));
        assert_eq!((layout.slots(), layout.verify_boot_cfg()), (FIRMWARE_SLOTS.as_slice(), Ok(())));
    }

    #[test]
    fn a_slot_of_another_board_is_taken_from_its_record() {
        let mut image = image_with([(0xb825_0000, 0x3_0000), RECORDS[1], RECORDS[2]]);
        put_slot(&mut image, "aap1.mem", 0x25_0000, 0x28_0000);
        let layout = SlotLayout::of_image(&image);
        assert_eq!(layout.verify_boot_cfg(), Ok(()));
        // The new slot takes the place of `aap2_zmr.mem`.
        let expected = [
            ("firmware.stp", 0x01_0100, 0x0b_0000),
            ("uncompressed IOP", 0x0b_0000, 0x1c_0000),
            ("aap2.mem", 0x20_0000, 0x24_0000),
            ("aap1.mem", 0x25_0000, 0x28_0000),
            ("aap1_zmr.mem", 0x2a_0000, 0x2b_0000),
        ];
        assert_eq!(names_and_ranges(&layout), expected);
    }

    #[test]
    fn the_programs_may_have_any_order_of_the_known_slots_even_damaged() {
        let names = ["aap1.mem", "aap2.mem", "firmware.stp"];
        let slots = [(0x29_0000, 0x2a_0000), (0x20_0000, 0x24_0000), (0x01_0100, 0x0b_0000)];
        for order in [[0, 1, 2], [1, 0, 2], [2, 1, 0], [0, 2, 1], [1, 2, 0], [2, 0, 1]] {
            let mut image = image_with(order.map(|slot| RECORDS[slot]));
            for (name, slot) in names.into_iter().zip(order) {
                put_slot(&mut image, name, slots[slot].0, slots[slot].1);
            }
            // The magic of one container, then a byte of its stream.
            for (damaged, offset) in [(0, 0), (1, 0), (2, 0), (0, 0x20)] {
                let mut image = image.clone();
                image[slots[order[damaged]].0 + offset] ^= 1;
                let layout = SlotLayout::of_image(&image);
                assert_eq!(layout.verify_boot_cfg(), Ok(()), "{order:?} {damaged} {offset:#x}");
                let found = layout.core_slots().unwrap().map(|slot| (slot.name, slot.start, slot.end));
                let expected = [0, 1, 2].map(|core| (names[core], slots[order[core]].0, slots[order[core]].1));
                assert_eq!(found, expected, "{order:?} {damaged} {offset:#x}");
            }
        }
    }

    #[test]
    fn a_record_the_image_does_not_prove_leaves_the_known_slots() {
        let cases = [
            ("no container there", 0, "aap1.mem", 0xb82c_0000, 0x1_0000),
            ("the container of another program", 0, "aap1.mem", 0xb82a_0000, 0x1_0000),
            ("the slot of AAP2 with its own container", 0, "aap1.mem", 0xb820_0000, 0x4_0000),
            ("a wrong CRC", 1, "aap2.mem", 0xb822_0000, 0x1_0001),
            ("a slot over the one before", 1, "aap2.mem", 0xb829_8000, 0x4000),
            ("nothing but a trailer", 1, "aap2.mem", 0xb822_0000, 0x211),
            ("an address in the second bank", 2, "firmware.stp", 0xb841_0100, 0x9_ff00),
            ("an address below the flash", 2, "firmware.stp", 0x0001_0100, 0x9_ff00),
            ("an address in the boot block", 2, "firmware.stp", 0xb800_0100, 0x1000),
            ("an end at the balance byte of the image", 2, "firmware.stp", 0xb838_0000, 0x1_0000),
            ("an end past any address", 2, "firmware.stp", 0xb801_0100, u32::MAX),
        ];
        for (case, index, slot, flash_addr, size) in cases {
            let mut records = RECORDS;
            records[index] = (flash_addr, size);
            let mut image = image_with(records);
            // Slots that would pass but for the reason of the case.
            put_slot(&mut image, "aap1_zmr.mem", 0x2a_0000, 0x2b_0000);
            put_slot(&mut image, "aap2.mem", 0x20_0000, 0x24_0000);
            put_slot(&mut image, "aap2.mem", 0x22_0000, 0x23_0000);
            put_slot(&mut image, "aap2.mem", 0x29_8000, 0x29_c000);
            put_slot(&mut image, "firmware.stp", 0x00_0100, 0x00_1100);
            put_slot(&mut image, "firmware.stp", 0x38_0000, 0x39_0000);
            let layout = SlotLayout::of_image(&image);
            assert_eq!(layout.verify_boot_cfg(), Err(Error::SlotTable { slot, flash_addr, size }), "{case}");
            assert_eq!(layout.slots(), FIRMWARE_SLOTS, "{case}");
        }
        let layout = SlotLayout::of_image(&vec![0xff; IMAGE_SIZE]);
        assert_eq!(layout.verify_boot_cfg(), Err(Error::BadBootCfg { offset: 0x28_0000 }));
        assert_eq!(layout.slots(), FIRMWARE_SLOTS);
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
        let layout = SlotLayout::of_image(&image_with(RECORDS));
        for (offset, name) in cases {
            assert_eq!(layout.containing(offset).map(|slot| slot.name), name, "{offset:#x}");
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
