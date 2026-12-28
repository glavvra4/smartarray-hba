//! Modified copies of a flash image: another boot block or another component, with the ILA checksum at zero.
//!
//! A copy differs from the base only in what was asked for, in the CRC-32 of the changed slot and in the balance byte
//! of the ILA checksum.

use crate::checksum::{ILA_BALANCE, ila_image_checksum8, recalculate_checksum8};
use crate::image::ERASED;
use crate::{
    BOOTBLOCK_SIZE, ContainerName, CpqLzhContainer, Error, FirmwareImage, IMAGE_SIZE, IlaCore, SlotSpec,
    build_mips_park_elf, update_slot_crc, validate_ila_elf, verify_checksums,
};

/// Where the parked program of AAP2 runs: the start of the DDR2 of the stock AAP2.
const AAP2_PARK: u32 = 0x8032_0000;
/// Where the parked program of the IOP runs: the start of the DDR2 of the code of the stock IOP.
const IOP_PARK: u32 = 0x8080_0000;

/// Returns a copy of the image with another boot block; the rest of its 64 KiB is erased.
///
/// The checksum region starts after the boot block, so the balance byte changes only when the sum of the base is not
/// zero. The copy has no `cinfo` table of the ILA any more, unless `bootblock` brings one, and [`FirmwareImage::parse`]
/// refuses it: replace the containers first.
///
/// # Errors
///
/// - [`Error::ImageSize`] when the base is not 4 MiB long;
/// - [`Error::BootblockSize`] when the boot block is empty or longer than 64 KiB.
pub fn patch_ila_bootblock(base_image: &[u8], bootblock: &[u8]) -> Result<Vec<u8>, Error> {
    if base_image.len() != IMAGE_SIZE {
        return Err(Error::ImageSize { actual: base_image.len() });
    }
    if bootblock.is_empty() || bootblock.len() > BOOTBLOCK_SIZE {
        return Err(Error::BootblockSize { actual: bootblock.len() });
    }
    let mut image = base_image.to_vec();
    write_slot(&mut image[..BOOTBLOCK_SIZE], bootblock);
    recalculate_checksum8(&mut image)?;
    Ok(image)
}

/// Returns a copy of the image where the container `name` holds `payload`; the rest of its slot is erased.
///
/// The slot goes on after the old container while the flash is erased. It ends before the first other byte, known
/// structure or not, before the trailer of its [`SlotSpec`] and before the balance byte of the ILA checksum.
/// `slot_limit`, an offset in the image, can only bring the end closer.
///
/// The order of the changes matters, as each checksum covers the previous change: the contents, then the CRC-32/BZIP2
/// in the trailer, if the slot has one, then the balance byte `0x38ffff` of the 8-bit sum. The rest of the trailer
/// stays as it is in the base. That the stock ILA accepts such a slot is not checked on a board
/// (`re/firmware-layout/stock-6.64-layout.md`, 3.3).
///
/// # Errors
///
/// - those of [`FirmwareImage::parse`] and [`CpqLzhContainer::decompress`]: the end of a damaged container is unknown;
/// - [`Error::BadContainerName`] and [`Error::MissingComponent`] when no container can have or has the name;
/// - [`Error::UnpackedSizeTooLarge`] when the payload is above [`crate::MAX_UNPACKED_SIZE`];
/// - [`Error::SlotOverflow`] when the new container is longer than the slot.
pub fn replace_container(
    base_image: &[u8],
    name: &str,
    payload: &[u8],
    slot_limit: Option<usize>,
) -> Result<Vec<u8>, Error> {
    let parsed = FirmwareImage::parse(base_image)?;
    let old = parsed.container(&ContainerName::new(name)?)?;
    let start = old.offset();
    let end = slot_end(base_image, old)?.min(slot_limit.unwrap_or(IMAGE_SIZE)).max(start);

    let new = CpqLzhContainer::encode(name, old.meta(), payload)?;
    if new.len() > end - start {
        return Err(Error::SlotOverflow { needed: new.len(), capacity: end - start });
    }
    let mut image = base_image.to_vec();
    write_slot(&mut image[start..end], &new);
    if let Some(slot) = SlotSpec::containing(start) {
        update_slot_crc(&mut image, slot)?;
    }
    recalculate_checksum8(&mut image)?;
    debug_assert_eq!(ila_image_checksum8(&image), 0, "the balance byte is in the region and outside the slot");
    Ok(image)
}

/// Returns a copy of the image where the ILA starts `hba_elf` on AAP1 and puts AAP2 and the IOP to sleep.
///
/// The ILA loads a program for all three cores in the FFR mode, and the stock ones would drive the same hardware, so
/// each of the two gets the program of [`build_mips_park_elf`]. The boot block of the copy is the one of the base:
/// the stock firmware leaves the ILA in the flash alone only when both are equal.
///
/// The programs of the ZMR mode, without the memory module, and the uncompressed IOP image stay as they are.
///
/// # Errors
///
/// - those of [`validate_ila_elf`], before anything is packed;
/// - those of [`replace_container`], [`Error::SlotOverflow`] above all;
/// - [`Error::SlotChecksum`] when a slot that stays as it is does not match its CRC-32 in the base.
pub fn build_hba_image(base_image: &[u8], hba_elf: &[u8]) -> Result<Vec<u8>, Error> {
    validate_ila_elf(hba_elf, IlaCore::Aap1)?;
    let (aap2, iop) = (build_mips_park_elf(AAP2_PARK), build_mips_park_elf(IOP_PARK));
    let mut image = base_image.to_vec();
    for (core, elf) in [(IlaCore::Aap1, hba_elf), (IlaCore::Aap2, &aap2), (IlaCore::Iop, &iop)] {
        image = replace_container(&image, core.container(), elf, None)?;
    }
    verify_checksums(&image)?;
    debug_assert!(image[..BOOTBLOCK_SIZE] == base_image[..BOOTBLOCK_SIZE], "no slot is in the boot block");
    Ok(image)
}

/// Returns the offset of the first byte after the container that something else may own.
fn slot_end(image: &[u8], container: &CpqLzhContainer<'_>) -> Result<usize, Error> {
    let (_, stream_len) = container.decompress()?;
    let stream_end = container.stream_offset() + stream_len;
    // The balance byte of the slot or of the image may happen to have the value of an erased one.
    let bound = match SlotSpec::containing(container.offset()) {
        Some(slot) => slot.contents_end(),
        None if container.offset() <= ILA_BALANCE => ILA_BALANCE,
        None => image.len(),
    };
    let erased = image[..bound].iter().skip(stream_end).take_while(|byte| **byte == ERASED).count();
    Ok((stream_end + erased).min(bound))
}

/// Writes `bytes` to the start of `slot` and erases the rest of it.
fn write_slot(slot: &mut [u8], bytes: &[u8]) {
    let (head, tail) = slot.split_at_mut(bytes.len());
    head.copy_from_slice(bytes);
    tail.fill(ERASED);
}
