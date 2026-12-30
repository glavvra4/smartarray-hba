//! Modified copies of a flash image: another boot block or another component, with the ILA checksum at zero.
//!
//! A copy differs from the base only in what was asked for, in the CRC-32 of the changed slot and in the balance byte
//! of the ILA checksum.

use crate::boot_cfg::{patch_boot_cfg_aap1_unpack_size, patch_boot_cfg_class_bytes, swap_boot_cfg_slots};
use crate::checksum::{ILA_BALANCE, ila_image_checksum8, recalculate_checksum8};
use crate::image::{ERASED, OPTION_ROM};
use crate::wcs::{verify_known_flash_wcs, verify_known_wcs_set};
use crate::{
    BOOTBLOCK_SIZE, ContainerName, CpqLzhContainer, Error, FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FirmwareImage,
    FlashWcsInfo, IMAGE_SIZE, IlaCore, OPTION_ROM_MAX_SIZE, OptionRomImage, PciClass, SlotLayout, SlotSpec,
    UnpackBuffer, build_mips_park_elf, effective_aap1_unpack_buffer, encode_flash_wcs, parse_standalone_chain,
    update_slot_crc, validate_ila_elf_with_unpack, verify_checksums,
};

/// Where the parked program of AAP2 runs: the start of the DDR2 of the stock AAP2.
const AAP2_PARK: u32 = 0x8032_0000;
/// Where the parked program of the IOP runs: the start of the DDR2 of the code of the stock IOP.
const IOP_PARK: u32 = 0x8080_0000;
/// The bytes after the name in the stock `.mem` containers; the first one is a checksum [`CpqLzhContainer::encode`] sets.
const STOCK_META: [u8; 5] = [0, 0, 0, 0x7b, 0x30];

/// How a new container fills its slot.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlotUsage {
    /// The name of the container.
    pub name: ContainerName,
    /// The offset of the container in the image.
    pub offset: usize,
    /// The length of the payload.
    pub unpacked_len: usize,
    /// The length of the container, its header included.
    pub packed_len: usize,
    /// The longest container the slot can hold.
    pub slot_capacity: usize,
    /// The new CRC-32 in the trailer; `None` when the slot has no trailer.
    pub crc: Option<u32>,
}

impl SlotUsage {
    /// Returns how much longer the container may be.
    pub fn free_bytes(&self) -> usize {
        // The builder makes no value whose container is longer than the slot.
        self.slot_capacity.saturating_sub(self.packed_len)
    }
}

/// A copy of an image with another payload in one container.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReplacedContainer {
    /// The bytes of the image.
    pub image: Vec<u8>,
    /// The slot of the container.
    pub usage: SlotUsage,
}

/// Which slot `aap1.mem` of an HBA image goes to, and whether its unpack buffer may grow.
///
/// The stock `boot_cfg` gives it 64 KiB; `aap2.mem` has 256 KiB and `firmware.stp` 639 KiB, and both hold only a parked
/// program in an HBA image. `aap1.mem` takes the slot of one of them in exchange for its own. No policy moves it to a
/// slot shorter than the one of the base.
///
/// All policies but [`Self::KeepBase`] also let the unpack buffer of AAP1 grow: see [`effective_aap1_unpack_buffer`].
///
/// That the ILA `02.31` takes the slots exchanged and the buffer grown follows from its code
/// (`re/firmware-layout/stock-6.64-layout.md`, 3.2); no board has started such an image yet.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Aap1SlotPlacement {
    /// The slot of the base while the container fits it, otherwise the shortest one it fits.
    #[default]
    Auto,
    /// The slot of the base. Both the slot table and the unpack buffers of `boot_cfg`, `0x1000..0x1010`, stay as they
    /// are.
    KeepBase,
    /// The slot of `aap2.mem` when it is longer than the one of the base: 256 KiB in place of 64 KiB.
    PreferWide,
    /// The longest of the three slots: 639 KiB of `firmware.stp` in the stock `boot_cfg`.
    PreferMax,
}

impl Aap1SlotPlacement {
    /// Returns the core whose slot a container of `packed_len` bytes takes; `slots` are those of [`IlaCore::ALL`].
    ///
    /// When no slot of the policy is long enough, the result is the longest of them.
    fn choose(self, slots: &[SlotSpec; 3], packed_len: usize) -> IlaCore {
        let capacity = |core: IlaCore| slots[core as usize].capacity();
        let current = capacity(IlaCore::Aap1);
        let longest = || {
            // Of two equal slots the first one stays, so that nothing is exchanged in vain.
            let longer = |best, core| if capacity(core) > capacity(best) { core } else { best };
            IlaCore::ALL.into_iter().fold(IlaCore::Aap1, longer)
        };
        match self {
            Self::KeepBase => IlaCore::Aap1,
            Self::PreferWide if capacity(IlaCore::Aap2) > current => IlaCore::Aap2,
            Self::PreferWide => IlaCore::Aap1,
            Self::PreferMax => longest(),
            Self::Auto if packed_len <= current => IlaCore::Aap1,
            Self::Auto => {
                let fitting = IlaCore::ALL.into_iter().filter(|core| packed_len <= capacity(*core));
                fitting.min_by_key(|core| capacity(*core)).unwrap_or_else(longest)
            }
        }
    }
}

/// Options controlling extra payload injection when building an HBA flash image.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct HbaBuildOptions<'a> {
    /// Extract the card's WCS tables from `base_image`'s `aap2.mem` (or reuse an existing valid `PM8011WC` package
    /// when `base_image` is already an HBA image) and embed them at `0x300000`.
    pub embed_wcs: bool,
    /// Allow embedding WCS tables whose SHA-256 does not match the known 6.64 digests (`KNOWN_WCS`).
    pub allow_unknown_wcs: bool,
    /// Optional standalone Option ROM chain to install into `0x340000..0x37ff00`.
    pub option_rom: Option<&'a [u8]>,
    /// Optional PCI class code to patch into `boot_cfg + 0x10da` (`0x2810da..0x2810dd`).
    ///
    /// When `None` and `option_rom` is `Some`, `boot_cfg + 0x10da` is automatically synced to the Option ROM's `PCIR`
    /// class code. When both are `None`, `boot_cfg + 0x10da` is left untouched.
    pub pci_class: Option<PciClass>,
    /// Which slot `aap1.mem` goes to.
    pub aap1_slot: Aap1SlotPlacement,
}

/// An image with programs of one's own for all three cores.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HbaImage {
    /// The bytes of the image.
    pub image: Vec<u8>,
    /// The slots of `aap1.mem`, `aap2.mem` and `firmware.stp`.
    pub slots: [SlotUsage; 3],
    /// The core whose container has exchanged the slots of the base with `aap1.mem`; `None` when all slots are those of
    /// the base.
    pub swapped_with: Option<IlaCore>,
    /// The buffer the ILA unpacks `aap1.mem` to.
    pub aap1_unpack_buffer: UnpackBuffer,
    /// Whether that buffer is longer than the one of the base.
    pub is_aap1_unpack_expanded: bool,
    /// The flash-resident WCS microcode package at `0x300000`, if present.
    pub flash_wcs: Option<FlashWcsInfo>,
}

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
/// A slot of [`SlotLayout`] ends before the balance byte of its trailer, whatever lies after the old container. No table
/// describes the other slots: such a one goes on after the old container while the flash is erased and ends before the
/// balance byte of the ILA checksum at the latest. `slot_limit`, an offset in the image, can only bring the end closer.
///
/// The order of the changes matters, as each checksum covers the previous change: the contents, then the CRC-32/BZIP2
/// in the trailer, if the slot has one, then the balance byte `0x38ffff` of the 8-bit sum. The rest of the trailer
/// stays as it is in the base. The stock ILA of a P212 has started such slots from both banks.
///
/// # Errors
///
/// - those of [`FirmwareImage::parse`];
/// - those of [`CpqLzhContainer::decompress`] for a slot without a trailer: the end of a damaged container is unknown;
/// - [`Error::BadContainerName`] and [`Error::MissingComponent`] when no container can have or has the name;
/// - [`Error::UnpackedSizeTooLarge`] when the payload is above [`crate::MAX_UNPACKED_SIZE`];
/// - [`Error::SlotOverflow`] when the new container is longer than the slot.
pub fn replace_container(
    base_image: &[u8],
    name: &str,
    payload: &[u8],
    slot_limit: Option<usize>,
) -> Result<ReplacedContainer, Error> {
    let parsed = FirmwareImage::parse(base_image)?;
    let old = parsed.container(&ContainerName::new(name)?)?;
    let start = old.offset();
    let layout = SlotLayout::of_image(base_image);
    let slot = layout.containing(start);
    let end = match slot {
        Some(slot) => slot.contents_end(),
        None => erased_end(base_image, old)?,
    };
    let end = end.min(slot_limit.unwrap_or(IMAGE_SIZE)).max(start);

    let new = CpqLzhContainer::encode(name, old.meta(), payload)?;
    let (packed_len, slot_capacity) = (new.len(), end - start);
    let mut image = base_image.to_vec();
    write_container(&mut image[start..end], old.name(), &new)?;
    let crc = slot.map(|slot| update_slot_crc(&mut image, slot)).transpose()?;
    recalculate_checksum8(&mut image)?;
    debug_assert_eq!(ila_image_checksum8(&image), 0, "the balance byte is in the region and outside the slot");
    let name = old.name().clone();
    let usage = SlotUsage { name, offset: start, unpacked_len: payload.len(), packed_len, slot_capacity, crc };
    Ok(ReplacedContainer { image, usage })
}

/// Returns a copy of the image where the ILA starts `hba_elf` on AAP1 and puts AAP2 and the IOP to sleep.
///
/// The ILA loads a program for all three cores in the FFR mode, and the stock ones would drive the same hardware, so
/// each of the two gets the program of [`build_mips_park_elf`]. The boot block of the copy is the one of the base:
/// the stock firmware leaves the ILA in the flash alone only when both are equal.
///
/// The programs of the ZMR mode, without the memory module, and the uncompressed IOP image stay as they are. A program
/// too long for the slot or for the unpack buffer of `aap1.mem` gets a longer one: see [`Aap1SlotPlacement::Auto`].
///
/// # Errors
///
/// - those of [`FirmwareImage::parse`] for the base;
/// - those of [`validate_ila_elf_with_unpack`] with the buffer of [`effective_aap1_unpack_buffer`], before anything is
///   packed;
/// - [`Error::SlotOverflow`] with the name of the container that is too long for its slot; for `aap1.mem` the slot is the
///   longest one its placement allows;
/// - [`Error::SlotChecksum`] when a slot that stays as it is does not match its CRC-32 in the base;
/// - [`Error::SlotTable`] when a record of `boot_cfg` describes no slot of the image.
pub fn build_hba_image(base_image: &[u8], hba_elf: &[u8]) -> Result<HbaImage, Error> {
    build_hba_image_with_options(base_image, hba_elf, HbaBuildOptions::default())
}

/// Returns a copy of the image like [`build_hba_image`], with optional flash-resident WCS embedding, Option ROM
/// replacement and a chosen slot of `aap1.mem`.
///
/// # Errors
///
/// - those of [`build_hba_image`];
/// - those of [`FirmwareImage::extract_wcs`] and [`Error::BadFlashWcs`] when `embed_wcs` is set;
/// - those of [`parse_standalone_chain`] and [`Error::OptionRomTooLarge`] when `option_rom` is set.
pub fn build_hba_image_with_options(
    base_image: &[u8],
    hba_elf: &[u8],
    options: HbaBuildOptions<'_>,
) -> Result<HbaImage, Error> {
    let base_parsed = FirmwareImage::parse(base_image)?;

    let rom_class_be = if let Some(rom) = options.option_rom {
        let chain = parse_standalone_chain(rom)?;
        if rom.len() > OPTION_ROM_MAX_SIZE {
            return Err(Error::OptionRomTooLarge { size: rom.len(), max: OPTION_ROM_MAX_SIZE });
        }
        resolve_option_rom_class_be(&chain, options.pci_class)?
    } else {
        None
    };
    let target_class_be = options.pci_class.map(PciClass::class_code_be).or(rom_class_be);

    let wcs_pkg = if options.embed_wcs {
        let region: [u8; FLASH_WCS_PACKAGE_SIZE] = base_image
            [FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE]
            .try_into()
            .map_err(|_| Error::ImageSize { actual: base_image.len() })?;
        let is_erased = region.iter().all(|byte| *byte == ERASED);
        let existing_info = base_parsed.flash_wcs;
        if !is_erased && existing_info.is_none() {
            return Err(Error::BadFlashWcs {
                reason: "region 0x300000..0x30101f in base image is not erased (not 0xff)".to_owned(),
            });
        }
        let pkg = match base_parsed.extract_wcs() {
            Ok(wcs) => {
                if !options.allow_unknown_wcs {
                    verify_known_wcs_set(&wcs)?;
                }
                encode_flash_wcs(&wcs)
            }
            Err(extract_err) => {
                let Some(info) = existing_info else {
                    return Err(extract_err);
                };
                if !options.allow_unknown_wcs {
                    verify_known_flash_wcs(&region, info)?;
                }
                region
            }
        };
        Some(pkg)
    } else {
        None
    };

    let boot_cfg = base_parsed.boot_cfg();
    let base_unpack_buffer = boot_cfg.unpack_buffer(IlaCore::Aap1);
    let aap1_unpack_buffer = effective_aap1_unpack_buffer(boot_cfg.unpack_buffers, hba_elf.len(), options.aap1_slot);
    let is_aap1_unpack_expanded = aap1_unpack_buffer != base_unpack_buffer;
    validate_ila_elf_with_unpack(hba_elf, IlaCore::Aap1, aap1_unpack_buffer)?;

    let mut image = base_image.to_vec();
    let (slots, swapped_with) = write_programs(&mut image, hba_elf, options.aap1_slot)?;
    if is_aap1_unpack_expanded {
        patch_boot_cfg_aap1_unpack_size(&mut image, aap1_unpack_buffer.size)?;
    }

    if let Some(pkg) = wcs_pkg {
        image[FLASH_WCS_OFFSET..FLASH_WCS_OFFSET + FLASH_WCS_PACKAGE_SIZE].copy_from_slice(&pkg);
    }
    if let Some(rom) = options.option_rom {
        write_slot(&mut image[OPTION_ROM..OPTION_ROM + OPTION_ROM_MAX_SIZE], rom);
    }
    if let Some(class_be) = target_class_be {
        patch_boot_cfg_class_bytes(&mut image, class_be)?;
    }

    recalculate_checksum8(&mut image)?;
    verify_checksums(&image)?;
    let flash_wcs = FirmwareImage::parse(&image)?.flash_wcs;
    SlotLayout::of_image(&image).verify_boot_cfg()?;
    debug_assert!(image[..BOOTBLOCK_SIZE] == base_image[..BOOTBLOCK_SIZE], "no slot is in the boot block");
    Ok(HbaImage { image, slots, swapped_with, aap1_unpack_buffer, is_aap1_unpack_expanded, flash_wcs })
}

/// Writes `hba_elf` and the two parked programs to the slots of their cores, with the CRC-32 of each slot.
///
/// The slot of AAP1 is the one `placement` chooses; at most one other core gets the old slot of AAP1 for it. The trailers
/// stay with their slots, and the 8-bit sum is left to the caller. Returns how the containers fill the slots and the core
/// AAP1 has exchanged its slot with.
fn write_programs(
    image: &mut [u8],
    hba_elf: &[u8],
    placement: Aap1SlotPlacement,
) -> Result<([SlotUsage; 3], Option<IlaCore>), Error> {
    let mut slots = SlotLayout::of_image(image).core_slots()?;
    let pack = |core: IlaCore, elf: &[u8]| {
        // The slot may be damaged, and its program is replaced anyway: the values of the stock containers do then.
        let old = CpqLzhContainer::parse(image, slots[core as usize].start);
        let meta = old.map_or(STOCK_META, |container| container.meta());
        CpqLzhContainer::encode(core.container(), meta, elf)
    };
    let programs = [hba_elf, &build_mips_park_elf(AAP2_PARK), &build_mips_park_elf(IOP_PARK)];
    let [aap1, aap2, iop] = programs;
    let containers = [pack(IlaCore::Aap1, aap1)?, pack(IlaCore::Aap2, aap2)?, pack(IlaCore::Iop, iop)?];

    let chosen = placement.choose(&slots, containers[0].len());
    let swapped_with = (chosen != IlaCore::Aap1).then_some(chosen);
    if let Some(other) = swapped_with {
        swap_boot_cfg_slots(image, IlaCore::Aap1, other)?;
        slots.swap(IlaCore::Aap1 as usize, other as usize);
    }

    let mut write = |core: IlaCore| -> Result<SlotUsage, Error> {
        let (slot, container) = (&slots[core as usize], &containers[core as usize]);
        let name = ContainerName::new(core.container())?;
        write_container(&mut image[slot.start..slot.contents_end()], &name, container)?;
        Ok(SlotUsage {
            name,
            offset: slot.start,
            unpacked_len: programs[core as usize].len(),
            packed_len: container.len(),
            slot_capacity: slot.capacity(),
            crc: Some(update_slot_crc(image, slot)?),
        })
    };
    let usages = [write(IlaCore::Aap1)?, write(IlaCore::Aap2)?, write(IlaCore::Iop)?];
    Ok((usages, swapped_with))
}

/// Returns the offset of the first byte after a container without a trailer that something else may own.
fn erased_end(image: &[u8], container: &CpqLzhContainer<'_>) -> Result<usize, Error> {
    let (_, stream_len) = container.decompress()?;
    let stream_end = container.stream_offset() + stream_len;
    // The balance byte of the image may happen to have the value of an erased one.
    let bound = if container.offset() <= ILA_BALANCE { ILA_BALANCE } else { image.len() };
    let erased = image[..bound].iter().skip(stream_end).take_while(|byte| **byte == ERASED).count();
    Ok((stream_end + erased).min(bound))
}

/// Writes the container `name` to the start of `slot`, the bytes it may take, and erases the rest of them.
fn write_container(slot: &mut [u8], name: &ContainerName, container: &[u8]) -> Result<(), Error> {
    if container.len() > slot.len() {
        return Err(Error::SlotOverflow { slot: name.clone(), needed: container.len(), capacity: slot.len() });
    }
    write_slot(slot, container);
    Ok(())
}

/// Writes `bytes` to the start of `slot` and erases the rest of it.
fn write_slot(slot: &mut [u8], bytes: &[u8]) {
    let (head, tail) = slot.split_at_mut(bytes.len());
    head.copy_from_slice(bytes);
    tail.fill(ERASED);
}

/// Extracts a single agreed big-endian PCI class code from an Option ROM chain and checks it against `requested`.
fn resolve_option_rom_class_be(
    chain: &[OptionRomImage],
    requested: Option<PciClass>,
) -> Result<Option<[u8; 3]>, Error> {
    let format_be = |code: [u8; 3]| match PciClass::from_be(code) {
        Some(cls) => cls.name().to_owned(),
        None => format!("{:02x}:{:02x}:{:02x}", code[0], code[1], code[2]),
    };
    let mut found: Option<[u8; 3]> = None;
    for rom in chain {
        if !rom.has_class_code() {
            continue;
        }
        let class_be = rom.class_code_be();
        if let Some(prev) = found
            && prev != class_be
        {
            return Err(Error::BadOptionRomInput {
                reason: format!(
                    "images in Option ROM chain have different PCIR classes: {} and {}",
                    format_be(prev),
                    format_be(class_be)
                ),
            });
        }
        found = Some(class_be);
    }
    if let Some(expected) = requested
        && found != Some(expected.class_code_be())
    {
        let actual = found.map_or_else(|| "unset (00:00:00)".to_owned(), format_be);
        return Err(Error::BadOptionRomInput {
            reason: format!("Option ROM PCIR class ({actual}) does not match requested {}", expected.name()),
        });
    }
    Ok(found)
}
