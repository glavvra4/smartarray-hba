//! The format of the flash of the HPE Smart Array controllers on the PMC-Sierra PM8011 (SRC 8x6G): the 4 MiB image, its
//! structures, checksums and codecs, and the 8 MiB dump of both banks.
//!
//! The crate does no input or output, and no input makes it panic: whatever does not match the format is an [`Error`].
//! The addresses named in the documentation come from `re/firmware-layout/stock-6.64-layout.md`.

mod board;
mod boot_cfg;
mod builder;
pub mod checksum;
mod cpq;
mod dump;
mod elf;
mod error;
pub mod ghs_lzss;
mod image;
pub mod lzhuf;
mod option_rom;
mod read;
mod sha256;
mod slots;
mod wcs;

pub use board::BoardModel;
pub use boot_cfg::{
    BootCfg, BootCfgSlot, ByteOrder, CldKind, CldTable, InboundAtuWindow, Initstring, InitstringDefect,
    OutboundAtuWindow, PciClass, PcieConfig, UnpackBuffer, effective_aap1_unpack_buffer, patch_boot_cfg_pci_class,
};
pub use builder::{
    Aap1SlotPlacement, HbaBuildOptions, HbaImage, ReplacedContainer, SlotUsage, build_hba_image,
    build_hba_image_with_options, patch_ila_bootblock, replace_container,
};
pub use cpq::{ContainerName, CpqLzhContainer};
pub use dump::{Bank, BankSelector, BankState, ExtractedImage, FLASH_DUMP_SIZE, FlashDump};
pub use elf::{
    IlaCore, IlaElfReport, ProgramSegment, build_mips_park_elf, validate_ila_elf, validate_ila_elf_with_unpack,
};
pub use error::{ElfDefect, Error, SegmentDefect, WcsDefect};
pub use image::{BOOTBLOCK_SIZE, CinfoEncoding, CinfoEntry, FirmwareImage, IMAGE_SIZE, SandmanHeader, SecondBankImage};
pub use option_rom::{
    CodeType, EfiMachine, OPTION_ROM_MAX_SIZE, OptionRomImage, build_option_rom_chain, parse_standalone_chain,
    wrap_efi_option_rom,
};
pub use sha256::sha256;
pub use slots::{
    FIRMWARE_SLOTS, SlotCrcReport, SlotLayout, SlotSpec, update_slot_crc, verify_checksums, verify_slot_crc,
};
pub use wcs::{
    AsicRevision, FLASH_WCS_FLAG_REV1, FLASH_WCS_FLAG_REV2, FLASH_WCS_HEADER_SIZE, FLASH_WCS_MAGIC, FLASH_WCS_OFFSET,
    FLASH_WCS_PACKAGE_SIZE, FLASH_WCS_VERSION, FlashWcsInfo, KNOWN_WCS, WCS_BYTES, WCS_WORDS, WcsSet, WcsTable,
    encode_flash_wcs, extract_wcs_from_aap2_elf, known_wcs_name, parse_flash_wcs,
};

/// The largest unpacked size a container may claim: twice the flash, well above the 1.1 MiB of the stock `firmware.stp`.
///
/// The bound keeps a forged header from ordering an allocation of 4 GiB.
pub const MAX_UNPACKED_SIZE: usize = 8 << 20;
