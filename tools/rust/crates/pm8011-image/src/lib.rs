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
    OutboundAtuWindow, PcieConfig,
};
pub use builder::{HbaImage, ReplacedContainer, SlotUsage, build_hba_image, patch_ila_bootblock, replace_container};
pub use cpq::{ContainerName, CpqLzhContainer};
pub use dump::{Bank, BankSelector, BankState, ExtractedImage, FLASH_DUMP_SIZE, FlashDump};
pub use elf::{IlaCore, IlaElfReport, ProgramSegment, build_mips_park_elf, validate_ila_elf};
pub use error::{ElfDefect, Error, SegmentDefect, WcsDefect};
pub use image::{BOOTBLOCK_SIZE, CinfoEncoding, CinfoEntry, FirmwareImage, IMAGE_SIZE, SandmanHeader, SecondBankImage};
pub use option_rom::{CodeType, OptionRomImage};
pub use sha256::sha256;
pub use slots::{
    FIRMWARE_SLOTS, SlotCrcReport, SlotLayout, SlotSpec, update_slot_crc, verify_checksums, verify_slot_crc,
};
pub use wcs::{AsicRevision, WCS_BYTES, WCS_WORDS, WcsSet, WcsTable, extract_wcs_from_aap2_elf};

/// The largest unpacked size a container may claim: twice the flash, well above the 1.1 MiB of the stock `firmware.stp`.
///
/// The bound keeps a forged header from ordering an allocation of 4 GiB.
pub const MAX_UNPACKED_SIZE: usize = 8 << 20;
