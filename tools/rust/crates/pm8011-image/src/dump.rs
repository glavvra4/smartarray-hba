//! The dump of the whole flash of a board: two banks, each with an image of its own.
//!
//! The banks and the selector come from the static analysis of the ILA (`re/registers/pm8011-memory-uart-boot.md`, 2.6
//! and 3.1). The stock firmware writes the second bank without an ILA (`re/firmware-layout/stock-6.64-layout.md`, 3.7).

use crate::image::{ERASED, SANDMAN, SANDMAN_SIZE};
use crate::{BOOTBLOCK_SIZE, Error, FirmwareImage, IMAGE_SIZE, SecondBankImage, verify_checksums};

/// The size of the flash of a board, two banks of [`IMAGE_SIZE`]: 8 MiB.
pub const FLASH_DUMP_SIZE: usize = IMAGE_SIZE * 2;

/// The byte the ILA chooses the bank by, `[0xb8400000]`.
///
/// It is the first byte of the second bank, so an image written there brings its own value: 0 in the stock 6.64.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BankSelector {
    /// 1, the first bank.
    First,
    /// 2, the second bank.
    Second,
    /// Another value: the ILA reports it as bad and takes the first bank. See [`BankSelector::is_unset`].
    Other(u8),
}

impl BankSelector {
    fn new(byte: u8) -> Self {
        match byte {
            1 => Self::First,
            2 => Self::Second,
            other => Self::Other(other),
        }
    }

    /// Returns whether nobody has chosen a bank: the byte is erased or the 0 of an image written as a whole.
    ///
    /// The ILA takes the first bank then (`re/firmware-layout/stock-6.64-layout.md`, 3.5).
    pub fn is_unset(self) -> bool {
        matches!(self, Self::Other(0 | ERASED))
    }
}

/// What a bank holds.
#[derive(Debug, Clone, PartialEq, Eq)]
#[allow(clippy::large_enum_variant, reason = "a dump has two of them, and a box would only complicate the matching")]
pub enum BankState<'a> {
    /// An image whose headers and tables are all valid.
    Valid(FirmwareImage<'a>),
    /// A valid image without an ILA, in the second bank only: the sector of the selector is in its place.
    SecondBank(SecondBankImage<'a>),
    /// Nothing: every byte is `0xff`, the selector or its sector aside.
    Erased,
    /// Something else: a damaged image or one with a boot block of its own.
    Invalid(Error),
}

impl<'a> BankState<'a> {
    fn first(bank: &'a [u8]) -> Self {
        if is_erased(bank) { Self::Erased } else { Self::full_image(bank) }
    }

    fn second(bank: &'a [u8]) -> Self {
        let has_selector_sector = Self::has_selector_sector(bank);
        let reserved = if has_selector_sector { BOOTBLOCK_SIZE } else { 1 };
        if is_erased(&bank[reserved..]) {
            Self::Erased
        } else if has_selector_sector {
            SecondBankImage::parse(bank).map_or_else(Self::Invalid, Self::SecondBank)
        } else {
            Self::full_image(bank)
        }
    }

    fn full_image(bank: &'a [u8]) -> Self {
        FirmwareImage::parse(bank).map_or_else(Self::Invalid, Self::Valid)
    }

    /// Returns whether the bank starts with the sector the stock firmware writes for the selector, or with one where the
    /// selector is not set.
    ///
    /// The last byte of the sector is the balance of its sum and may be any. A damaged full image has other bytes
    /// in between and does not pass for a bank without an ILA.
    fn has_selector_sector(bank: &[u8]) -> bool {
        let selector = BankSelector::new(bank[0]);
        (matches!(selector, BankSelector::First | BankSelector::Second) || selector.is_unset())
            && is_erased(&bank[1..BOOTBLOCK_SIZE - 1])
    }
}

fn is_erased(bytes: &[u8]) -> bool {
    bytes.iter().all(|byte| *byte == ERASED)
}

/// One of the two banks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Bank {
    /// The first bank, `0x000000..0x400000`.
    First,
    /// The second bank, `0x400000..0x800000`.
    Second,
}

/// An image of 4 MiB made of a bank of a dump.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExtractedImage {
    /// The bytes of the image.
    pub bytes: Vec<u8>,
    /// Whether the header at the end is a copy of the first one, as the bank has none there.
    pub is_tail_header_copied: bool,
}

/// A dump of the whole flash. A bank without a valid image is a state of the bank, not an error of the dump.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FlashDump<'a> {
    selector: BankSelector,
    banks: [BankState<'a>; 2],
}

impl<'a> FlashDump<'a> {
    /// Parses a dump of the whole flash.
    ///
    /// # Errors
    ///
    /// [`Error::DumpSize`] when the dump is not 8 MiB long.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        let (first, second) = Self::split_banks(bytes)?;
        Ok(Self { selector: BankSelector::new(second[0]), banks: [BankState::first(first), BankState::second(second)] })
    }

    /// Returns the image of a bank, which must be intact.
    ///
    /// The first bank is taken as it is. The image of the second one has the ILA of the first bank, as the ILA always
    /// runs from there, and a copy of the `SANDMAN` header at the end when the bank is erased there. The bytes under
    /// the checksums are never changed.
    ///
    /// # Errors
    ///
    /// - [`Error::DumpSize`] when the dump is not 8 MiB long;
    /// - [`Error::ErasedBank`] or the error of [`BankState::Invalid`] when the bank has no image;
    /// - those of [`verify_checksums`] when the bank is damaged;
    /// - those of [`FirmwareImage::parse`] for the image as a whole: [`Error::BadCinfo`] when the first bank has no
    ///   stock ILA, [`Error::BadSandman`] when the end of the second one is neither erased nor a header.
    pub fn extract_bank(bytes: &[u8], bank: Bank) -> Result<ExtractedImage, Error> {
        let (first, second) = Self::split_banks(bytes)?;
        let (source, state) = match bank {
            Bank::First => (first, BankState::first(first)),
            Bank::Second => (second, BankState::second(second)),
        };
        match state {
            BankState::Valid(_) | BankState::SecondBank(_) => verify_checksums(source)?,
            BankState::Erased => return Err(Error::ErasedBank),
            BankState::Invalid(error) => return Err(error),
        }
        let mut image = [&first[..BOOTBLOCK_SIZE], &source[BOOTBLOCK_SIZE..]].concat();
        let is_tail_header_copied = is_erased(&image[SANDMAN[1]..SANDMAN[1] + SANDMAN_SIZE]);
        if is_tail_header_copied {
            image.copy_within(SANDMAN[0]..SANDMAN[0] + SANDMAN_SIZE, SANDMAN[1]);
        }
        FirmwareImage::parse(&image)?;
        Ok(ExtractedImage { bytes: image, is_tail_header_copied })
    }

    /// Returns the bytes of the first and of the second bank.
    ///
    /// # Errors
    ///
    /// [`Error::DumpSize`] when the dump is not 8 MiB long.
    pub fn split_banks(bytes: &[u8]) -> Result<(&[u8], &[u8]), Error> {
        if bytes.len() != FLASH_DUMP_SIZE {
            return Err(Error::DumpSize { actual: bytes.len() });
        }
        Ok(bytes.split_at(IMAGE_SIZE))
    }

    /// Returns the selector of the bank.
    pub fn selector(&self) -> BankSelector {
        self.selector
    }

    /// Returns the states of the first and of the second bank.
    pub fn banks(&self) -> &[BankState<'a>; 2] {
        &self.banks
    }
}
