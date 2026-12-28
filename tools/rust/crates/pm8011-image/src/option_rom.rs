//! The PCI expansion ROM: a chain of images, each with a `55 AA` header and a `PCIR` structure (PCI Firmware
//! Specification 3.0, 5.1).

use crate::{Error, read};

/// The offset of the pointer to the `PCIR` structure.
const PCIR_POINTER: usize = 0x18;
/// The unit of the image length.
const BLOCK: usize = 512;
/// The indicator bit of the last image of the chain.
const LAST_IMAGE: u8 = 0x80;

/// What runs the code of an Option ROM image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CodeType {
    /// The PC BIOS.
    X86,
    /// The UEFI firmware.
    Efi,
    /// Another code type.
    Other(u8),
}

/// One image of the Option ROM chain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OptionRomImage {
    /// The offset in the flash image.
    pub offset: usize,
    /// The length in bytes.
    pub length: usize,
    /// The vendor ID of the `PCIR` structure.
    pub vendor_id: u16,
    /// The device ID of the `PCIR` structure.
    pub device_id: u16,
    /// What runs the code.
    pub code_type: CodeType,
}

/// Returns the chain of images that starts at `start` and stays below `end`.
pub(crate) fn parse_chain(image: &[u8], start: usize, end: usize) -> Result<Vec<OptionRomImage>, Error> {
    let mut chain = Vec::new();
    let mut offset = start;
    loop {
        let window = image.get(offset..end).unwrap_or_default();
        let (rom, last) = parse_image(window, offset).ok_or(Error::BadOptionRom { offset })?;
        offset += rom.length;
        chain.push(rom);
        if last {
            return Ok(chain);
        }
    }
}

/// Returns the image at the start of `window` and whether it is the last one.
fn parse_image(window: &[u8], offset: usize) -> Option<(OptionRomImage, bool)> {
    if !window.starts_with(&[0x55, 0xaa]) {
        return None;
    }
    let pcir = window.get(usize::from(read::u16_le(window, PCIR_POINTER)?)..)?;
    if !pcir.starts_with(b"PCIR") {
        return None;
    }
    let length = usize::from(read::u16_le(pcir, 0x10)?) * BLOCK;
    if length == 0 || length > window.len() {
        return None;
    }
    let [code_type, indicator] = read::array(pcir, 0x14)?;
    let rom = OptionRomImage {
        offset,
        length,
        vendor_id: read::u16_le(pcir, 0x04)?,
        device_id: read::u16_le(pcir, 0x06)?,
        code_type: match code_type {
            0 => CodeType::X86,
            3 => CodeType::Efi,
            other => CodeType::Other(other),
        },
    };
    Some((rom, indicator & LAST_IMAGE != 0))
}
