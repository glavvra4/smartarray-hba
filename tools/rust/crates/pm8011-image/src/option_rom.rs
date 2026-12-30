//! The PCI expansion ROM: a chain of images, each with a `55 AA` header and a `PCIR` structure (PCI Firmware
//! Specification 3.0, 5.1 and 5.2).

use std::fmt;

use crate::checksum::sum8;
use crate::{Error, PciClass, read};

/// Maximum Option ROM size allowed in the PM8011 flash window (`0x340000..0x37ff00`, strictly below the `0x37ffff`
/// sector marker and `0x38ffff` ILA balance byte).
pub const OPTION_ROM_MAX_SIZE: usize = 0x37_ff00 - 0x34_0000;

/// The offset of the pointer to the `PCIR` structure.
const PCIR_POINTER: usize = 0x18;
/// The offset of the pointer to the `$PnP` expansion header in a Legacy x86 ROM.
const PNP_POINTER: usize = 0x1a;
/// The offset of the Boot Connection Vector (BCV) inside the `$PnP` header.
const PNP_BCV_OFFSET: usize = 0x16;
/// The EFI PCI Option ROM header signature (`0x00000ef1`).
const EFI_SIGNATURE: u32 = 0x0000_0ef1;
/// The fixed offset of the `PCIR` structure inside a generated EFI Option ROM image.
const EFI_PCIR_OFFSET: usize = 0x1c;
/// The length of a PCI 2.2/3.0 `PCIR` structure.
const PCIR_LENGTH: usize = 24;
/// The fixed offset of the PE/COFF image inside a generated EFI Option ROM image (`0x1c + 24 = 0x34`).
const EFI_IMAGE_HEADER_OFFSET: usize = EFI_PCIR_OFFSET + PCIR_LENGTH;
/// The unit of the image length.
const BLOCK: usize = 512;
/// The indicator bit of the last image of the chain.
const LAST_IMAGE: u8 = 0x80;

/// COFF machine types for PE/COFF EFI images.
const MACHINE_IA32: u16 = 0x014c;
const MACHINE_IA64: u16 = 0x0200;
const MACHINE_EBC: u16 = 0x0ebc;
const MACHINE_X64: u16 = 0x8664;
const MACHINE_AARCH64: u16 = 0xaa64;

/// COFF Characteristics bit indicating base relocations were stripped from the image.
const IMAGE_FILE_RELOCS_STRIPPED: u16 = 0x0001;
/// Minimum `$PnP` expansion header size in bytes (PnP BIOS Specification 1.0a, Table 2).
const PNP_MIN_LEN: usize = 32;

/// PE Optional Header magic values.
const PE32_MAGIC: u16 = 0x010b;
const PE32_PLUS_MAGIC: u16 = 0x020b;

/// EFI PE subsystems.
const EFI_SUBSYSTEM_APPLICATION: u16 = 10;
const EFI_SUBSYSTEM_BOOT_SERVICE_DRIVER: u16 = 11;
const EFI_SUBSYSTEM_RUNTIME_DRIVER: u16 = 12;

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

/// The processor architecture of an EFI Option ROM image (PCI Firmware Specification 3.0, 5.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EfiMachine {
    /// x86-64 / AMD64 (`0x8664`).
    X64,
    /// 32-bit x86 / IA-32 (`0x014c`).
    Ia32,
    /// Itanium / IA-64 (`0x0200`).
    Ia64,
    /// 64-bit ARM / AArch64 (`0xaa64`).
    AArch64,
    /// EFI Byte Code (`0x0ebc`).
    Ebc,
    /// Another COFF machine type.
    Other(u16),
}

impl EfiMachine {
    /// Decodes a COFF machine type code.
    pub const fn from_u16(code: u16) -> Self {
        match code {
            MACHINE_X64 => Self::X64,
            MACHINE_IA32 => Self::Ia32,
            MACHINE_IA64 => Self::Ia64,
            MACHINE_AARCH64 => Self::AArch64,
            MACHINE_EBC => Self::Ebc,
            other => Self::Other(other),
        }
    }

    /// Returns the raw COFF machine type code.
    pub const fn to_u16(self) -> u16 {
        match self {
            Self::X64 => MACHINE_X64,
            Self::Ia32 => MACHINE_IA32,
            Self::Ia64 => MACHINE_IA64,
            Self::AArch64 => MACHINE_AARCH64,
            Self::Ebc => MACHINE_EBC,
            Self::Other(code) => code,
        }
    }
}

impl fmt::Display for EfiMachine {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::X64 => f.write_str("x64"),
            Self::Ia32 => f.write_str("IA-32"),
            Self::Ia64 => f.write_str("IA-64"),
            Self::AArch64 => f.write_str("AArch64"),
            Self::Ebc => f.write_str("EBC"),
            Self::Other(code) => write!(f, "{code:#06x}"),
        }
    }
}

/// One image of the Option ROM chain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OptionRomImage {
    /// The offset in the flash image (or in a standalone `.rom` file).
    pub offset: usize,
    /// The length in bytes.
    pub length: usize,
    /// The vendor ID of the `PCIR` structure.
    pub vendor_id: u16,
    /// The device ID of the `PCIR` structure.
    pub device_id: u16,
    /// The 3-byte PCI class code from `PCIR + 0x0d..0x10` in PCIR order (`[prog_if, subclass, base]`).
    pub class_code: [u8; 3],
    /// What runs the code.
    pub code_type: CodeType,
    /// The EFI machine architecture when `code_type` is [`CodeType::Efi`] and the `0x00000ef1` header is present.
    pub efi_machine: Option<EfiMachine>,
    /// The EFI subsystem when `code_type` is [`CodeType::Efi`] and the `0x00000ef1` header is present.
    pub efi_subsystem: Option<u16>,
    /// The EFI compression type when `code_type` is [`CodeType::Efi`] and the `0x00000ef1` header is present.
    pub efi_compression: Option<u16>,
    /// Whether the 8-bit sum of a Legacy x86 ROM image is 0 (`Some` only for [`CodeType::X86`]).
    pub checksum_ok: Option<bool>,
    /// The `$PnP` Boot Connection Vector (BCV) offset when `code_type` is [`CodeType::X86`] and a `$PnP` header exists.
    pub pnp_bcv: Option<u16>,
}

impl OptionRomImage {
    /// Returns the 3-byte PCI class code in big-endian `boot_cfg` order (`[base, subclass, prog_if]`).
    pub const fn class_code_be(&self) -> [u8; 3] {
        [self.class_code[2], self.class_code[1], self.class_code[0]]
    }

    /// Returns the recognized [`PciClass`] of this Option ROM image, if any.
    pub const fn pci_class(&self) -> Option<PciClass> {
        PciClass::from_pcir(self.class_code)
    }

    /// Returns whether `PCIR` carries a non-zero, non-erased PCI class code.
    pub const fn has_class_code(&self) -> bool {
        !matches!(self.class_code, [0x00, 0x00, 0x00] | [0xff, 0xff, 0xff])
    }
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

/// Parses a standalone Option ROM file from offset 0, refusing trailing garbage past the last image.
///
/// # Errors
///
/// [`Error::BadOptionRom`] when any image header is invalid or bytes remain after the last image.
pub fn parse_standalone_chain(bytes: &[u8]) -> Result<Vec<OptionRomImage>, Error> {
    let chain = parse_chain(bytes, 0, bytes.len())?;
    let total: usize = chain.iter().map(|rom| rom.length).sum();
    if total != bytes.len() {
        return Err(Error::BadOptionRom { offset: total });
    }
    Ok(chain)
}

/// Wraps a PE32 / PE32+ EFI driver or application into a PCI Firmware Specification 3.0 EFI Option ROM image.
///
/// # Errors
///
/// - [`Error::BadEfiImage`] when `pe_bytes` is not a valid PE32/PE32+ EFI image for x64, IA-32 or AArch64;
/// - [`Error::OptionRomTooLarge`] when the padded Option ROM exceeds [`OPTION_ROM_MAX_SIZE`] or `u16::MAX * 512`.
pub fn wrap_efi_option_rom(
    pe_bytes: &[u8],
    vendor_id: u16,
    device_id: u16,
    class_code: [u8; 3],
) -> Result<Vec<u8>, Error> {
    let (machine, subsystem) = parse_efi_pe_header(pe_bytes)?;

    let max_blocks_bytes = usize::from(u16::MAX) * BLOCK;
    let limit = OPTION_ROM_MAX_SIZE.min(max_blocks_bytes);
    let padded_len = EFI_IMAGE_HEADER_OFFSET
        .checked_add(pe_bytes.len())
        .and_then(|len| len.checked_next_multiple_of(BLOCK))
        .ok_or(Error::OptionRomTooLarge { size: usize::MAX, max: limit })?;
    if padded_len > limit {
        return Err(Error::OptionRomTooLarge { size: padded_len, max: limit });
    }

    let blocks =
        u16::try_from(padded_len / BLOCK).map_err(|_| Error::OptionRomTooLarge { size: padded_len, max: limit })?;
    let mut rom = vec![0_u8; padded_len];

    // PCI EFI Option ROM Header (PCI Firmware Specification 3.0, Table 5-4).
    rom[0x00..0x02].copy_from_slice(&[0x55, 0xaa]);
    rom[0x02..0x04].copy_from_slice(&blocks.to_le_bytes());
    rom[0x04..0x08].copy_from_slice(&EFI_SIGNATURE.to_le_bytes());
    rom[0x08..0x0a].copy_from_slice(&subsystem.to_le_bytes());
    rom[0x0a..0x0c].copy_from_slice(&machine.to_le_bytes());
    rom[0x0c..0x0e].copy_from_slice(&0_u16.to_le_bytes());
    rom[0x16..0x18].copy_from_slice(&(EFI_IMAGE_HEADER_OFFSET as u16).to_le_bytes());
    rom[0x18..0x1a].copy_from_slice(&(EFI_PCIR_OFFSET as u16).to_le_bytes());

    // PCI Data Structure (`PCIR`, 24 bytes at offset 0x1c).
    let pcir = &mut rom[EFI_PCIR_OFFSET..EFI_PCIR_OFFSET + PCIR_LENGTH];
    pcir[0x00..0x04].copy_from_slice(b"PCIR");
    pcir[0x04..0x06].copy_from_slice(&vendor_id.to_le_bytes());
    pcir[0x06..0x08].copy_from_slice(&device_id.to_le_bytes());
    pcir[0x08..0x0a].copy_from_slice(&0_u16.to_le_bytes());
    pcir[0x0a..0x0c].copy_from_slice(&(PCIR_LENGTH as u16).to_le_bytes());
    pcir[0x0c] = 0;
    pcir[0x0d..0x10].copy_from_slice(&class_code);
    pcir[0x10..0x12].copy_from_slice(&blocks.to_le_bytes());
    pcir[0x12..0x14].copy_from_slice(&1_u16.to_le_bytes());
    pcir[0x14] = 3;
    pcir[0x15] = LAST_IMAGE;
    pcir[0x16..0x18].copy_from_slice(&0_u16.to_le_bytes());

    rom[EFI_IMAGE_HEADER_OFFSET..EFI_IMAGE_HEADER_OFFSET + pe_bytes.len()].copy_from_slice(pe_bytes);
    Ok(rom)
}

/// Builds a chained PCI Option ROM from an optional Legacy x86 ROM image and an optional EFI PE image.
///
/// Updates the Legacy ROM's `PCIR.Indicator` last-image bit and balances its final byte so its 8-bit sum is 0.
///
/// When `legacy` is provided, its `PCIR` class code must match `pci_class` (if given), and any chained EFI image
/// receives the exact same `PCIR` class code so Legacy and EFI images always agree. When building an EFI-only chain
/// without `pci_class`, defaults to [`PciClass::Sas`] (`01:07:00`).
///
/// # Errors
///
/// - [`Error::BadOptionRomInput`] when neither image is provided, the Legacy ROM header/length is invalid, or the
///   Legacy ROM's `PCIR` class code does not match `pci_class`;
/// - [`Error::BadEfiImage`] when the EFI PE image is invalid;
/// - [`Error::OptionRomTooLarge`] when the resulting chain exceeds [`OPTION_ROM_MAX_SIZE`];
/// - [`Error::BadOptionRom`] when the resulting chain fails round-trip parsing.
pub fn build_option_rom_chain(
    legacy: Option<&[u8]>,
    efi_pe: Option<&[u8]>,
    vendor_id: u16,
    device_id: u16,
    pci_class: Option<PciClass>,
) -> Result<Vec<u8>, Error> {
    if legacy.is_none() && efi_pe.is_none() {
        return Err(Error::BadOptionRomInput {
            reason: "at least one image is required: Legacy ROM and/or EFI PE".to_owned(),
        });
    }

    let mut chain = Vec::new();
    let efi_class_code = if let Some(legacy_bytes) = legacy {
        let (legacy_img, legacy_class) =
            prepare_legacy_image(legacy_bytes, efi_pe.is_none(), vendor_id, device_id, pci_class)?;
        chain.extend_from_slice(&legacy_img);
        legacy_class
    } else {
        pci_class.unwrap_or(PciClass::Sas).class_code_pcir()
    };
    if let Some(pe_bytes) = efi_pe {
        let efi_img = wrap_efi_option_rom(pe_bytes, vendor_id, device_id, efi_class_code)?;
        chain.extend_from_slice(&efi_img);
    }
    if chain.len() > OPTION_ROM_MAX_SIZE {
        return Err(Error::OptionRomTooLarge { size: chain.len(), max: OPTION_ROM_MAX_SIZE });
    }
    let parsed = parse_standalone_chain(&chain)?;
    if parsed.len() == 2 && parsed[0].class_code != parsed[1].class_code {
        return Err(Error::BadOptionRomInput {
            reason: format!(
                "Legacy ROM PCIR class ({}) does not match EFI ROM ({})",
                format_pcir_class(parsed[0].class_code),
                format_pcir_class(parsed[1].class_code),
            ),
        });
    }
    Ok(chain)
}

fn format_pcir_class(code: [u8; 3]) -> String {
    match PciClass::from_pcir(code) {
        Some(cls) => cls.name().to_owned(),
        None => format!("{:02x}:{:02x}:{:02x}", code[2], code[1], code[0]),
    }
}

/// Validates a Legacy x86 Option ROM, updates its `PCIR.Indicator` bit 7 and balances its 8-bit sum to 0.
///
/// Returns the balanced Legacy ROM bytes together with its `PCIR` class code (`[prog_if, subclass, base]`).
fn prepare_legacy_image(
    bytes: &[u8],
    is_last: bool,
    vendor_id: u16,
    device_id: u16,
    pci_class: Option<PciClass>,
) -> Result<(Vec<u8>, [u8; 3]), Error> {
    let bad = |reason: &str| Error::BadOptionRomInput { reason: reason.to_owned() };
    if bytes.is_empty() || !bytes.len().is_multiple_of(BLOCK) {
        return Err(Error::BadOptionRomInput {
            reason: format!("Legacy ROM size {} B is not positive or not a multiple of {BLOCK} B", bytes.len()),
        });
    }
    if !bytes.starts_with(&[0x55, 0xaa]) {
        return Err(bad("Legacy ROM does not start with 55 AA"));
    }
    let header_len = usize::from(bytes[0x02]) * BLOCK;
    if header_len == 0 || (bytes.len() <= usize::from(u8::MAX) * BLOCK && header_len != bytes.len()) {
        return Err(Error::BadOptionRomInput {
            reason: format!(
                "Legacy ROM header size ({header_len} B, byte 0x02 = {:#04x}) does not match file size ({} B)",
                bytes[0x02],
                bytes.len()
            ),
        });
    }
    let pcir_off = usize::from(read::u16_le(bytes, PCIR_POINTER).ok_or_else(|| bad("missing PCIR pointer"))?);
    let pcir =
        bytes.get(pcir_off..pcir_off + PCIR_LENGTH).ok_or_else(|| bad("PCIR structure extends past end of image"))?;
    if !pcir.starts_with(b"PCIR") {
        return Err(bad("missing PCIR signature"));
    }
    let legacy_vid = read::u16_le(pcir, 0x04).ok_or_else(|| bad("missing Vendor ID in PCIR"))?;
    let legacy_did = read::u16_le(pcir, 0x06).ok_or_else(|| bad("missing Device ID in PCIR"))?;
    if (legacy_vid, legacy_did) != (vendor_id, device_id) {
        return Err(Error::BadOptionRomInput {
            reason: format!(
                "Legacy ROM PCIR has {legacy_vid:04x}:{legacy_did:04x}, expected {vendor_id:04x}:{device_id:04x}"
            ),
        });
    }
    let legacy_class: [u8; 3] = read::array(pcir, 0x0d).ok_or_else(|| bad("missing PCI class code in PCIR"))?;
    if let Some(expected) = pci_class
        && legacy_class != expected.class_code_pcir()
    {
        return Err(Error::BadOptionRomInput {
            reason: format!(
                "Legacy ROM PCIR has class {}, expected {}",
                format_pcir_class(legacy_class),
                expected.name()
            ),
        });
    }
    let image_len = usize::from(read::u16_le(pcir, 0x10).ok_or_else(|| bad("missing image length in PCIR"))?) * BLOCK;
    if image_len == 0 || image_len != bytes.len() {
        return Err(Error::BadOptionRomInput {
            reason: format!("PCIR image length ({image_len} B) does not match Legacy ROM size ({} B)", bytes.len()),
        });
    }
    let code_type = pcir[0x14];
    if code_type != 0 {
        return Err(Error::BadOptionRomInput {
            reason: format!("Legacy ROM code type is {code_type:#04x}, expected 0x00 (x86)"),
        });
    }
    if let Some(pnp_off) = read::u16_le(bytes, PNP_POINTER).map(usize::from).filter(|off| *off != 0)
        && bytes.get(pnp_off..).is_some_and(|pnp| pnp.starts_with(b"$PnP"))
    {
        let pnp_para = *bytes.get(pnp_off + 5).ok_or_else(|| bad("truncated $PnP header"))?;
        let pnp_len = usize::from(pnp_para) * 16;
        let pnp = bytes
            .get(pnp_off..pnp_off.saturating_add(pnp_len))
            .filter(|_| pnp_len >= PNP_MIN_LEN && pnp_off + pnp_len < bytes.len())
            .ok_or_else(|| Error::BadOptionRomInput { reason: format!("invalid $PnP header length ({pnp_len} B)") })?;
        let pnp_sum = sum8(pnp);
        if pnp_sum != 0 {
            return Err(Error::BadOptionRomInput {
                reason: format!("invalid $PnP header checksum ({pnp_sum:#04x}, expected 0x00)"),
            });
        }
    }

    let mut out = bytes.to_vec();
    if is_last {
        out[pcir_off + 0x15] |= LAST_IMAGE;
    } else {
        out[pcir_off + 0x15] &= !LAST_IMAGE;
    }
    let sum = sum8(&out);
    if let Some(last) = out.last_mut() {
        *last = last.wrapping_sub(sum);
    }
    debug_assert_eq!(sum8(&out), 0);
    Ok((out, legacy_class))
}

/// Validates a PE32 / PE32+ EFI binary and returns `(machine, subsystem)`.
fn parse_efi_pe_header(pe_bytes: &[u8]) -> Result<(u16, u16), Error> {
    let bad = |reason: String| Error::BadEfiImage { reason };
    if !pe_bytes.starts_with(b"MZ") {
        return Err(bad("missing DOS MZ signature".to_owned()));
    }
    let e_lfanew = read::u32_le(pe_bytes, 0x3c).ok_or_else(|| bad("truncated DOS header".to_owned()))?;
    let pe_off = usize::try_from(e_lfanew).map_err(|_| bad("PE header offset out of range".to_owned()))?;
    if pe_bytes.get(pe_off..pe_off + 4) != Some(b"PE\0\0".as_slice()) {
        return Err(bad(format!("missing PE\\0\\0 signature at offset {pe_off:#x}")));
    }
    let coff_off = pe_off + 4;
    let machine = read::u16_le(pe_bytes, coff_off).ok_or_else(|| bad("truncated COFF header".to_owned()))?;
    let expected_magic = match machine {
        MACHINE_X64 | MACHINE_AARCH64 => PE32_PLUS_MAGIC,
        MACHINE_IA32 => PE32_MAGIC,
        _ => return Err(bad(format!("unsupported COFF machine {machine:#06x}"))),
    };
    let opt_size =
        usize::from(read::u16_le(pe_bytes, coff_off + 16).ok_or_else(|| bad("truncated COFF header".to_owned()))?);
    let characteristics =
        read::u16_le(pe_bytes, coff_off + 18).ok_or_else(|| bad("truncated COFF header".to_owned()))?;
    if characteristics & IMAGE_FILE_RELOCS_STRIPPED != 0 {
        return Err(bad("EFI PE image has base relocations stripped (IMAGE_FILE_RELOCS_STRIPPED)".to_owned()));
    }
    if opt_size < 70 {
        return Err(bad(format!("Optional Header too short ({opt_size} B)")));
    }
    let opt_off = coff_off + 20;
    let opt = opt_off
        .checked_add(opt_size)
        .and_then(|end| pe_bytes.get(opt_off..end))
        .ok_or_else(|| bad("Optional Header extends past end of file".to_owned()))?;
    let magic = read::u16_le(opt, 0).ok_or_else(|| bad("truncated Optional Header".to_owned()))?;
    if magic != expected_magic {
        return Err(bad(format!(
            "Optional Header magic {magic:#06x} does not match COFF machine {machine:#06x} (expected {expected_magic:#06x})"
        )));
    }
    let subsystem = read::u16_le(opt, 0x44).ok_or_else(|| bad("truncated Optional Header".to_owned()))?;
    if !matches!(
        subsystem,
        EFI_SUBSYSTEM_APPLICATION | EFI_SUBSYSTEM_BOOT_SERVICE_DRIVER | EFI_SUBSYSTEM_RUNTIME_DRIVER
    ) {
        return Err(bad(format!("subsystem {subsystem} is not EFI (expected 10, 11 or 12)")));
    }
    Ok((machine, subsystem))
}

/// Returns the image at the start of `window` and whether it is the last one.
fn parse_image(window: &[u8], offset: usize) -> Option<(OptionRomImage, bool)> {
    if !window.starts_with(&[0x55, 0xaa]) {
        return None;
    }
    let pcir_off = usize::from(read::u16_le(window, PCIR_POINTER)?);
    let pcir = window.get(pcir_off..)?;
    if !pcir.starts_with(b"PCIR") {
        return None;
    }
    let length = usize::from(read::u16_le(pcir, 0x10)?) * BLOCK;
    if length == 0 || length > window.len() {
        return None;
    }
    let class_code: [u8; 3] = read::array(pcir, 0x0d)?;
    let [code_type, indicator] = read::array(pcir, 0x14)?;
    let img = &window[..length];
    let code_type = match code_type {
        0 => CodeType::X86,
        3 => CodeType::Efi,
        other => CodeType::Other(other),
    };
    let (efi_machine, efi_subsystem, efi_compression, checksum_ok, pnp_bcv) = match code_type {
        CodeType::X86 => {
            let pnp_bcv = read::u16_le(img, PNP_POINTER)
                .and_then(|pnp_off| img.get(usize::from(pnp_off)..))
                .filter(|pnp| pnp.starts_with(b"$PnP"))
                .and_then(|pnp| read::u16_le(pnp, PNP_BCV_OFFSET));
            (None, None, None, Some(sum8(img) == 0), pnp_bcv)
        }
        CodeType::Efi => {
            if read::u32_le(img, 0x04) == Some(EFI_SIGNATURE) {
                let subsystem = read::u16_le(img, 0x08);
                let machine = read::u16_le(img, 0x0a).map(EfiMachine::from_u16);
                let compression = read::u16_le(img, 0x0c);
                (machine, subsystem, compression, None, None)
            } else {
                (None, None, None, None, None)
            }
        }
        CodeType::Other(_) => (None, None, None, None, None),
    };
    let rom = OptionRomImage {
        offset,
        length,
        vendor_id: read::u16_le(pcir, 0x04)?,
        device_id: read::u16_le(pcir, 0x06)?,
        class_code,
        code_type,
        efi_machine,
        efi_subsystem,
        efi_compression,
        checksum_ok,
        pnp_bcv,
    };
    Some((rom, indicator & LAST_IMAGE != 0))
}
