//! The map of the 4 MiB flash image, and of a second bank with the sector of the selector in place of the ILA.

use crate::checksum::ILA_REGION;
use crate::{
    BootCfg, ContainerName, CpqLzhContainer, Error, FlashWcsInfo, OptionRomImage, PcieConfig, WcsSet,
    extract_wcs_from_aap2_elf, ghs_lzss, option_rom, parse_flash_wcs, read,
};

/// The size of the flash image: 4 MiB.
pub const IMAGE_SIZE: usize = 0x40_0000;

/// The size of the boot block at the start of the image, the place of the ILA: 64 KiB.
pub const BOOTBLOCK_SIZE: usize = 0x1_0000;
/// The value of an erased byte of the flash.
pub(crate) const ERASED: u8 = 0xff;
/// The table of the `.data` blobs of the ILA.
const CINFO: usize = 0xea20;
/// The table does not say how a blob is stored. The first two hold the values of the RAM as they are: the pointer
/// `0x9fc071c8` the ILA calls through `0x9fc1d000` opens the first, which ends right before `.bss`.
const CINFO_ENCODING: [CinfoEncoding; 3] = [CinfoEncoding::Stored, CinfoEncoding::Stored, CinfoEncoding::Lzss];
/// The address of the start of the image in the window the ILA runs from.
const ILA_BASE: u32 = 0x9fc0_0000;
pub(crate) const SANDMAN: [usize; 2] = [0x1_0000, 0x3f_0000];
/// The length of a `SANDMAN` header with the copyright after the versions.
pub(crate) const SANDMAN_SIZE: usize = 0x100;
pub(crate) const BOOT_CFG: usize = 0x28_0000;
pub(crate) const OPTION_ROM: usize = 0x34_0000;
/// The end of the flash window of the Option ROM.
const OPTION_ROM_END: usize = 0x38_0000;

/// A `SANDMAN` header with the versions of the firmware package.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SandmanHeader {
    /// The offset in the image.
    pub offset: usize,
    /// The boot block version, `BB`.
    pub boot_block: String,
    /// The firmware version, `FW`.
    pub firmware: String,
}

impl SandmanHeader {
    fn parse(image: &[u8], offset: usize) -> Result<Self, Error> {
        let versions = image.get(offset..).and_then(|header| {
            let (boot_block, rest) = version(header.strip_prefix(b"SANDMAN\n\rBB=")?)?;
            let (firmware, _) = version(rest.strip_prefix(b"\n\rFW=")?)?;
            Some((boot_block, firmware))
        });
        let (boot_block, firmware) = versions.ok_or(Error::BadSandman { offset })?;
        Ok(Self { offset, boot_block, firmware })
    }
}

/// Splits a version, digits and dots, off the start of `bytes`.
fn version(bytes: &[u8]) -> Option<(String, &[u8])> {
    let end = bytes.iter().position(|byte| !byte.is_ascii_digit() && *byte != b'.')?;
    let (version, rest) = bytes.split_at(end);
    (end > 0).then(|| (version.iter().copied().map(char::from).collect(), rest))
}

/// How a `.data` blob of the ILA is stored.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CinfoEncoding {
    /// As it is; the startup code copies it.
    Stored,
    /// Compressed with [`ghs_lzss`].
    Lzss,
}

/// A `.data` blob of the ILA, which the startup code puts into RAM.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CinfoEntry<'a> {
    /// The address the startup code puts the blob at.
    pub destination: u32,
    /// The offset of the blob in the image.
    pub offset: usize,
    /// How the blob is stored.
    pub encoding: CinfoEncoding,
    /// The blob as stored.
    pub blob: &'a [u8],
}

impl<'a> CinfoEntry<'a> {
    fn parse(image: &'a [u8], index: usize) -> Result<Self, Error> {
        let entry = CINFO + index * 12;
        let fields = || {
            let source = read::u32_le(image, entry + 4)?.checked_sub(ILA_BASE)?;
            let offset = usize::try_from(source).ok()?;
            let length = usize::try_from(read::u32_le(image, entry + 8)?).ok()?;
            let blob = image.get(..BOOTBLOCK_SIZE)?.get(offset..)?.get(..length).filter(|blob| !blob.is_empty())?;
            Some(Self { destination: read::u32_le(image, entry)?, offset, encoding: CINFO_ENCODING[index], blob })
        };
        fields().ok_or(Error::BadCinfo { index })
    }

    /// Returns the blob as it is in RAM.
    ///
    /// # Errors
    ///
    /// Those of [`ghs_lzss::decompress`].
    pub fn unpack(&self) -> Result<Vec<u8>, Error> {
        match self.encoding {
            CinfoEncoding::Stored => Ok(self.blob.to_vec()),
            CinfoEncoding::Lzss => ghs_lzss::decompress(self.blob),
        }
    }
}

/// A flash image whose headers and tables are all valid. The compressed data is checked when it is unpacked.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FirmwareImage<'a> {
    bytes: &'a [u8],
    sandman: [SandmanHeader; 2],
    boot_cfg: BootCfg<'a>,
    option_rom: Vec<OptionRomImage>,
    cinfo: [CinfoEntry<'a>; 3],
    containers: Vec<CpqLzhContainer<'a>>,
    /// The flash-resident WCS microcode package at `0x300000`, if present.
    pub flash_wcs: Option<FlashWcsInfo>,
}

impl<'a> FirmwareImage<'a> {
    /// Parses a whole flash image.
    ///
    /// # Errors
    ///
    /// The first structure that does not match the format; its variant of [`Error`] names it.
    pub fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        if bytes.len() != IMAGE_SIZE {
            return Err(Error::ImageSize { actual: bytes.len() });
        }
        Ok(Self {
            bytes,
            sandman: [SandmanHeader::parse(bytes, SANDMAN[0])?, SandmanHeader::parse(bytes, SANDMAN[1])?],
            boot_cfg: BootCfg::parse(bytes, BOOT_CFG)?,
            option_rom: option_rom::parse_chain(bytes, OPTION_ROM, OPTION_ROM_END)?,
            cinfo: [CinfoEntry::parse(bytes, 0)?, CinfoEntry::parse(bytes, 1)?, CinfoEntry::parse(bytes, 2)?],
            containers: CpqLzhContainer::find_all(bytes)?,
            flash_wcs: parse_flash_wcs(bytes)?,
        })
    }

    /// Returns the header of the firmware and its copy at the end of the flash.
    pub fn sandman(&self) -> &[SandmanHeader; 2] {
        &self.sandman
    }

    /// Returns the PCIe table of `boot_cfg`.
    pub fn pcie(&self) -> &PcieConfig {
        &self.boot_cfg.pcie
    }

    /// Returns the `boot_cfg` block.
    pub fn boot_cfg(&self) -> &BootCfg<'a> {
        &self.boot_cfg
    }

    /// Returns the images of the Option ROM.
    pub fn option_rom(&self) -> &[OptionRomImage] {
        &self.option_rom
    }

    /// Returns the bytes of the whole Option ROM.
    pub fn option_rom_bytes(&self) -> &'a [u8] {
        chain_bytes(self.bytes, &self.option_rom)
    }

    /// Returns the table of the `.data` blobs of the ILA.
    pub fn cinfo(&self) -> &[CinfoEntry<'a>; 3] {
        &self.cinfo
    }

    /// Returns the `CPQ_LZH` containers in the order of their offsets.
    pub fn containers(&self) -> &[CpqLzhContainer<'a>] {
        &self.containers
    }

    /// Returns the first container with the name.
    ///
    /// # Errors
    ///
    /// [`Error::MissingComponent`] when there is none.
    pub fn container(&self, name: &ContainerName) -> Result<&CpqLzhContainer<'a>, Error> {
        let found = self.containers.iter().find(|container| container.name() == name);
        found.ok_or_else(|| Error::MissingComponent { name: name.clone() })
    }

    /// Returns the microcode of the PHY sequencer from the `aap2.mem` of the image.
    ///
    /// # Errors
    ///
    /// - [`Error::MissingComponent`] when there is no `aap2.mem`;
    /// - those of [`CpqLzhContainer::decompress`] and [`extract_wcs_from_aap2_elf`].
    pub fn extract_wcs(&self) -> Result<WcsSet, Error> {
        let (elf, _) = self.container(&ContainerName::new("aap2.mem")?)?.decompress()?;
        extract_wcs_from_aap2_elf(&elf)
    }
}

/// Returns the bytes of the chain parsed from the image.
fn chain_bytes<'a>(image: &'a [u8], chain: &[OptionRomImage]) -> &'a [u8] {
    let length = chain.iter().map(|rom| rom.length).sum::<usize>();
    &image[OPTION_ROM..OPTION_ROM + length]
}

/// The second bank as the stock firmware writes it: the sector of the selector in place of the ILA, then the region
/// `0x010000..0x390000` of an image. All offsets are those in the bank, as in an image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SecondBankImage<'a> {
    bytes: &'a [u8],
    header: SandmanHeader,
    tail_header: Option<SandmanHeader>,
    boot_cfg: BootCfg<'a>,
    option_rom: Vec<OptionRomImage>,
    containers: Vec<CpqLzhContainer<'a>>,
    /// The flash-resident WCS microcode package at `0x300000`, if present.
    pub flash_wcs: Option<FlashWcsInfo>,
}

impl<'a> SecondBankImage<'a> {
    /// Parses a bank of [`IMAGE_SIZE`] bytes; what its first sector holds does not matter.
    pub(crate) fn parse(bytes: &'a [u8]) -> Result<Self, Error> {
        Ok(Self {
            bytes,
            header: SandmanHeader::parse(bytes, SANDMAN[0])?,
            // The firmware does not write the end of the bank, so its absence is no damage.
            tail_header: SandmanHeader::parse(bytes, SANDMAN[1]).ok(),
            boot_cfg: BootCfg::parse(bytes, BOOT_CFG)?,
            option_rom: option_rom::parse_chain(bytes, OPTION_ROM, OPTION_ROM_END)?,
            containers: CpqLzhContainer::find_all(&bytes[..ILA_REGION.end])?,
            flash_wcs: parse_flash_wcs(bytes)?,
        })
    }

    /// Returns the header of the firmware.
    pub fn header(&self) -> &SandmanHeader {
        &self.header
    }

    /// Returns the copy of the header at the end of the bank; `None` when there is no valid one.
    pub fn tail_header(&self) -> Option<&SandmanHeader> {
        self.tail_header.as_ref()
    }

    /// Returns the `boot_cfg` block.
    pub fn boot_cfg(&self) -> &BootCfg<'a> {
        &self.boot_cfg
    }

    /// Returns the bytes of the whole Option ROM.
    pub fn option_rom_bytes(&self) -> &'a [u8] {
        chain_bytes(self.bytes, &self.option_rom)
    }

    /// Returns the `CPQ_LZH` containers in the order of their offsets.
    pub fn containers(&self) -> &[CpqLzhContainer<'a>] {
        &self.containers
    }
}
