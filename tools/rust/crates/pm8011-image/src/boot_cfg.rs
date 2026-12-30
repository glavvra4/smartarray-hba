//! The `boot_cfg` block of the board: the PCIe endpoint, the depths of the GSM queues, the slots the ILA checks and the
//! initial values of the registers (initstring), and the CLD tables of the PHYs, which lie after it.
//!
//! The signature and the PCIe table make an image valid. The other tables may be damaged: their state is a value.

use std::fmt;

use crate::image::{BOOT_CFG, IMAGE_SIZE};
use crate::{BoardModel, Error, read};

/// The length of the block (`re/firmware-layout/stock-6.64-layout.md`, 1).
const BLOCK_SIZE: usize = 0x4000;
/// The depths of the GSM queues (`re/registers/pm8011-pcie-dma.md`, the table of the depths).
const GSM_DEPTHS: usize = 0x680;
/// The slots the ILA checks (`re/firmware-layout/stock-6.64-layout.md`, 3.2).
const SLOTS: usize = 0x1010;
const SLOT_STEP: usize = 0x18;
/// The start of the flash in the addresses of the slots.
const FLASH_BASE: u32 = 0xb800_0000;
// The initstring (`re/registers/pm8011-sas-phy.md`, 5.12).
const INITSTRING: usize = 0x1608;
const INITSTRING_MARKER: usize = 0x160b;
const INITSTRING_VALID: u8 = 0xa5;
/// The walk of the firmware ends after so many records even without the final zero.
const INITSTRING_MAX_RECORDS: usize = 255;
// The CLD tables (`re/registers/pm8011-sas-phy.md`, 5.6). The offset is one of the image, not of the block.
const CLD: usize = 0x2b_8000;
const CLD_STEP: usize = 0x8c;
const CLD_MAGIC: u32 = 0xcafe;

const SIGNATURE: [u8; 5] = [0x00, 0xa5, 0x5a, 0x96, 0x69];
// The field offsets are those the ILA and AAP1 read (`re/registers/pm8011-pcie-dma.md`, 3.4).
const DEFAULT_MSIX_VECTOR: usize = 0x84;
const CFG_TABLE_BAR_OFFSET: usize = 0x85;
/// The four identifiers.
const DEVICE_ID: usize = 0x1060;
/// The outbound windows: an array for each field, not an array of windows.
const OUTBOUND_AXI: usize = 0x1068;
const OUTBOUND_PCI: usize = 0x1088;
const OUTBOUND_MASK: usize = 0x10a8;
const OUTBOUND_ATTR: usize = 0x10c8;
const FLAGS: usize = 0x10d8;
const CAPS_BITMAP: usize = 0x10d9;
const CLASS_REV: usize = 0x10da;
const EXP_ROM_ATU: usize = 0x10e3;
/// The inbound windows: 9 bytes of fields each, 3 bytes apart.
const INBOUND_ATU: usize = 0x10ef;
const INBOUND_ATU_STEP: usize = 12;
const BAR_MASKS: usize = 0x1120;
const EXP_ROM_MASK: usize = 0x1138;

/// The `boot_cfg` block and the CLD tables.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BootCfg<'a> {
    /// The PCIe endpoint.
    pub pcie: PcieConfig,
    /// The depths of the GSM queues by their numbers; 0 is a queue that is off.
    pub gsm_queue_depths: [u16; 128],
    /// The slots the ILA checks: AAP1, AAP2, IOP. [`crate::SlotLayout`] checks them against the image.
    pub slots: [BootCfgSlot; 3],
    /// The initial values of the registers.
    pub initstring: Result<Initstring<'a>, InitstringDefect>,
    /// The CLD tables; `None` is a table without the mark.
    pub cld: [Option<CldTable<'a>>; 4],
}

impl<'a> BootCfg<'a> {
    /// Parses the `boot_cfg` block at `offset` of the image.
    pub(crate) fn parse(image: &'a [u8], offset: usize) -> Result<Self, Error> {
        let block = image.get(offset..).and_then(|rest| rest.get(..BLOCK_SIZE));
        block
            .filter(|block| block.starts_with(&SIGNATURE))
            .and_then(|block| Self::fields(image, block))
            .ok_or(Error::BadBootCfg { offset })
    }

    fn fields(image: &'a [u8], block: &'a [u8]) -> Option<Self> {
        let mut gsm_queue_depths = [0; 128];
        for (queue, depth) in gsm_queue_depths.iter_mut().enumerate() {
            *depth = read::u16_be(block, GSM_DEPTHS + queue * 2)?;
        }
        Some(Self {
            pcie: PcieConfig::fields(block)?,
            gsm_queue_depths,
            slots: [BootCfgSlot::parse(block, 0)?, BootCfgSlot::parse(block, 1)?, BootCfgSlot::parse(block, 2)?],
            initstring: Initstring::parse(block),
            cld: std::array::from_fn(|index| CldTable::parse(image, CLD + index * CLD_STEP)),
        })
    }
}

/// A slot as `boot_cfg` describes it to the ILA. The addresses are those of the first bank in both banks: the ILA adds
/// `0x400000` for the second one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BootCfgSlot {
    /// The address of the slot in the flash window `0xb8000000`.
    pub flash_addr: u32,
    /// The length of the slot, its trailer included.
    pub size: u32,
    /// The address of the stored sum. The ILA replaces it with the one it calculates.
    pub checksum_addr: u32,
    /// The fourth word; its meaning is not established.
    pub extra_word: u32,
}

impl BootCfgSlot {
    fn parse(block: &[u8], index: usize) -> Option<Self> {
        let word = |number: usize| read::u32_be(block, SLOTS + index * SLOT_STEP + number * 4);
        Some(Self { flash_addr: word(0)?, size: word(1)?, checksum_addr: word(2)?, extra_word: word(3)? })
    }

    /// Returns the offset of the slot in the image, `None` when the address is below the flash.
    pub fn offset(&self) -> Option<u32> {
        self.flash_addr.checked_sub(FLASH_BASE)
    }
}

/// The records of the initstring, which the cores write to the registers at the start.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Initstring<'a> {
    /// The key of every record in order; a core applies the records with its own key.
    pub keys: Vec<u8>,
    /// The bytes of all records.
    pub bytes: &'a [u8],
}

impl<'a> Initstring<'a> {
    fn parse(block: &'a [u8]) -> Result<Self, InitstringDefect> {
        let [marker] = read::array(block, INITSTRING_MARKER).unwrap_or_default();
        if marker != INITSTRING_VALID {
            return Err(InitstringDefect::Marker { found: marker });
        }
        let table = block.get(INITSTRING..).unwrap_or_default();
        let mut keys = Vec::new();
        let mut end = 0;
        while keys.len() < INITSTRING_MAX_RECORDS {
            let past_block = InitstringDefect::PastBlock { offset: INITSTRING + end };
            let [words] = read::array(table, end).ok_or(past_block)?;
            if words == 0 {
                break;
            }
            let record = table[end..].get(..usize::from(words) * 4).ok_or(past_block)?;
            keys.push(record[1]);
            end += record.len();
        }
        Ok(Self { keys, bytes: &table[..end] })
    }
}

/// Why the initstring cannot be read.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitstringDefect {
    /// The byte `0x160b` is not `0xa5`: the firmware ignores such a table.
    Marker {
        /// The byte.
        found: u8,
    },
    /// The record leaves the `boot_cfg` block.
    PastBlock {
        /// The offset of the record in the block.
        offset: usize,
    },
}

impl fmt::Display for InitstringDefect {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Marker { found } => write!(f, "byte {INITSTRING_MARKER:#06x} is {found:#04x}, expected 0xa5"),
            Self::PastBlock { offset } => write!(f, "record +{offset:#06x} extends past boot_cfg block"),
        }
    }
}

/// The order of the bytes of a word.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ByteOrder {
    /// The lowest byte is the first.
    Little,
    /// The highest byte is the first.
    Big,
}

/// The rate a CLD table is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CldKind {
    /// SATA, 1.5 Gbit/s.
    SataG1,
    /// SATA, 3 Gbit/s.
    SataG2,
    /// SAS, 3 Gbit/s.
    SasG2,
    /// SAS, 6 Gbit/s.
    SasG3,
    /// Another value of the field.
    Other(u8),
}

/// A table of the transmitter settings of the PHYs by the loss of the line.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CldTable<'a> {
    /// The rate of the link.
    pub kind: CldKind,
    /// The order of the bytes in which word 0 has its mark. The specification does not name it.
    pub byte_order: ByteOrder,
    /// The whole table.
    pub bytes: &'a [u8],
}

impl<'a> CldTable<'a> {
    fn parse(image: &'a [u8], offset: usize) -> Option<Self> {
        let bytes = image.get(offset..)?.get(..CLD_STEP)?;
        let words = [(ByteOrder::Little, read::u32_le(bytes, 0)?), (ByteOrder::Big, read::u32_be(bytes, 0)?)];
        let (byte_order, word) = words.into_iter().find(|(_, word)| word & 0xffff == CLD_MAGIC)?;
        let kind = match (word >> 22 & 0xf) as u8 {
            0 => CldKind::SataG1,
            1 => CldKind::SataG2,
            2 => CldKind::SasG2,
            3 => CldKind::SasG3,
            other => CldKind::Other(other),
        };
        Some(Self { kind, byte_order, bytes })
    }
}

/// An address translation window from the card to the memory of the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OutboundAtuWindow {
    /// The address on the AXI bus of the chip.
    pub axi_addr: u64,
    /// The address on the PCI bus.
    pub pci_addr: u64,
    /// The size mask; bit 0 enables the window.
    pub mask: u64,
    /// The attributes, as the ILA writes them to the register.
    pub attr: u32,
}

impl OutboundAtuWindow {
    fn parse(block: &[u8], index: usize) -> Option<Self> {
        Some(Self {
            axi_addr: read::u64_be(block, OUTBOUND_AXI + index * 8)?,
            pci_addr: read::u64_be(block, OUTBOUND_PCI + index * 8)?,
            mask: read::u64_be(block, OUTBOUND_MASK + index * 8)?,
            attr: read::u32_be(block, OUTBOUND_ATTR + index * 4)?,
        })
    }
}

/// An address translation window from the host to the card: of a BAR or of the expansion ROM.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InboundAtuWindow {
    /// The address on the AXI bus of the chip, 40 bits long.
    pub axi_addr: u64,
    /// The size mask with the flags in the low bits, as the ILA writes it to the register.
    pub mask: u32,
}

impl InboundAtuWindow {
    /// Parses the window at `offset`: one high byte and four low bytes of the address, then the mask.
    fn parse(block: &[u8], offset: usize) -> Option<Self> {
        let [high] = read::array(block, offset)?;
        let low = read::u32_be(block, offset + 1)?;
        Some(Self { axi_addr: u64::from(high) << 32 | u64::from(low), mask: read::u32_be(block, offset + 5)? })
    }
}

/// Known PCI class codes of the PM8011 endpoint (`boot_cfg + 0x10da` and Option ROM `PCIR + 0x0d`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PciClass {
    /// RAID storage controller (`01:04:00`), stock HPE Smart Array class.
    Raid,
    /// Serial Attached SCSI (SAS) HBA controller (`01:07:00`).
    Sas,
}

impl PciClass {
    /// Returns the 3-byte class code in Option ROM `PCIR` order: `[prog_if, subclass, base]`.
    pub const fn class_code_pcir(self) -> [u8; 3] {
        match self {
            Self::Raid => [0x00, 0x04, 0x01],
            Self::Sas => [0x00, 0x07, 0x01],
        }
    }

    /// Returns the 3-byte class code in `boot_cfg + 0x10da` big-endian order: `[base, subclass, prog_if]`.
    pub const fn class_code_be(self) -> [u8; 3] {
        match self {
            Self::Raid => [0x01, 0x04, 0x00],
            Self::Sas => [0x01, 0x07, 0x00],
        }
    }

    /// Decodes a 3-byte class code in Option ROM `PCIR` order (`[prog_if, subclass, base]`).
    pub const fn from_pcir(code: [u8; 3]) -> Option<Self> {
        match code {
            [0x00, 0x04, 0x01] => Some(Self::Raid),
            [0x00, 0x07, 0x01] => Some(Self::Sas),
            _ => None,
        }
    }

    /// Decodes a 3-byte class code in `boot_cfg` big-endian order (`[base, subclass, prog_if]`).
    pub const fn from_be(code: [u8; 3]) -> Option<Self> {
        match code {
            [0x01, 0x04, 0x00] => Some(Self::Raid),
            [0x01, 0x07, 0x00] => Some(Self::Sas),
            _ => None,
        }
    }

    /// Returns a human-readable description of the PCI class code.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Raid => "RAID (01:04:00)",
            Self::Sas => "SAS (01:07:00)",
        }
    }
}

/// Patches the 3-byte PCI class code at `boot_cfg + 0x10da` (`0x2810da..0x2810dd`), preserving the chip revision byte
/// at `0x2810dd`.
///
/// Recalculate the ILA 8-bit checksum afterwards with [`crate::checksum::recalculate_checksum8`].
///
/// # Errors
///
/// - [`Error::ImageSize`] when `image` is not 4 MiB long;
/// - [`Error::BadBootCfg`] when the `boot_cfg` signature at `0x280000` is missing.
pub fn patch_boot_cfg_pci_class(image: &mut [u8], pci_class: PciClass) -> Result<(), Error> {
    patch_boot_cfg_class_bytes(image, pci_class.class_code_be())
}

/// Patches raw 3-byte big-endian PCI class code `[base, subclass, prog_if]` at `0x2810da..0x2810dd`, preserving the
/// chip revision byte at `0x2810dd`.
pub(crate) fn patch_boot_cfg_class_bytes(image: &mut [u8], class_be: [u8; 3]) -> Result<(), Error> {
    if image.len() != IMAGE_SIZE {
        return Err(Error::ImageSize { actual: image.len() });
    }
    if !image[BOOT_CFG..].starts_with(&SIGNATURE) {
        return Err(Error::BadBootCfg { offset: BOOT_CFG });
    }
    let offset = BOOT_CFG + CLASS_REV;
    image[offset..offset + 3].copy_from_slice(&class_be);
    Ok(())
}

/// What the firmware programs into the PCIe endpoint. The fields are big-endian in the image.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PcieConfig {
    /// The default MSI-X vector.
    pub default_msix_vector: u8,
    /// The offset in the configuration space of the BAR that holds the CISS configuration table; `0x10` is BAR0.
    pub cfg_table_bar_offset: u8,
    /// The device ID.
    pub device_id: u16,
    /// The vendor ID.
    pub vendor_id: u16,
    /// The subsystem device ID.
    pub subsys_device: u16,
    /// The subsystem vendor ID.
    pub subsys_vendor: u16,
    /// The outbound windows 0 to 3.
    pub outbound_atu: [OutboundAtuWindow; 4],
    /// The flags; the meaning of the bits is not established.
    pub flags: u8,
    /// The bitmap of the PCI capabilities.
    pub caps_bitmap: u8,
    /// The class code in the upper three bytes and the revision in the lowest, as in the configuration space.
    pub class_rev: u32,
    /// The window of the expansion ROM.
    pub exp_rom_atu: InboundAtuWindow,
    /// The inbound windows 0 to 3.
    pub inbound_atu: [InboundAtuWindow; 4],
    /// The size masks of BAR0 to BAR5; 0 is an absent BAR.
    pub bar_masks: [u32; 6],
    /// The size mask of the expansion ROM.
    pub exp_rom_mask: u32,
}

impl PcieConfig {
    /// Returns the board the subsystem IDs name.
    pub fn board_model(&self) -> BoardModel {
        BoardModel::from_subsys(self.subsys_vendor, self.subsys_device)
    }

    /// Returns the 3-byte PCI class code `[base, subclass, prog_if]` from `class_rev`.
    pub const fn class_code_be(&self) -> [u8; 3] {
        let [base, sub, prog_if, _rev] = self.class_rev.to_be_bytes();
        [base, sub, prog_if]
    }

    /// Returns the recognized [`PciClass`] of `class_rev`, if any.
    pub const fn pci_class(&self) -> Option<PciClass> {
        PciClass::from_be(self.class_code_be())
    }

    fn fields(block: &[u8]) -> Option<Self> {
        let outbound = |index| OutboundAtuWindow::parse(block, index);
        let inbound = |index| InboundAtuWindow::parse(block, INBOUND_ATU + index * INBOUND_ATU_STEP);
        let mut bar_masks = [0; 6];
        for (index, mask) in bar_masks.iter_mut().enumerate() {
            *mask = read::u32_be(block, BAR_MASKS + index * 4)?;
        }
        let [default_msix_vector] = read::array(block, DEFAULT_MSIX_VECTOR)?;
        let [cfg_table_bar_offset] = read::array(block, CFG_TABLE_BAR_OFFSET)?;
        let [flags] = read::array(block, FLAGS)?;
        let [caps_bitmap] = read::array(block, CAPS_BITMAP)?;
        Some(Self {
            default_msix_vector,
            cfg_table_bar_offset,
            device_id: read::u16_be(block, DEVICE_ID)?,
            vendor_id: read::u16_be(block, DEVICE_ID + 2)?,
            subsys_device: read::u16_be(block, DEVICE_ID + 4)?,
            subsys_vendor: read::u16_be(block, DEVICE_ID + 6)?,
            outbound_atu: [outbound(0)?, outbound(1)?, outbound(2)?, outbound(3)?],
            flags,
            caps_bitmap,
            class_rev: read::u32_be(block, CLASS_REV)?,
            exp_rom_atu: InboundAtuWindow::parse(block, EXP_ROM_ATU)?,
            inbound_atu: [inbound(0)?, inbound(1)?, inbound(2)?, inbound(3)?],
            bar_masks,
            exp_rom_mask: read::u32_be(block, EXP_ROM_MASK)?,
        })
    }
}
