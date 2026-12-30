//! What an image of 4 MiB and a bank without an ILA have in common, and the text about each part.
//!
//! [`crate::inspect`] and [`crate::diff`] describe the parts with the same words.

use std::collections::BTreeSet;

use pm8011_image::{
    BankState, BootCfg, ByteOrder, CldKind, CpqLzhContainer, Error, FirmwareImage, FlashWcsInfo, PciClass, PcieConfig,
    SandmanHeader, SecondBankImage, SlotLayout, verify_slot_crc,
};

/// The GSM queue the host puts its commands into.
const HOST_QUEUE: usize = 9;

/// The parts of an image or of a bank.
pub(crate) struct Summary<'i, 'a> {
    /// The 4 MiB the parts were parsed from.
    pub(crate) bytes: &'a [u8],
    pub(crate) has_ila: bool,
    pub(crate) header: &'i SandmanHeader,
    pub(crate) tail_header: Option<&'i SandmanHeader>,
    pub(crate) boot_cfg: &'i BootCfg<'a>,
    pub(crate) layout: SlotLayout,
    pub(crate) option_rom: &'a [u8],
    pub(crate) containers: &'i [CpqLzhContainer<'a>],
    pub(crate) flash_wcs: Option<FlashWcsInfo>,
}

impl<'i, 'a> Summary<'i, 'a> {
    pub(crate) fn of_image(bytes: &'a [u8], image: &'i FirmwareImage<'a>) -> Self {
        let [header, tail_header] = image.sandman();
        Self {
            bytes,
            has_ila: true,
            header,
            tail_header: Some(tail_header),
            boot_cfg: image.boot_cfg(),
            layout: SlotLayout::of_image(bytes),
            option_rom: image.option_rom_bytes(),
            containers: image.containers(),
            flash_wcs: image.flash_wcs,
        }
    }

    fn of_second_bank(bytes: &'a [u8], bank: &'i SecondBankImage<'a>) -> Self {
        Self {
            bytes,
            has_ila: false,
            header: bank.header(),
            tail_header: bank.tail_header(),
            boot_cfg: bank.boot_cfg(),
            layout: SlotLayout::of_image(bytes),
            option_rom: bank.option_rom_bytes(),
            containers: bank.containers(),
            flash_wcs: bank.flash_wcs,
        }
    }

    /// Returns the parts of a bank, or why it has none.
    pub(crate) fn of_bank(bytes: &'a [u8], state: &'i BankState<'a>) -> Result<Self, Error> {
        match state {
            BankState::Valid(image) => Ok(Self::of_image(bytes, image)),
            BankState::SecondBank(bank) => Ok(Self::of_second_bank(bytes, bank)),
            BankState::Erased => Err(Error::ErasedBank),
            BankState::Invalid(error) => Err(error.clone()),
        }
    }

    /// Returns the text about the CRC-32 of all slots.
    pub(crate) fn slot_crcs(&self) -> Result<String, Error> {
        let mut damaged = Vec::new();
        for slot in self.layout.slots() {
            let crc = verify_slot_crc(self.bytes, slot)?;
            if crc.stored != crc.actual {
                damaged.push(slot.name);
            }
        }
        if damaged.is_empty() {
            Ok(format!("valid for all slots ({})", self.layout.slots().len()))
        } else {
            Ok(format!("MISMATCH: {}", damaged.join(", ")))
        }
    }
}

/// Returns the versions of a header.
pub(crate) fn versions(header: &SandmanHeader) -> String {
    format!("BB={} FW={}", header.boot_block, header.firmware)
}

/// Returns the subsystem IDs and the board they name.
pub(crate) fn subsystem(pcie: &PcieConfig) -> String {
    let board = match pcie.board_model().name() {
        Some(name) => format!("HPE Smart Array {name}"),
        None => "unknown board".to_owned(),
    };
    format!("{:04x}:{:04x} ({board})", pcie.subsys_vendor, pcie.subsys_device)
}

/// Formats a 3-byte big-endian PCI class code (`[base, subclass, prog_if]`) with its known name.
pub(crate) fn format_pci_class_be(code: [u8; 3]) -> String {
    let [base, sub, prog_if] = code;
    match PciClass::from_be(code) {
        Some(PciClass::Raid) => "01:04:00 RAID".to_owned(),
        Some(PciClass::Sas) => "01:07:00 SAS".to_owned(),
        None => format!("{base:02x}:{sub:02x}:{prog_if:02x}"),
    }
}

/// Formats a 3-byte Option ROM `PCIR` class code (`[prog_if, subclass, base]`) with its known name.
pub(crate) fn format_pci_class_pcir(code: [u8; 3]) -> String {
    format_pci_class_be([code[2], code[1], code[0]])
}

/// Returns a line about each table of `boot_cfg` apart from the PCIe one.
pub(crate) fn boot_cfg_tables(summary: &Summary<'_, '_>) -> [String; 5] {
    let boot_cfg = summary.boot_cfg;
    [
        format!("  GSM        {}", gsm(boot_cfg)),
        format!("  unpack     {}", unpack_buffers(boot_cfg)),
        format!("  ILA slots  {}", slots(summary)),
        format!("  initstring {}", initstring(boot_cfg)),
        format!("  CLD        {}", cld(boot_cfg)),
    ]
}

pub(crate) fn gsm(boot_cfg: &BootCfg<'_>) -> String {
    let depths = &boot_cfg.gsm_queue_depths;
    let active = depths.iter().filter(|depth| **depth != 0).count();
    format!("queue {HOST_QUEUE}: depth {:#x}, {active} of {} rings active", depths[HOST_QUEUE], depths.len())
}

/// Returns the buffers the ILA unpacks to, as recorded in `boot_cfg + 0x1000..0x1010`.
pub(crate) fn unpack_buffers(boot_cfg: &BootCfg<'_>) -> String {
    let [aap1, others] = boot_cfg.unpack_buffers;
    format!("AAP1 {aap1}, AAP2 and IOP {others}")
}

pub(crate) fn slots(summary: &Summary<'_, '_>) -> String {
    let records = summary.boot_cfg.slots.map(|slot| format!("{:#010x}+{:#x}", slot.flash_addr, slot.size)).join(", ");
    match summary.layout.verify_boot_cfg() {
        Ok(()) => format!("{records} (aap1.mem, aap2.mem, firmware.stp)"),
        Err(error) => format!("{records} — MISMATCH: {error}"),
    }
}

pub(crate) fn initstring(boot_cfg: &BootCfg<'_>) -> String {
    match &boot_cfg.initstring {
        Ok(initstring) => {
            let unique: BTreeSet<_> = initstring.keys.iter().collect();
            let keys: Vec<_> = unique.iter().map(|key| format!("{key:#04x}")).collect();
            format!("{} records, keys: {}", initstring.keys.len(), keys.join(" "))
        }
        Err(defect) => format!("unreadable: {defect}"),
    }
}

pub(crate) fn cld(boot_cfg: &BootCfg<'_>) -> String {
    let tables = boot_cfg.cld.each_ref().map(|table| {
        let Some(table) = table else { return "none".to_owned() };
        let kind = match table.kind {
            CldKind::SataG1 => "SATA G1".to_owned(),
            CldKind::SataG2 => "SATA G2".to_owned(),
            CldKind::SasG2 => "SAS G2".to_owned(),
            CldKind::SasG3 => "SAS G3".to_owned(),
            CldKind::Other(kind) => format!("type {kind}"),
        };
        let order = match table.byte_order {
            ByteOrder::Little => "LE",
            ByteOrder::Big => "BE",
        };
        format!("{kind} ({order})")
    });
    tables.join(", ")
}
