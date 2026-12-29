//! What the controller tells the host about itself: the firmware half of the `CfgTable` and the `IDENTIFY` data.

use pm8011_pac::pcie::MSI_WINDOW;
use pm8011_proto::board::{BoardId, PCI_DEVICE, PCI_VENDOR};
use pm8011_proto::cfg::{Capabilities, CfgTable, FwVersion, IdentifyData, SIGNATURE};
use pm8011_proto::log::{DEFAULT_LOG_OFFSET, DEFAULT_LOG_SIZE};
use pm8011_proto::queue::MAX_SGL_ENTRIES;
use pm8011_proto::regs::FwState;
use pm8011_proto::{PROTO_MAJOR, PROTO_MINOR};

/// The number of queue pairs.
///
/// Every command may bring a word to the hardware queue 9, which holds 0x400 of them (`gsm_queues`), so
/// `MAX_QUEUE_PAIRS * (MAX_DEPTH - 1)` stays below that.
pub const MAX_QUEUE_PAIRS: u16 = 4;
/// The highest depth of a ring.
pub const MAX_DEPTH: u16 = 256;
/// The longest data of a command: what one BDMA descriptor moves.
pub const MAX_TRANSFER_BYTES: u32 = 0x10_0000;
/// The number of PHYs of the chip.
const MAX_PHYS: u16 = 8;

const _: () = assert!(MAX_QUEUE_PAIRS as u32 * (MAX_DEPTH as u32 - 1) <= 1024);

/// The ranges of the address space of the DMA engine, start and end, that are not memory of the host: the outbound
/// windows of the PCIe core and the window whose writes become interrupts.
const RESERVED_WINDOWS: [(u64, u64); 4] = [
    (0x100_0000_0000, 0x104_0000_0000),
    (0x140_0000_0000, 0x144_0000_0000),
    (0x180_0000_0000, 0x184_0000_0000),
    (MSI_WINDOW, MSI_WINDOW + 0x1_0000),
];

/// The end of the memory of the host that the controller can reach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddressLimit(u64);

impl AddressLimit {
    /// The addresses of 64 bits.
    pub const HOST_64_BIT: Self = Self(u64::MAX);
    /// The addresses of 32 bits.
    pub const BELOW_4_GIB: Self = Self(1 << 32);

    /// Returns whether a range ends below the limit and touches no window of the controller itself.
    pub fn reaches(self, host_addr: u64, length: u64) -> bool {
        if host_addr == 0 && length > 0 {
            return false;
        }
        let Some(end) = host_addr.checked_add(length) else { return false };
        for (window_start, window_end) in RESERVED_WINDOWS {
            if host_addr < window_end && window_start < end {
                return false;
            }
        }
        end <= self.0
    }
}

/// What differs between boards, chips and builds.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Identity {
    /// The version of the firmware.
    pub fw_version: FwVersion,
    /// The name of the build; the host gets the first 32 bytes.
    pub fw_build: &'static str,
    /// The revision of the chip.
    pub asic_rev: u32,
    /// The size of the DDR2 in MiB.
    pub ddr_size_mib: u32,
    /// The subsystem vendor ID in the configuration space.
    pub subsys_vendor: u16,
    /// The subsystem device ID in the configuration space.
    pub subsys_device: u16,
    /// The PHYs that are wired on the board, one bit for each; 0 when that is not known.
    pub phy_present_mask: u32,
    /// The base SAS address, 0 when it is not known.
    pub sas_wwn: u64,
    /// What the firmware can do.
    pub capabilities: Capabilities,
}

impl Identity {
    /// Returns the table with the half of the host empty and the state [`FwState::Booting`].
    pub fn table(&self) -> CfgTable {
        let has_log = self.capabilities.contains(Capabilities::LOG_RING);
        let (log_offset, log_size) = if has_log { (DEFAULT_LOG_OFFSET, DEFAULT_LOG_SIZE) } else { (0, 0) };
        CfgTable {
            signature: SIGNATURE,
            proto_major: PROTO_MAJOR,
            proto_minor: PROTO_MINOR,
            fw_version: self.fw_version.to_raw(),
            asic_rev: self.asic_rev,
            capabilities: self.capabilities.raw(),
            max_queues: MAX_QUEUE_PAIRS,
            max_queue_depth: MAX_DEPTH,
            max_sgl_entries: MAX_SGL_ENTRIES,
            max_phys: MAX_PHYS,
            max_transfer_bytes: MAX_TRANSFER_BYTES,
            active_state: FwState::Booting.to_raw(),
            sas_wwn: self.sas_wwn,
            subsys_vendor: self.subsys_vendor,
            subsys_device: self.subsys_device,
            board_id: self.board() as u16,
            log_offset,
            log_size,
            ..CfgTable::zeroed()
        }
    }

    /// Returns the data of `IDENTIFY_CONTROLLER` with the PHYs that are switched on.
    pub fn identify_data(&self, phy_enabled_mask: u32) -> IdentifyData {
        IdentifyData {
            proto_major: PROTO_MAJOR,
            proto_minor: PROTO_MINOR,
            fw_version: self.fw_version.to_raw(),
            asic_rev: self.asic_rev,
            ddr_size_mib: self.ddr_size_mib,
            capabilities: self.capabilities.raw(),
            sas_wwn: self.sas_wwn,
            phy_present_mask: self.phy_present_mask,
            phy_enabled_mask,
            pci_vendor: PCI_VENDOR,
            pci_device: PCI_DEVICE,
            subsys_vendor: self.subsys_vendor,
            subsys_device: self.subsys_device,
            board_id: self.board() as u16,
            max_phys: MAX_PHYS,
            model: padded(self.board().as_str()),
            fw_build: padded(self.fw_build),
            ..IdentifyData::zeroed()
        }
    }

    /// Returns the addresses of the host that the controller can reach.
    ///
    /// Without [`Capabilities::DMA_64BIT`] the host has promised to stay below 4 GiB.
    pub const fn address_limit(&self) -> AddressLimit {
        let is_64_bit = self.capabilities.contains(Capabilities::DMA_64BIT);
        if is_64_bit { AddressLimit::HOST_64_BIT } else { AddressLimit::BELOW_4_GIB }
    }

    /// Returns whether the controller can reach a range in the memory of the host.
    pub fn reaches(&self, host_addr: u64, length: u64) -> bool {
        self.address_limit().reaches(host_addr, length)
    }

    /// Returns the board; a device ID means nothing without the vendor.
    fn board(&self) -> BoardId {
        match self.subsys_vendor {
            PCI_VENDOR => BoardId::from_subsys_device(self.subsys_device),
            _ => BoardId::Unknown,
        }
    }
}

/// Returns the first 32 bytes of the text, padded with NUL.
fn padded(text: &str) -> [u8; 32] {
    let mut field = [0; 32];
    for (byte, value) in field.iter_mut().zip(text.bytes()) {
        *byte = value;
    }
    field
}

#[cfg(test)]
mod tests {
    use super::AddressLimit;

    #[test]
    fn the_memory_of_the_host_is_all_that_no_window_takes() {
        for (host_addr, length, is_reached) in [
            (0x1_0000_0000, 0x1000, true),
            (0x7f_ffff_0000, 0x1_0000, true),
            // Up to the first byte of a window and from the first byte behind it.
            (0x1bf_ffff_f000, 0x1000, true),
            (0x1bf_ffff_f000, 0x1001, false),
            (0x1c0_0000_ffff, 1, false),
            (0x1c0_0001_0000, 0x1000, true),
            (0xff_ffff_f000, 0x1000, true),
            (0xff_ffff_f000, 0x2000, false),
            (0x103_ffff_ffff, 1, false),
            (0x104_0000_0000, 0x1000, true),
            (0x140_0000_0000, 0x1000, false),
            (0x180_0000_0000, 0x1000, false),
            // A range around a whole window.
            (0x1b0_0000_0000, 0x20_0000_0000, false),
            // The end does not fit into 64 bits.
            (u64::MAX - 0xfff, 0x1000, false),
            // Address 0 is refused for non-empty ranges, allowed for length 0.
            (0, 1, false),
            (0, 0x1000, false),
            (0, 0, true),
        ] {
            assert_eq!(AddressLimit::HOST_64_BIT.reaches(host_addr, length), is_reached, "{host_addr:#x} {length:#x}");
        }
    }

    #[test]
    fn a_host_without_64_bits_stays_below_4_gib() {
        assert!(AddressLimit::BELOW_4_GIB.reaches(0xffff_f000, 0x1000));
        assert!(!AddressLimit::BELOW_4_GIB.reaches(0xffff_f000, 0x1001));
    }
}
