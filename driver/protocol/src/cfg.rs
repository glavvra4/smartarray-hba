//! The configuration: what the firmware offers, what the host chooses and how the firmware checks the choice.

use crate::MAX_QUEUES;
use crate::flash::{EMERGENCY_SWITCH_MAGIC, EmergencySwitchError, FlashBank};
use crate::queue::{Cqe, QueueDepth, Sqe};
use crate::wire::wire_struct;

/// The signature of a [`CfgTable`] of this protocol. The stock firmware has `CISS` there.
pub const SIGNATURE: [u8; 8] = *b"PM8011H\0";
/// The only value of [`CfgTable::host_page_size`] in this version.
pub const HOST_PAGE_SIZE: u32 = 4096;
/// The alignment of the rings and of the array of [`QueueDesc`] in the memory of the host.
pub const RING_ALIGN: u64 = 64;
/// The offset of the half of [`CfgTable`] that the host writes.
pub const CFG_HOST_OFFSET: usize = 0x80;

/// What the firmware can do, the value of [`CfgTable::capabilities`]. The host ignores the bits it does not know.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capabilities(u64);

impl Capabilities {
    /// The controller reaches the memory of the host above 4 GiB.
    pub const DMA_64BIT: Self = Self(1 << 0);
    /// The controller triggers a vector of MSI-X for each queue.
    pub const MSIX: Self = Self(1 << 1);
    /// The command `ECHO_DMA`.
    pub const ECHO_DMA: Self = Self(1 << 2);
    /// The command `STP_EXEC`.
    pub const SAS_STP: Self = Self(1 << 3);
    /// The commands `SSP_EXEC` and `SSP_TMF`.
    pub const SAS_SSP: Self = Self(1 << 4);
    /// Commands `STP_EXEC` queued by the device.
    pub const NCQ: Self = Self(1 << 5);
    /// The command `SMP_EXEC`.
    pub const SMP: Self = Self(1 << 6);
    /// The log ring of [`crate::log`] at [`CfgTable::log_offset`].
    pub const LOG_RING: Self = Self(1 << 7);
    /// The command `LOAD_WCS`.
    pub const LOAD_WCS: Self = Self(1 << 8);
    /// The commands `FLASH_INFO`, `FLASH_READ`, `FLASH_WRITE_SECTOR` and `FLASH_SWITCH_BANK`.
    pub const FLASH_OPS: Self = Self(1 << 9);
    /// The doorbell bit [`crate::regs::DB_EMERGENCY_SWITCH_BANK`].
    pub const EMERGENCY_BANK_SWITCH: Self = Self(1 << 10);
    /// The command `ASYNC_EVENT`, which reports what happens at the PHYs.
    pub const AEN: Self = Self(1 << 11);
    /// Wide ports, built-in SAS expander discovery, `TARGET_LIST`, and `TARGET_RESET`.
    pub const EXPANDER: Self = Self(1 << 12);
    /// The adaptation of the receiver (DFE) for links of 6 Gbit/s, and its state in [`crate::sas::PhyInfoEntry`].
    pub const DFE: Self = Self(1 << 13);

    /// Returns the capabilities of the field.
    pub const fn from_raw(raw: u64) -> Self {
        Self(raw)
    }

    /// Returns the value of the field.
    pub const fn raw(self) -> u64 {
        self.0
    }

    /// Returns the capabilities of both sets.
    pub const fn union(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }

    /// Returns whether the set has every capability of `other`.
    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

/// How the firmware reports completions, chosen by [`CfgTable::host_features`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Notification {
    /// One vector for all queues: MSI, or INTx when the host has enabled neither MSI nor MSI-X.
    SingleVector,
    /// The MSI-X vector of [`QueueDesc::msix_vector`].
    Msix,
    /// No interrupts: the host polls the completion rings.
    Polling,
}

impl Notification {
    /// The bit of [`CfgTable::host_features`] of [`Notification::Msix`].
    pub const FEAT_MSIX: u64 = 1 << 0;
    /// The bit of [`CfgTable::host_features`] of [`Notification::Polling`].
    pub const FEAT_POLLING: u64 = 1 << 1;

    /// Returns the choice of the field, `None` for both bits together and for an unknown bit.
    pub const fn from_features(raw: u64) -> Option<Self> {
        match raw {
            0 => Some(Self::SingleVector),
            Self::FEAT_MSIX => Some(Self::Msix),
            Self::FEAT_POLLING => Some(Self::Polling),
            _ => None,
        }
    }
}

/// The version of the firmware, packed as `major << 24 | minor << 16 | patch`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FwVersion {
    /// The major version.
    pub major: u8,
    /// The minor version.
    pub minor: u8,
    /// The patch version.
    pub patch: u16,
}

impl FwVersion {
    /// Returns the value of the field `fw_version`.
    pub const fn to_raw(self) -> u32 {
        let [patch_high, patch_low] = self.patch.to_be_bytes();
        u32::from_be_bytes([self.major, self.minor, patch_high, patch_low])
    }

    /// Returns the version of the field `fw_version`.
    pub const fn from_raw(raw: u32) -> Self {
        let [major, minor, patch_high, patch_low] = raw.to_be_bytes();
        Self { major, minor, patch: u16::from_be_bytes([patch_high, patch_low]) }
    }
}

wire_struct! {
    /// The configuration table in the GSM, `BAR0 + CTMEM`. The host reads and writes it by aligned 32-bit words.
    ///
    /// The firmware fills the first half before [`crate::regs::FwState::Ready`]; the host fills the second one before
    /// [`crate::regs::DB_CFG_COMMIT`], except for the two `emergency` fields: those it fills before
    /// [`crate::regs::DB_EMERGENCY_SWITCH_BANK`].
    #[repr(C)]
    pub struct CfgTable [256] {
        /// [`SIGNATURE`].
        0x00 => signature: [u8; 8],
        /// [`crate::PROTO_MAJOR`].
        0x08 => proto_major: u16,
        /// [`crate::PROTO_MINOR`].
        0x0a => proto_minor: u16,
        /// The value of [`FwVersion`].
        0x0c => fw_version: u32,
        /// The revision of the chip from `0xbf800024`; 2 is the revision C of the P212.
        0x10 => asic_rev: u32,
        /// Reserved, 0.
        0x14 => reserved0: u32,
        /// The value of [`Capabilities`].
        0x18 => capabilities: u64,
        /// The highest number of queue pairs, 1 to [`MAX_QUEUES`].
        0x20 => max_queues: u16,
        /// The highest depth of a ring, a [`QueueDepth`].
        0x22 => max_queue_depth: u16,
        /// The highest number of entries in a list, up to [`crate::queue::MAX_SGL_ENTRIES`].
        0x24 => max_sgl_entries: u16,
        /// The number of PHYs of the chip, 8 on the PM8011.
        0x26 => max_phys: u16,
        /// The highest length of the data of a command, at least 4096.
        0x28 => max_transfer_bytes: u32,
        /// A counter that grows at least once a second while the firmware is alive.
        0x2c => heartbeat: u32,
        /// The same value as in the scratchpad.
        0x30 => active_state: u32,
        /// 0, the [`ConfigError`] of the last commit, the code of the fault or the [`EmergencySwitchError`].
        0x34 => last_error: u32,
        /// The base SAS address of the controller.
        0x38 => sas_wwn: u64,
        /// The subsystem vendor ID of the board, [`crate::board::PCI_VENDOR`].
        0x40 => subsys_vendor: u16,
        /// The subsystem device ID of the board.
        0x42 => subsys_device: u16,
        /// The value of [`crate::board::BoardId`].
        0x44 => board_id: u16,
        /// Reserved, 0.
        0x46 => reserved1a: u16,
        /// The offset of the log ring in BAR0, a multiple of 4; 0 when there is none.
        0x48 => log_offset: u32,
        /// The size of the log ring with its header, a multiple of 4; 0 when there is none.
        0x4c => log_size: u32,
        /// Reserved, 0.
        0x50 => reserved1: [u8; 48],
        /// The major version the host speaks.
        0x80 => host_proto_major: u16,
        /// The minor version the host speaks, not above `proto_minor`.
        0x82 => host_proto_minor: u16,
        /// Reserved, 0.
        0x84 => reserved2: u32,
        /// The bits of [`Notification`].
        0x88 => host_features: u64,
        /// The number of queue pairs, 1 to `max_queues`.
        0x90 => num_queues: u16,
        /// The depth of every ring, up to `max_queue_depth`.
        0x92 => queue_depth: u16,
        /// Reserved, 0.
        0x94 => reserved3: u32,
        /// The DMA address of an array of `num_queues` [`QueueDesc`].
        0x98 => queue_desc_addr: u64,
        /// [`HOST_PAGE_SIZE`].
        0xa0 => host_page_size: u32,
        /// How long a command may run before the firmware completes it with a timeout; 0 is no limit.
        0xa4 => cmd_timeout_ms: u32,
        /// Reserved, 0.
        0xa8 => reserved4: [u8; 72],
        /// [`EMERGENCY_SWITCH_MAGIC`] for [`crate::regs::DB_EMERGENCY_SWITCH_BANK`], otherwise 0.
        0xf0 => emergency_magic: u32,
        /// The [`FlashBank`] for [`crate::regs::DB_EMERGENCY_SWITCH_BANK`], otherwise 0.
        0xf4 => emergency_bank: u32,
        /// Reserved, 0.
        0xf8 => reserved5: [u8; 8],
    }
}

wire_struct! {
    /// A queue pair, in the memory of the host.
    #[repr(C)]
    pub struct QueueDesc [32] {
        /// The DMA address of the submission ring.
        0x00 => sq_dma_addr: u64,
        /// The DMA address of the completion ring.
        0x08 => cq_dma_addr: u64,
        /// The depth of both rings, equal to `queue_depth` of the table.
        0x10 => depth: u16,
        /// The MSI-X vector, 0 without MSI-X.
        0x12 => msix_vector: u16,
        /// [`QueueDesc::ENABLE`] and [`QueueDesc::IRQ_ENABLE`].
        0x14 => flags: u32,
        /// Reserved, 0.
        0x18 => reserved: u64,
    }
}

wire_struct! {
    /// The data of `IDENTIFY_CONTROLLER`.
    #[repr(C)]
    pub struct IdentifyData [256] {
        /// The same as in [`CfgTable`].
        0x00 => proto_major: u16,
        /// The same as in [`CfgTable`].
        0x02 => proto_minor: u16,
        /// The same as in [`CfgTable`].
        0x04 => fw_version: u32,
        /// The same as in [`CfgTable`].
        0x08 => asic_rev: u32,
        /// The size of the DDR2 in MiB.
        0x0c => ddr_size_mib: u32,
        /// The same as in [`CfgTable`].
        0x10 => capabilities: u64,
        /// The same as in [`CfgTable`].
        0x18 => sas_wwn: u64,
        /// The PHYs of the chip that are wired on the board, one bit for each.
        0x20 => phy_present_mask: u32,
        /// The PHYs that are enabled, one bit for each.
        0x24 => phy_enabled_mask: u32,
        /// The PCI vendor ID, [`crate::board::PCI_VENDOR`].
        0x28 => pci_vendor: u16,
        /// The PCI device ID, [`crate::board::PCI_DEVICE`].
        0x2a => pci_device: u16,
        /// The same as in [`CfgTable`].
        0x2c => subsys_vendor: u16,
        /// The same as in [`CfgTable`].
        0x2e => subsys_device: u16,
        /// The same as in [`CfgTable`].
        0x30 => board_id: u16,
        /// The same as in [`CfgTable`].
        0x32 => max_phys: u16,
        /// Reserved, 0.
        0x34 => reserved0: [u8; 12],
        /// The model, ASCII padded with NUL; a name of 32 characters has no NUL.
        0x40 => model: [u8; 32],
        /// The build of the firmware, in the format of `model`.
        0x60 => fw_build: [u8; 32],
        /// Reserved, 0.
        0x80 => reserved1: [u8; 128],
    }
}

/// Why the firmware refuses the configuration, the value of [`CfgTable::last_error`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum ConfigError {
    /// The major version differs, or the minor one is above the version of the firmware.
    ProtoVersion = 1,
    /// `host_features` has a contradiction, an unknown bit or MSI-X without the capability.
    Features = 2,
    /// `num_queues` is 0 or above the limit.
    QueueCount = 3,
    /// `queue_depth` is no [`QueueDepth`] or is above the limit.
    QueueDepth = 4,
    /// `host_page_size` is not [`HOST_PAGE_SIZE`].
    PageSize = 5,
    /// `queue_desc_addr` or a field of an enabled [`QueueDesc`] is not valid.
    QueueDesc = 6,
    /// The DMA read of the [`QueueDesc`] array failed.
    QueueDescDma = 7,
}

/// The configuration of the host after the check: what the firmware works by.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HostConfig {
    notification: Notification,
    num_queues: u16,
    depth: QueueDepth,
    queue_desc_addr: u64,
    cmd_timeout_ms: u32,
}

impl CfgTable {
    /// Checks the host half of the table against the limits of the firmware half.
    ///
    /// # Errors
    ///
    /// The [`ConfigError`] of the first field that is wrong.
    pub fn host_config(&self) -> Result<HostConfig, ConfigError> {
        if self.host_proto_major != self.proto_major || self.host_proto_minor > self.proto_minor {
            return Err(ConfigError::ProtoVersion);
        }
        if self.reserved2 != 0 || self.reserved3 != 0 || self.reserved4 != [0; 72] || self.reserved5 != [0; 8] {
            return Err(ConfigError::Features);
        }
        let notification = Notification::from_features(self.host_features).ok_or(ConfigError::Features)?;
        let has_msix = Capabilities::from_raw(self.capabilities).contains(Capabilities::MSIX);
        if notification == Notification::Msix && !has_msix {
            return Err(ConfigError::Features);
        }
        if !(1..=self.max_queues).contains(&self.num_queues) {
            return Err(ConfigError::QueueCount);
        }
        let depth = QueueDepth::new(self.queue_depth).ok_or(ConfigError::QueueDepth)?;
        if depth.get() > self.max_queue_depth {
            return Err(ConfigError::QueueDepth);
        }
        if self.host_page_size != HOST_PAGE_SIZE {
            return Err(ConfigError::PageSize);
        }
        let desc_bytes = u64::from(self.num_queues) * QueueDesc::SIZE as u64;
        if !is_ring_address(self.queue_desc_addr) || self.queue_desc_addr.checked_add(desc_bytes).is_none() {
            return Err(ConfigError::QueueDesc);
        }
        Ok(HostConfig {
            notification,
            num_queues: self.num_queues,
            depth,
            queue_desc_addr: self.queue_desc_addr,
            cmd_timeout_ms: self.cmd_timeout_ms,
        })
    }

    /// Returns the bank that the host asks for with [`crate::regs::DB_EMERGENCY_SWITCH_BANK`].
    ///
    /// # Errors
    ///
    /// [`EmergencySwitchError::BadMagic`], then [`EmergencySwitchError::InvalidBank`].
    pub fn emergency_target(&self) -> Result<FlashBank, EmergencySwitchError> {
        if self.emergency_magic != EMERGENCY_SWITCH_MAGIC {
            return Err(EmergencySwitchError::BadMagic);
        }
        let bank = u8::try_from(self.emergency_bank).ok().and_then(FlashBank::from_raw);
        bank.ok_or(EmergencySwitchError::InvalidBank)
    }
}

impl HostConfig {
    /// Returns how to report completions.
    pub const fn notification(&self) -> Notification {
        self.notification
    }

    /// Returns the number of queue pairs.
    pub const fn num_queues(&self) -> u16 {
        self.num_queues
    }

    /// Returns the depth of the rings.
    pub const fn depth(&self) -> QueueDepth {
        self.depth
    }

    /// Returns the DMA address of the array of [`QueueDesc`].
    pub const fn queue_desc_addr(&self) -> u64 {
        self.queue_desc_addr
    }

    /// Returns the limit of the time of a command in milliseconds, 0 for no limit.
    pub const fn cmd_timeout_ms(&self) -> u32 {
        self.cmd_timeout_ms
    }

    /// Checks a queue pair. Of a queue without [`QueueDesc::ENABLE`] nothing is checked: the firmware does not use it.
    ///
    /// # Errors
    ///
    /// [`ConfigError::QueueDesc`].
    pub fn check_queue(&self, queue: &QueueDesc) -> Result<(), ConfigError> {
        if queue.flags & QueueDesc::ENABLE == 0 {
            return Ok(());
        }
        let vector_limit = if self.notification == Notification::Msix { MAX_QUEUES } else { 1 };
        let has_irq = queue.flags & QueueDesc::IRQ_ENABLE != 0;
        let depth = u64::from(self.depth.get());
        let sq_bytes = depth * Sqe::SIZE as u64;
        let cq_bytes = depth * Cqe::SIZE as u64;
        let valid = queue.flags & !(QueueDesc::ENABLE | QueueDesc::IRQ_ENABLE) == 0
            && !(has_irq && self.notification == Notification::Polling)
            && is_ring_address(queue.sq_dma_addr)
            && queue.sq_dma_addr.checked_add(sq_bytes).is_some()
            && is_ring_address(queue.cq_dma_addr)
            && queue.cq_dma_addr.checked_add(cq_bytes).is_some()
            && queue.depth == self.depth.get()
            && queue.msix_vector < vector_limit
            && queue.reserved == 0;
        if valid { Ok(()) } else { Err(ConfigError::QueueDesc) }
    }
}

impl QueueDesc {
    /// The flag of a queue that is in use.
    pub const ENABLE: u32 = 1 << 0;
    /// The flag of a queue whose completions raise an interrupt.
    pub const IRQ_ENABLE: u32 = 1 << 1;
}

fn is_ring_address(addr: u64) -> bool {
    addr != 0 && addr.is_multiple_of(RING_ALIGN)
}

#[cfg(test)]
mod tests {
    use super::{Capabilities, CfgTable, ConfigError, FwVersion, IdentifyData, Notification, QueueDesc, SIGNATURE};
    use crate::flash::{EmergencySwitchError, FlashBank};
    use crate::wire::image;

    /// A table with limits of 4 queues of 64 and a valid choice of 2 queues of 32 with MSI-X.
    fn table() -> CfgTable {
        CfgTable {
            signature: SIGNATURE,
            proto_major: 1,
            capabilities: Capabilities::DMA_64BIT.union(Capabilities::MSIX).raw(),
            max_queues: 4,
            max_queue_depth: 64,
            host_proto_major: 1,
            host_features: Notification::FEAT_MSIX,
            num_queues: 2,
            queue_depth: 32,
            queue_desc_addr: 0x1_0000_0040,
            host_page_size: 4096,
            cmd_timeout_ms: 5000,
            ..CfgTable::zeroed()
        }
    }

    fn queue() -> QueueDesc {
        QueueDesc { sq_dma_addr: 0x1000, cq_dma_addr: 0x2000, depth: 32, msix_vector: 15, flags: 3, reserved: 0 }
    }

    #[test]
    fn the_table_has_its_image() {
        let table = CfgTable {
            signature: SIGNATURE,
            proto_major: 0x0102,
            proto_minor: 0x0304,
            fw_version: 0x0506_0708,
            asic_rev: 0x090a_0b0c,
            capabilities: 0x1112_1314_1516_1718,
            max_queues: 0x2122,
            max_queue_depth: 0x2324,
            max_sgl_entries: 0x2526,
            max_phys: 0x2728,
            max_transfer_bytes: 0x292a_2b2c,
            heartbeat: 0x3132_3334,
            active_state: 0x3536_3738,
            last_error: 0x393a_3b3c,
            sas_wwn: 0x4142_4344_4546_4748,
            subsys_vendor: 0x494a,
            subsys_device: 0x4b4c,
            board_id: 0x4d4e,
            log_offset: 0x4f50_5152,
            log_size: 0x5354_5556,
            host_proto_major: 0x5152,
            host_proto_minor: 0x5354,
            host_features: 0x6162_6364_6566_6768,
            num_queues: 0x7172,
            queue_depth: 0x7374,
            queue_desc_addr: 0x8182_8384_8586_8788,
            host_page_size: 0x9192_9394,
            cmd_timeout_ms: 0x9596_9798,
            emergency_magic: 0xa1a2_a3a4,
            emergency_bank: 0xa5a6_a7a8,
            ..CfgTable::zeroed()
        };
        let raw = image(&[
            (0x00, b"PM8011H\0"),
            (0x08, &[0x02, 0x01, 0x04, 0x03, 0x08, 0x07, 0x06, 0x05]),
            (0x10, &[0x0c, 0x0b, 0x0a, 0x09]),
            (0x18, &[0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11]),
            (0x20, &[0x22, 0x21, 0x24, 0x23, 0x26, 0x25, 0x28, 0x27]),
            (0x28, &[0x2c, 0x2b, 0x2a, 0x29, 0x34, 0x33, 0x32, 0x31]),
            (0x30, &[0x38, 0x37, 0x36, 0x35, 0x3c, 0x3b, 0x3a, 0x39]),
            (0x38, &[0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41]),
            (0x40, &[0x4a, 0x49, 0x4c, 0x4b, 0x4e, 0x4d]),
            (0x48, &[0x52, 0x51, 0x50, 0x4f, 0x56, 0x55, 0x54, 0x53]),
            (0x80, &[0x52, 0x51, 0x54, 0x53]),
            (0x88, &[0x68, 0x67, 0x66, 0x65, 0x64, 0x63, 0x62, 0x61]),
            (0x90, &[0x72, 0x71, 0x74, 0x73]),
            (0x98, &[0x88, 0x87, 0x86, 0x85, 0x84, 0x83, 0x82, 0x81]),
            (0xa0, &[0x94, 0x93, 0x92, 0x91, 0x98, 0x97, 0x96, 0x95]),
            (0xf0, &[0xa4, 0xa3, 0xa2, 0xa1, 0xa8, 0xa7, 0xa6, 0xa5]),
        ]);
        assert_eq!((table.to_bytes(), CfgTable::from_bytes(&raw)), (raw, table));
    }

    #[test]
    fn a_queue_descriptor_has_its_image() {
        let queue = QueueDesc {
            sq_dma_addr: 0x0102_0304_0506_0708,
            cq_dma_addr: 0x1112_1314_1516_1718,
            depth: 0x2122,
            msix_vector: 0x2324,
            flags: 0x3132_3334,
            reserved: 0,
        };
        let raw = image(&[
            (0x00, &[0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01]),
            (0x08, &[0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11]),
            (0x10, &[0x22, 0x21, 0x24, 0x23, 0x34, 0x33, 0x32, 0x31]),
        ]);
        assert_eq!((queue.to_bytes(), QueueDesc::from_bytes(&raw)), (raw, queue));
    }

    #[test]
    fn the_identify_data_has_its_image() {
        let mut data = IdentifyData {
            proto_major: 0x0102,
            proto_minor: 0x0304,
            fw_version: 0x0506_0708,
            asic_rev: 0x090a_0b0c,
            ddr_size_mib: 0x0d0e_0f10,
            capabilities: 0x1112_1314_1516_1718,
            sas_wwn: 0x4142_4344_4546_4748,
            phy_present_mask: 0x5152_5354,
            phy_enabled_mask: 0x5556_5758,
            pci_vendor: 0x6162,
            pci_device: 0x6364,
            subsys_vendor: 0x6566,
            subsys_device: 0x6768,
            board_id: 0x696a,
            max_phys: 0x6b6c,
            ..IdentifyData::zeroed()
        };
        data.model[..5].copy_from_slice(b"P410i");
        data.fw_build[31] = b'x';
        let raw = image(&[
            (0x00, &[0x02, 0x01, 0x04, 0x03, 0x08, 0x07, 0x06, 0x05]),
            (0x08, &[0x0c, 0x0b, 0x0a, 0x09, 0x10, 0x0f, 0x0e, 0x0d]),
            (0x10, &[0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11]),
            (0x18, &[0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x42, 0x41]),
            (0x20, &[0x54, 0x53, 0x52, 0x51, 0x58, 0x57, 0x56, 0x55]),
            (0x28, &[0x62, 0x61, 0x64, 0x63, 0x66, 0x65, 0x68, 0x67]),
            (0x30, &[0x6a, 0x69, 0x6c, 0x6b]),
            (0x40, b"P410i"),
            (0x7f, b"x"),
        ]);
        assert_eq!((data.to_bytes(), IdentifyData::from_bytes(&raw)), (raw, data));
    }

    #[test]
    fn a_firmware_version_is_packed_by_its_significance() {
        let version = FwVersion { major: 1, minor: 2, patch: 0x0304 };
        assert_eq!((version.to_raw(), FwVersion::from_raw(0x0102_0304)), (0x0102_0304, version));
    }

    #[test]
    fn a_valid_choice_of_the_host_is_accepted() {
        let config = table().host_config().unwrap();
        assert_eq!((config.notification(), config.num_queues()), (Notification::Msix, 2));
        assert_eq!((config.depth().get(), config.queue_desc_addr()), (32, 0x1_0000_0040));
        assert_eq!(config.cmd_timeout_ms(), 5000);
        let limits = CfgTable { num_queues: 4, queue_depth: 64, host_features: 0, ..table() };
        assert_eq!(limits.host_config().map(|config| config.notification()), Ok(Notification::SingleVector));
    }

    #[test]
    fn a_host_with_a_lower_minor_version_is_accepted() {
        for host_proto_minor in [0, 1] {
            let table = CfgTable { proto_minor: 1, host_proto_minor, ..table() };
            assert!(table.host_config().is_ok(), "{host_proto_minor}");
        }
    }

    #[test]
    fn a_wrong_choice_of_the_host_is_refused_with_its_error() {
        for (table, error) in [
            (CfgTable { host_proto_major: 2, ..table() }, ConfigError::ProtoVersion),
            (CfgTable { host_proto_minor: 1, ..table() }, ConfigError::ProtoVersion),
            (CfgTable { host_features: 3, ..table() }, ConfigError::Features),
            (CfgTable { host_features: 4, ..table() }, ConfigError::Features),
            (CfgTable { capabilities: Capabilities::DMA_64BIT.raw(), ..table() }, ConfigError::Features),
            (CfgTable { num_queues: 0, ..table() }, ConfigError::QueueCount),
            (CfgTable { num_queues: 5, ..table() }, ConfigError::QueueCount),
            (CfgTable { queue_depth: 48, ..table() }, ConfigError::QueueDepth),
            (CfgTable { queue_depth: 128, ..table() }, ConfigError::QueueDepth),
            (CfgTable { host_page_size: 8192, ..table() }, ConfigError::PageSize),
            (CfgTable { queue_desc_addr: 0, ..table() }, ConfigError::QueueDesc),
            (CfgTable { queue_desc_addr: 0x20, ..table() }, ConfigError::QueueDesc),
            (CfgTable { queue_desc_addr: u64::MAX - 0x3f, num_queues: 3, ..table() }, ConfigError::QueueDesc),
            (CfgTable { reserved2: 1, ..table() }, ConfigError::Features),
            (CfgTable { reserved3: 1, ..table() }, ConfigError::Features),
            (CfgTable { reserved5: [0, 0, 0, 0, 0, 0, 0, 1], ..table() }, ConfigError::Features),
            (
                CfgTable {
                    reserved4: {
                        let mut r = [0; 72];
                        r[71] = 1;
                        r
                    },
                    ..table()
                },
                ConfigError::Features,
            ),
        ] {
            assert_eq!(table.host_config(), Err(error), "{table:?}");
        }
    }

    #[test]
    fn an_emergency_switch_needs_the_magic_and_a_bank() {
        for (emergency_magic, emergency_bank, expected) in [
            (0x504d_5357, 1, Ok(FlashBank::First)),
            (0x504d_5357, 2, Ok(FlashBank::Second)),
            (0, 1, Err(EmergencySwitchError::BadMagic)),
            (0x5753_4d50, 1, Err(EmergencySwitchError::BadMagic)),
            (0x504d_5357, 0, Err(EmergencySwitchError::InvalidBank)),
            (0x504d_5357, 3, Err(EmergencySwitchError::InvalidBank)),
            // The low byte alone is a bank.
            (0x504d_5357, 0x101, Err(EmergencySwitchError::InvalidBank)),
        ] {
            let table = CfgTable { emergency_magic, emergency_bank, ..CfgTable::zeroed() };
            assert_eq!(table.emergency_target(), expected, "{emergency_magic:#x} {emergency_bank:#x}");
        }
    }

    #[test]
    fn a_queue_is_checked_when_it_is_enabled() {
        let config = table().host_config().unwrap();
        assert_eq!(config.check_queue(&queue()), Ok(()));
        assert_eq!(config.check_queue(&QueueDesc { depth: 0, flags: 2, ..queue() }), Ok(()));
        for wrong in [
            QueueDesc { sq_dma_addr: 0x1020, ..queue() },
            QueueDesc { sq_dma_addr: u64::MAX - 0x3f, ..queue() },
            QueueDesc { cq_dma_addr: 0, ..queue() },
            QueueDesc { cq_dma_addr: u64::MAX - 0x3f, ..queue() },
            QueueDesc { depth: 64, ..queue() },
            QueueDesc { msix_vector: 16, ..queue() },
            QueueDesc { flags: 7, ..queue() },
            QueueDesc { reserved: 1, ..queue() },
        ] {
            assert_eq!(config.check_queue(&wrong), Err(ConfigError::QueueDesc), "{wrong:?}");
        }
    }

    #[test]
    fn a_queue_without_msix_has_vector_0_and_a_polled_one_has_no_interrupt() {
        let single = CfgTable { host_features: 0, ..table() }.host_config().unwrap();
        assert_eq!(single.check_queue(&QueueDesc { msix_vector: 0, ..queue() }), Ok(()));
        assert_eq!(single.check_queue(&QueueDesc { msix_vector: 1, ..queue() }), Err(ConfigError::QueueDesc));
        let polling = CfgTable { host_features: Notification::FEAT_POLLING, ..table() }.host_config().unwrap();
        assert_eq!(polling.check_queue(&QueueDesc { msix_vector: 0, flags: 1, ..queue() }), Ok(()));
        assert_eq!(polling.check_queue(&QueueDesc { msix_vector: 0, ..queue() }), Err(ConfigError::QueueDesc));
    }
}
