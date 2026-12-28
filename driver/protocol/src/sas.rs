//! The commands of the disks: the PHYs, ATA over STP, SCSI over SSP and requests over SMP.
//!
//! The parameters of a command lie in [`crate::queue::Sqe::cmd`]. What the device answered is packed into
//! [`crate::queue::Cqe::detail`], and its FIS or sense data goes to the second buffer of the command. A structure from
//! the other side may hold any bytes: `is_valid` tells whether the firmware accepts the parameters.

use crate::wire::{Wire, wire_enum, wire_struct};

/// The number of PHYs of the chip and of entries in [`PhyInfoTable`].
pub const MAX_PHYS: usize = 8;
/// [`PhyInfoEntry::itct_handle`] of a PHY without a device.
pub const NO_HANDLE: u16 = 0xffff;
/// The size of a Register FIS in either direction.
pub const FIS_SIZE: usize = 20;
/// The first byte of a Register H2D FIS.
pub const FIS_REG_H2D: u8 = 0x27;
/// The first byte of a Register D2H FIS.
pub const FIS_REG_D2H: u8 = 0x34;
/// The number of tags of NCQ.
pub const MAX_NCQ_TAGS: u8 = 32;
/// The highest length of a CDB in [`SspExecCmd`].
pub const MAX_CDB_SIZE: u8 = 16;
/// The highest length of the sense data of `SSP_EXEC`.
pub const MAX_SENSE_SIZE: u16 = 256;
/// The size of the microcode of the SAS block, the data of `LOAD_WCS`.
pub const WCS_SIZE: usize = 2048;

wire_enum! {
    /// Why `LOAD_WCS` refuses the microcode, [`crate::queue::Cqe::detail`] of its `INVALID_PARAM`.
    pub enum WcsRefusal {
        /// The chip has no revision the microcode is known for.
        Revision = 1,
        /// The length is not [`WCS_SIZE`].
        Length = 2,
        /// Every word is the same: it is a filler, not a microcode.
        Empty = 3,
    }
}

wire_enum! {
    /// The state of a PHY in [`PhyInfoEntry::link_state`].
    pub enum LinkState {
        /// The PHY is switched off.
        Disabled = 0,
        /// The PHY works and has no link.
        Down = 1,
        /// The link is ready.
        Up = 2,
    }
}

wire_enum! {
    /// The rate of a link in [`PhyInfoEntry::link_rate`], by the codes of SAS.
    pub enum LinkRate {
        /// There is no link.
        Unknown = 0,
        /// 1.5 Gbit/s.
        Gen1 = 8,
        /// 3 Gbit/s.
        Gen2 = 9,
        /// 6 Gbit/s.
        Gen3 = 0x0a,
    }
}

wire_enum! {
    /// What is attached to a PHY, [`PhyInfoEntry::protocol`].
    pub enum PhyProtocol {
        /// Nothing.
        None = 0,
        /// A SATA device: `STP_EXEC`.
        Sata = 1,
        /// A SAS device: `SSP_EXEC`.
        SasSsp = 2,
        /// An expander: `SMP_EXEC`.
        SasExpander = 3,
    }
}

wire_struct! {
    /// The state of a PHY and of the device on it.
    #[repr(C)]
    pub struct PhyInfoEntry [64] {
        /// The number of the PHY, equal to the index of the entry.
        0x00 => phy_id: u8,
        /// The value of [`LinkState`].
        0x01 => link_state: u8,
        /// The value of [`LinkRate`].
        0x02 => link_rate: u8,
        /// The value of [`PhyProtocol`].
        0x03 => protocol: u8,
        /// [`PhyInfoEntry::PRESENT`], [`PhyInfoEntry::ENABLED`] and [`PhyInfoEntry::NCQ_CAPABLE`].
        0x04 => flags: u16,
        /// The number of the device in the controller, [`NO_HANDLE`] without a device. Another device has another one.
        0x06 => itct_handle: u16,
        /// The SAS address of the device, 0 for SATA.
        0x08 => attached_sas_addr: u64,
        /// How many invalid dwords the PHY has received.
        0x10 => invalid_dword_count: u32,
        /// How many errors of the running disparity the PHY has seen.
        0x14 => running_disparity_count: u32,
        /// How often the PHY has lost the synchronization of dwords.
        0x18 => loss_of_sync_count: u32,
        /// How many resets of the PHY have failed.
        0x1c => phy_reset_failed_count: u32,
        /// The first D2H FIS of a SATA device, zeros for SAS.
        0x20 => sata_sig_fis: [u8; 20],
        /// Reserved, 0.
        0x34 => reserved: [u8; 12],
    }
}

impl PhyInfoEntry {
    /// The flag of a PHY that is wired on the board.
    pub const PRESENT: u16 = 1 << 0;
    /// The flag of a PHY that is switched on.
    pub const ENABLED: u16 = 1 << 1;
    /// The flag of a SATA device that the controller can send queued commands to.
    pub const NCQ_CAPABLE: u16 = 1 << 2;
}

impl Wire for [PhyInfoEntry; MAX_PHYS] {
    fn put(&self, out: &mut [u8]) {
        for (index, entry) in self.iter().enumerate() {
            out[index * PhyInfoEntry::SIZE..][..PhyInfoEntry::SIZE].copy_from_slice(&entry.to_bytes());
        }
    }

    fn get(raw: &[u8]) -> Self {
        core::array::from_fn(|index| {
            let mut entry = [0; PhyInfoEntry::SIZE];
            entry.copy_from_slice(&raw[index * PhyInfoEntry::SIZE..][..PhyInfoEntry::SIZE]);
            PhyInfoEntry::from_bytes(&entry)
        })
    }
}

wire_struct! {
    /// The data of `PHY_INFO`.
    #[repr(C)]
    pub struct PhyInfoTable [512] {
        /// The PHYs by their numbers.
        0x00 => entries: [PhyInfoEntry; MAX_PHYS],
    }
}

wire_enum! {
    /// What `PHY_CONTROL` does, by the codes of the PM8011 (`re/registers/pm8011-sas-phy.md`, section 5.10).
    pub enum PhyAction {
        /// Restarts the link.
        LinkReset = 1,
        /// Resets the device: HARD_RESET for SAS, COMRESET for SATA.
        HardReset = 2,
        /// Switches the PHY off.
        Disable = 3,
        /// Switches the PHY on.
        Enable = 0x12,
        /// Zeroes the error counters.
        ClearCounters = 0x20,
    }
}

wire_struct! {
    /// The parameters of `PHY_CONTROL` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct PhyControlCmd [32] {
        /// The value of [`PhyAction`].
        0x00 => action: u8,
        /// The rates the PHY may negotiate: the bits `RATE_*`, 0 to keep the present ones.
        0x01 => rate_mask: u8,
        /// Reserved, 0.
        0x02 => reserved: [u8; 30],
    }
}

impl PhyControlCmd {
    /// The bit of 1.5 Gbit/s in [`PhyControlCmd::rate_mask`].
    pub const RATE_GEN1: u8 = 1 << 0;
    /// The bit of 3 Gbit/s.
    pub const RATE_GEN2: u8 = 1 << 1;
    /// The bit of 6 Gbit/s.
    pub const RATE_GEN3: u8 = 1 << 2;

    /// Returns whether every field has a value of the protocol.
    pub fn is_valid(&self) -> bool {
        PhyAction::from_raw(self.action).is_some()
            && self.rate_mask & !(Self::RATE_GEN1 | Self::RATE_GEN2 | Self::RATE_GEN3) == 0
            && self.reserved == [0; 30]
    }
}

wire_enum! {
    /// How the controller sends a FIS, by the codes of the PM8011 (`re/registers/pm8011-sas-phy.md`, section 7.5).
    pub enum StpProtocol {
        /// Sets SRST: the FIS has no bit C, Control is 4.
        SrstAssert = 1,
        /// Clears SRST: the FIS has no bit C, Control is 0.
        SrstDeassert = 2,
        /// A command without data.
        NonData = 4,
        /// A command with PIO data.
        Pio = 5,
        /// A command with DMA data.
        Dma = 6,
        /// A command queued by the device.
        Ncq = 7,
        /// DEVICE RESET.
        DeviceReset = 8,
    }
}

wire_struct! {
    /// The parameters of `STP_EXEC` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct StpExecCmd [32] {
        /// The Register H2D FIS.
        0x00 => fis: [u8; 20],
        /// The value of [`StpProtocol`].
        0x14 => protocol: u8,
        /// The tag of a queued command, otherwise 0.
        0x15 => ncq_tag: u8,
        /// The length of the second buffer for the answer of the device: 0 or at least [`FIS_SIZE`].
        0x16 => aux_len: u16,
        /// [`StpExecCmd::RETURN_D2H_ALWAYS`] and [`StpExecCmd::READ_LOG_EXT_RECOVERY`].
        0x18 => stp_flags: u32,
        /// Reserved, 0.
        0x1c => reserved: [u8; 4],
    }
}

impl StpExecCmd {
    /// The flag that asks for the D2H FIS of a command that succeeded as well.
    pub const RETURN_D2H_ALWAYS: u32 = 1 << 0;
    /// The flag that lets the firmware read the log of NCQ errors and bring the device back to work.
    pub const READ_LOG_EXT_RECOVERY: u32 = 1 << 1;

    /// Returns whether every field has a value of the protocol. The device takes the tag of a queued command from the
    /// bits 7:3 of the sector count, so the FIS must have the tag of [`StpExecCmd::ncq_tag`] there.
    pub fn is_valid(&self) -> bool {
        let Some(protocol) = StpProtocol::from_raw(self.protocol) else {
            return false;
        };
        let has_tag = if protocol == StpProtocol::Ncq {
            self.ncq_tag < MAX_NCQ_TAGS && self.fis[12] >> 3 == self.ncq_tag
        } else {
            self.ncq_tag == 0
        };
        let has_buffer = usize::from(self.aux_len) >= FIS_SIZE;
        self.fis[0] == FIS_REG_H2D
            && has_tag
            && (has_buffer || (self.aux_len == 0 && self.stp_flags & Self::RETURN_D2H_ALWAYS == 0))
            && self.stp_flags & !(Self::RETURN_D2H_ALWAYS | Self::READ_LOG_EXT_RECOVERY) == 0
            && self.reserved == [0; 4]
    }
}

/// The answer of a SATA device, [`crate::queue::Cqe::detail`] of `STP_EXEC`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StpDetail {
    /// The status register.
    pub status: u8,
    /// The error register.
    pub error: u8,
    /// The number of bytes of the D2H FIS in the second buffer: 0 or [`FIS_SIZE`].
    pub fis_len: u8,
}

impl StpDetail {
    /// Returns the value of the field.
    pub const fn to_raw(self) -> u32 {
        u32::from_le_bytes([self.status, self.error, self.fis_len, 0])
    }

    /// Returns the answer of the value.
    pub const fn from_raw(raw: u32) -> Self {
        let [status, error, fis_len, _] = raw.to_le_bytes();
        Self { status, error, fis_len }
    }
}

wire_enum! {
    /// The attribute of a SCSI task in [`SspExecCmd::task_attr`].
    pub enum TaskAttribute {
        /// SIMPLE.
        Simple = 0,
        /// HEAD OF QUEUE.
        HeadOfQueue = 1,
        /// ORDERED.
        Ordered = 2,
        /// ACA.
        Aca = 4,
    }
}

wire_struct! {
    /// The parameters of `SSP_EXEC` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct SspExecCmd [32] {
        /// The logical unit, in the format of SAM.
        0x00 => lun: [u8; 8],
        /// The CDB, padded with zeros.
        0x08 => cdb: [u8; 16],
        /// The value of [`TaskAttribute`].
        0x18 => task_attr: u8,
        /// The priority of the task, 0 to 15.
        0x19 => task_prio: u8,
        /// The length of the second buffer for the sense data, up to [`MAX_SENSE_SIZE`].
        0x1a => aux_len: u16,
        /// The length of the CDB, 1 to [`MAX_CDB_SIZE`].
        0x1c => cdb_len: u8,
        /// Reserved, 0.
        0x1d => reserved: [u8; 3],
    }
}

impl SspExecCmd {
    /// Returns whether every field has a value of the protocol.
    pub fn is_valid(&self) -> bool {
        (1..=MAX_CDB_SIZE).contains(&self.cdb_len)
            && self.cdb[usize::from(self.cdb_len)..].iter().all(|byte| *byte == 0)
            && TaskAttribute::from_raw(self.task_attr).is_some()
            && self.task_prio <= 15
            && self.aux_len <= MAX_SENSE_SIZE
            && self.reserved == [0; 3]
    }
}

wire_enum! {
    /// What a response of a SAS device carries, [`SspDetail::data_present`].
    pub enum DataPresent {
        /// Only the status.
        None = 0,
        /// The response code of a task management function.
        Response = 1,
        /// Sense data.
        Sense = 2,
    }
}

/// The answer of a SAS device, [`crate::queue::Cqe::detail`] of `SSP_EXEC`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SspDetail {
    /// The SCSI status of SAM-4.
    pub status: u8,
    /// The number of bytes of sense data in the second buffer. The firmware writes no more than the byte can hold.
    pub sense_len: u8,
    /// The value of [`DataPresent`].
    pub data_present: u8,
}

impl SspDetail {
    /// Returns the value of the field.
    pub const fn to_raw(self) -> u32 {
        u32::from_le_bytes([self.status, self.sense_len, self.data_present, 0])
    }

    /// Returns the answer of the value.
    pub const fn from_raw(raw: u32) -> Self {
        let [status, sense_len, data_present, _] = raw.to_le_bytes();
        Self { status, sense_len, data_present }
    }
}

wire_enum! {
    /// A task management function in [`SspTmfCmd::function`].
    pub enum TmfFunction {
        /// ABORT TASK.
        AbortTask = 0x01,
        /// ABORT TASK SET.
        AbortTaskSet = 0x02,
        /// CLEAR TASK SET.
        ClearTaskSet = 0x04,
        /// LOGICAL UNIT RESET.
        LogicalUnitReset = 0x08,
        /// I_T NEXUS RESET.
        ItNexusReset = 0x10,
        /// QUERY TASK.
        QueryTask = 0x80,
    }
}

impl TmfFunction {
    /// Returns whether the function is about one command, named by [`SspTmfCmd::managed_tag`].
    pub const fn has_managed_tag(self) -> bool {
        match self {
            Self::AbortTask | Self::QueryTask => true,
            Self::AbortTaskSet | Self::ClearTaskSet | Self::LogicalUnitReset | Self::ItNexusReset => false,
        }
    }
}

wire_struct! {
    /// The parameters of `SSP_TMF` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct SspTmfCmd [32] {
        /// The logical unit, in the format of SAM.
        0x00 => lun: [u8; 8],
        /// The value of [`TmfFunction`].
        0x08 => function: u8,
        /// Reserved, 0.
        0x09 => reserved0: [u8; 3],
        /// The tag of the managed command in the queue of this one, 0 for a function that manages none.
        0x0c => managed_tag: u32,
        /// Reserved, 0.
        0x10 => reserved1: [u8; 16],
    }
}

impl SspTmfCmd {
    /// Returns whether every field has a value of the protocol.
    pub fn is_valid(&self) -> bool {
        let Some(function) = TmfFunction::from_raw(self.function) else {
            return false;
        };
        (function.has_managed_tag() || self.managed_tag == 0) && self.reserved0 == [0; 3] && self.reserved1 == [0; 16]
    }
}

wire_enum! {
    /// The response code of a SAS device to `SSP_TMF`, the low byte of [`crate::queue::Cqe::detail`].
    pub enum TmfResponse {
        /// TASK MANAGEMENT FUNCTION COMPLETE.
        Complete = 0x00,
        /// INVALID FRAME.
        InvalidFrame = 0x02,
        /// TASK MANAGEMENT FUNCTION NOT SUPPORTED.
        NotSupported = 0x04,
        /// TASK MANAGEMENT FUNCTION FAILED.
        Failed = 0x05,
        /// TASK MANAGEMENT FUNCTION SUCCEEDED.
        Succeeded = 0x08,
        /// INCORRECT LOGICAL UNIT NUMBER.
        IncorrectLun = 0x09,
    }
}

wire_struct! {
    /// The parameters of `SMP_EXEC` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct SmpExecCmd [32] {
        /// The length of the second buffer for the response.
        0x00 => resp_len: u32,
        /// Reserved, 0.
        0x04 => reserved: [u8; 28],
    }
}

impl SmpExecCmd {
    /// Returns whether every field has a value of the protocol.
    pub fn is_valid(&self) -> bool {
        self.resp_len != 0 && self.reserved == [0; 28]
    }
}

#[cfg(test)]
mod tests {
    use super::{
        DataPresent, FIS_REG_H2D, LinkRate, LinkState, PhyAction, PhyControlCmd, PhyInfoEntry, PhyInfoTable,
        PhyProtocol, SmpExecCmd, SspDetail, SspExecCmd, SspTmfCmd, StpDetail, StpExecCmd, StpProtocol, TaskAttribute,
        TmfFunction, TmfResponse, WcsRefusal,
    };
    use crate::wire::image;

    fn read_fpdma() -> StpExecCmd {
        let mut fis = [0; 20];
        (fis[0], fis[12]) = (FIS_REG_H2D, 31 << 3);
        StpExecCmd { fis, protocol: StpProtocol::Ncq as u8, ncq_tag: 31, aux_len: 20, stp_flags: 3, reserved: [0; 4] }
    }

    fn inquiry() -> SspExecCmd {
        SspExecCmd { cdb_len: 6, task_prio: 15, aux_len: 256, ..SspExecCmd::zeroed() }
    }

    // The images are the same as in driver/linux/tests/test_proto_abi.c.
    #[test]
    fn a_phy_has_its_image() {
        let mut entry = PhyInfoEntry {
            phy_id: 3,
            link_state: LinkState::Up as u8,
            link_rate: LinkRate::Gen3 as u8,
            protocol: PhyProtocol::Sata as u8,
            flags: 0x0102,
            itct_handle: 0x0304,
            attached_sas_addr: 0x1112_1314_1516_1718,
            invalid_dword_count: 0x2122_2324,
            running_disparity_count: 0x2526_2728,
            loss_of_sync_count: 0x292a_2b2c,
            phy_reset_failed_count: 0x2d2e_2f30,
            ..PhyInfoEntry::zeroed()
        };
        entry.sata_sig_fis[0] = 0x34;
        entry.sata_sig_fis[19] = 0x5a;
        let raw = image(&[
            (0x00, &[0x03, 0x02, 0x0a, 0x01, 0x02, 0x01, 0x04, 0x03]),
            (0x08, &[0x18, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11]),
            (0x10, &[0x24, 0x23, 0x22, 0x21, 0x28, 0x27, 0x26, 0x25]),
            (0x18, &[0x2c, 0x2b, 0x2a, 0x29, 0x30, 0x2f, 0x2e, 0x2d]),
            (0x20, &[0x34]),
            (0x33, &[0x5a]),
        ]);
        assert_eq!((entry.to_bytes(), PhyInfoEntry::from_bytes(&raw)), (raw, entry));
    }

    #[test]
    fn the_table_of_the_phys_has_its_image() {
        let mut table = PhyInfoTable::zeroed();
        table.entries[1].phy_id = 1;
        table.entries[7].phy_id = 7;
        table.entries[7].itct_handle = 0xffff;
        let raw = image(&[(0x040, &[0x01]), (0x1c0, &[0x07]), (0x1c6, &[0xff, 0xff])]);
        assert_eq!((table.to_bytes(), PhyInfoTable::from_bytes(&raw)), (raw, table));
    }

    #[test]
    fn the_phy_control_parameters_have_their_image() {
        let cmd = PhyControlCmd { action: PhyAction::Enable as u8, rate_mask: 0x05, reserved: [0; 30] };
        let raw = image(&[(0x00, &[0x12, 0x05])]);
        assert_eq!((cmd.to_bytes(), PhyControlCmd::from_bytes(&raw)), (raw, cmd));
    }

    #[test]
    fn the_stp_parameters_have_their_image() {
        let mut cmd = StpExecCmd { aux_len: 0x0102, stp_flags: 0x0304_0506, ..read_fpdma() };
        cmd.fis[1..3].copy_from_slice(&[0x80, 0x60]);
        (cmd.fis[12], cmd.fis[19]) = (0, 0x5a);
        let raw = image(&[
            (0x00, &[0x27, 0x80, 0x60]),
            (0x13, &[0x5a, 0x07, 0x1f, 0x02, 0x01]),
            (0x18, &[0x06, 0x05, 0x04, 0x03]),
        ]);
        assert_eq!((cmd.to_bytes(), StpExecCmd::from_bytes(&raw)), (raw, cmd));
    }

    #[test]
    fn the_ssp_parameters_have_their_image() {
        let mut cmd = SspExecCmd {
            task_attr: TaskAttribute::Aca as u8,
            task_prio: 0x0f,
            aux_len: 0x0102,
            cdb_len: 16,
            ..SspExecCmd::zeroed()
        };
        (cmd.lun[0], cmd.lun[7]) = (0x01, 0x08);
        (cmd.cdb[0], cmd.cdb[15]) = (0x28, 0x5a);
        let raw = image(&[(0x00, &[0x01]), (0x07, &[0x08, 0x28]), (0x17, &[0x5a, 0x04, 0x0f, 0x02, 0x01, 0x10])]);
        assert_eq!((cmd.to_bytes(), SspExecCmd::from_bytes(&raw)), (raw, cmd));
    }

    #[test]
    fn the_task_management_parameters_have_their_image() {
        let mut cmd = SspTmfCmd { managed_tag: 0x0102_0304, ..SspTmfCmd::zeroed() };
        cmd.function = TmfFunction::QueryTask as u8;
        (cmd.lun[0], cmd.lun[7]) = (0x01, 0x08);
        let raw = image(&[(0x00, &[0x01]), (0x07, &[0x08, 0x80]), (0x0c, &[0x04, 0x03, 0x02, 0x01])]);
        assert_eq!((cmd.to_bytes(), SspTmfCmd::from_bytes(&raw)), (raw, cmd));
    }

    #[test]
    fn the_smp_parameters_have_their_image() {
        let cmd = SmpExecCmd { resp_len: 0x0102_0304, reserved: [0; 28] };
        let raw = image(&[(0x00, &[0x04, 0x03, 0x02, 0x01])]);
        assert_eq!((cmd.to_bytes(), SmpExecCmd::from_bytes(&raw)), (raw, cmd));
    }

    #[test]
    fn the_answer_of_a_device_is_packed_from_the_low_byte() {
        let stp = StpDetail { status: 0x51, error: 0x40, fis_len: 20 };
        assert_eq!((stp.to_raw(), StpDetail::from_raw(0xff14_4051)), (0x0014_4051, stp));
        let ssp = SspDetail { status: 0x02, sense_len: 18, data_present: DataPresent::Sense as u8 };
        assert_eq!((ssp.to_raw(), SspDetail::from_raw(0xff02_1202)), (0x0002_1202, ssp));
    }

    #[test]
    fn each_code_of_a_byte_is_known_and_no_other() {
        fn known(is_known: impl Fn(u8) -> bool) -> impl Iterator<Item = u8> {
            (0..=u8::MAX).filter(move |raw| is_known(*raw))
        }
        assert!(known(|raw| LinkState::from_raw(raw).is_some()).eq([0, 1, 2]));
        assert!(known(|raw| LinkRate::from_raw(raw).is_some()).eq([0, 8, 9, 10]));
        assert!(known(|raw| PhyProtocol::from_raw(raw).is_some()).eq([0, 1, 2, 3]));
        assert!(known(|raw| PhyAction::from_raw(raw).is_some()).eq([1, 2, 3, 0x12, 0x20]));
        assert!(known(|raw| StpProtocol::from_raw(raw).is_some()).eq([1, 2, 4, 5, 6, 7, 8]));
        assert!(known(|raw| TaskAttribute::from_raw(raw).is_some()).eq([0, 1, 2, 4]));
        assert!(known(|raw| DataPresent::from_raw(raw).is_some()).eq([0, 1, 2]));
        assert!(known(|raw| TmfFunction::from_raw(raw).is_some()).eq([1, 2, 4, 8, 0x10, 0x80]));
        assert!(known(|raw| TmfResponse::from_raw(raw).is_some()).eq([0, 2, 4, 5, 8, 9]));
        assert!(known(|raw| WcsRefusal::from_raw(raw).is_some()).eq([1, 2, 3]));
    }

    #[test]
    fn phy_control_accepts_a_known_action_and_known_rates() {
        let reset = PhyControlCmd { action: PhyAction::HardReset as u8, rate_mask: 7, reserved: [0; 30] };
        assert!(reset.is_valid());
        for wrong in [
            PhyControlCmd { action: 0, ..reset.clone() },
            PhyControlCmd { rate_mask: 8, ..reset.clone() },
            PhyControlCmd { reserved: [1; 30], ..reset },
        ] {
            assert!(!wrong.is_valid(), "{wrong:?}");
        }
    }

    #[test]
    fn stp_exec_accepts_a_tag_of_a_queued_command_only() {
        let non_data = StpExecCmd { protocol: StpProtocol::NonData as u8, ncq_tag: 0, ..read_fpdma() };
        let without_answer = StpExecCmd { aux_len: 0, stp_flags: StpExecCmd::READ_LOG_EXT_RECOVERY, ..read_fpdma() };
        for right in [read_fpdma(), non_data.clone(), without_answer.clone()] {
            assert!(right.is_valid(), "{right:?}");
        }
        for wrong in [
            StpExecCmd { ncq_tag: 32, ..read_fpdma() },
            // The device would answer with the tag 31 of the FIS.
            StpExecCmd { ncq_tag: 30, ..read_fpdma() },
            StpExecCmd { ncq_tag: 1, ..non_data },
            StpExecCmd { protocol: 3, ..read_fpdma() },
            StpExecCmd { aux_len: 19, stp_flags: 0, ..read_fpdma() },
            StpExecCmd { stp_flags: StpExecCmd::RETURN_D2H_ALWAYS, ..without_answer },
            StpExecCmd { stp_flags: 4, ..read_fpdma() },
            StpExecCmd { reserved: [0, 0, 0, 1], ..read_fpdma() },
            StpExecCmd { fis: [0; 20], ..read_fpdma() },
        ] {
            assert!(!wrong.is_valid(), "{wrong:?}");
        }
    }

    #[test]
    fn ssp_exec_accepts_a_cdb_that_ends_where_its_length_says() {
        let mut long_cdb = inquiry();
        long_cdb.cdb[6] = 1;
        assert!(inquiry().is_valid());
        assert!(SspExecCmd { cdb_len: 16, ..long_cdb.clone() }.is_valid());
        for wrong in [
            long_cdb,
            SspExecCmd { cdb_len: 0, ..inquiry() },
            SspExecCmd { cdb_len: 17, ..inquiry() },
            SspExecCmd { task_attr: 3, ..inquiry() },
            SspExecCmd { task_prio: 16, ..inquiry() },
            SspExecCmd { aux_len: 257, ..inquiry() },
            SspExecCmd { reserved: [0, 0, 1], ..inquiry() },
        ] {
            assert!(!wrong.is_valid(), "{wrong:?}");
        }
    }

    #[test]
    fn a_task_management_function_has_a_managed_tag_when_it_needs_one() {
        let abort = SspTmfCmd { function: TmfFunction::AbortTask as u8, managed_tag: 7, ..SspTmfCmd::zeroed() };
        let reset = SspTmfCmd { function: TmfFunction::LogicalUnitReset as u8, managed_tag: 0, ..abort.clone() };
        assert!(abort.is_valid() && reset.is_valid());
        for wrong in [
            SspTmfCmd { managed_tag: 7, ..reset },
            SspTmfCmd { function: 3, ..abort.clone() },
            SspTmfCmd { reserved0: [1; 3], ..abort.clone() },
            SspTmfCmd { reserved1: [1; 16], ..abort },
        ] {
            assert!(!wrong.is_valid(), "{wrong:?}");
        }
    }

    #[test]
    fn smp_exec_needs_room_for_the_response() {
        assert!(SmpExecCmd { resp_len: 8, reserved: [0; 28] }.is_valid());
        assert!(!SmpExecCmd { resp_len: 0, reserved: [0; 28] }.is_valid());
        assert!(!SmpExecCmd { resp_len: 8, reserved: [1; 28] }.is_valid());
    }
}
