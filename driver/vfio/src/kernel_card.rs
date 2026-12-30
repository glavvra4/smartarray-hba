//! A card that belongs to the module `pm8011_hba`, through its character device: every command but those of the flash,
//! which are in `kernel_flash.rs`.

use std::fs::{File, OpenOptions};
use std::io;
use std::path::Path;

use pm8011_proto::cfg::IdentifyData;
use pm8011_proto::flash::{FlashBank, SWITCH_MAGIC};
use pm8011_proto::queue::{Opcode, StatusCode};
use pm8011_proto::sas::{PhyAction, PhyInfoTable, TargetResetAction, WCS_SIZE};

use crate::client::{
    AtaIdentity, ClientError, EchoReport, FirmwareLog, PhyId, ScsiIdentity, TARGET_LIST_BUF_SIZE, TargetHandle,
    TargetId, TargetList, WcsReport,
};
use crate::sys::{self, IocInfo};
use crate::transport::{TransportError, failed};

/// The error of the module for a firmware without the capability of the command.
const EOPNOTSUPP: i32 = 95;
/// The error of the module for a log ring without its magic.
const ENODATA: i32 = 61;
/// The most of the log the module gives at once.
const LOG_LIMIT: usize = 0x1_0000;
/// The values of `pm8011_ioc_phy_probe.protocol`.
const PROBE_SATA_IDENTIFY: u32 = 1;
const PROBE_SAS_INQUIRY: u32 = 2;

/// Low-level ioctl interface of `/dev/pm8011_hbaN`, abstracted for unit testing without hardware.
pub(crate) trait KernelCardIo {
    fn info(&self) -> io::Result<IocInfo>;
    fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)>;
    fn identify(&self) -> io::Result<((u32, u32), [u8; 256])>;
    fn echo_dma(&self, len: u32) -> io::Result<((u32, u32), u32)>;
    fn phy_info(&self) -> io::Result<((u32, u32), [u8; 512])>;
    fn phy_control(&self, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)>;
    fn probe_disk(&self, phy_id: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)>;
    fn load_wcs(&self, microcode: &[u8; WCS_SIZE]) -> io::Result<((u32, u32), u32, u32)>;
    fn emergency_switch(&self, bank: u8, magic: [u8; 3]) -> io::Result<(u32, u32)>;
    fn target_list(&self, out: &mut [u8]) -> io::Result<((u32, u32), usize)>;
    fn target_reset(&self, target_handle: u32, action: u32) -> io::Result<(u32, u32)>;
}

impl KernelCardIo for File {
    fn info(&self) -> io::Result<IocInfo> {
        sys::info_ioctl(self)
    }

    fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)> {
        sys::read_log_ioctl(self, out)
    }

    fn identify(&self) -> io::Result<((u32, u32), [u8; 256])> {
        sys::identify_ioctl(self)
    }

    fn echo_dma(&self, len: u32) -> io::Result<((u32, u32), u32)> {
        sys::echo_dma_ioctl(self, len)
    }

    fn phy_info(&self) -> io::Result<((u32, u32), [u8; 512])> {
        sys::phy_info_ioctl(self)
    }

    fn phy_control(&self, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)> {
        sys::phy_control_ioctl(self, phy_id, action, rate_mask)
    }

    fn probe_disk(&self, phy_id: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)> {
        sys::probe_disk_ioctl(self, phy_id, protocol)
    }

    fn load_wcs(&self, microcode: &[u8; WCS_SIZE]) -> io::Result<((u32, u32), u32, u32)> {
        sys::load_wcs_ioctl(self, microcode)
    }

    fn emergency_switch(&self, bank: u8, magic: [u8; 3]) -> io::Result<(u32, u32)> {
        sys::emergency_switch_ioctl(self, bank, magic)
    }

    fn target_list(&self, out: &mut [u8]) -> io::Result<((u32, u32), usize)> {
        sys::target_list_ioctl(self, out)
    }

    fn target_reset(&self, target_handle: u32, action: u32) -> io::Result<(u32, u32)> {
        sys::target_reset_ioctl(self, target_handle, action)
    }
}

/// The device of the module.
#[derive(Debug)]
pub(crate) struct KernelCard<I = File>(I);

/// Returns the function that makes the error of a request the module has not brought to a completion.
fn request_failed(opcode: Opcode) -> impl FnOnce(io::Error) -> ClientError {
    move |error| match error.raw_os_error() {
        Some(EOPNOTSUPP) => ClientError::Unsupported(opcode),
        _ if opcode == Opcode::LoadWcs && error.kind() == io::ErrorKind::ResourceBusy => ClientError::DisksAttached,
        _ => failed(format!("{opcode:?} via pm8011_hba module"))(error).into(),
    }
}

/// Checks the status and the detail of the firmware.
fn check_status(opcode: Opcode, (status, detail): (u32, u32)) -> Result<(), ClientError> {
    let status = u16::try_from(status).unwrap_or(u16::MAX);
    match StatusCode::from_raw(status) {
        Some(StatusCode::Ok) => Ok(()),
        Some(code) => Err(ClientError::Command { opcode, code, detail }),
        None => Err(ClientError::UnknownStatus { opcode, status, detail }),
    }
}

/// Returns the error of an emergency switch the module has refused.
fn switch_failed(error: io::Error) -> ClientError {
    match error.raw_os_error() {
        Some(EOPNOTSUPP) => ClientError::NoEmergencySwitch,
        _ if error.kind() == io::ErrorKind::ResourceBusy => ClientError::DisksAttached,
        _ => failed("emergency bank switch via pm8011_hba module".to_owned())(error).into(),
    }
}

impl KernelCard<File> {
    /// Opens the device of the module. Nothing is sent to the card.
    pub(crate) fn open(path: &Path) -> Result<Self, TransportError> {
        let error = failed(format!("opening {path:?}"));
        OpenOptions::new().read(true).write(true).open(path).map(Self).map_err(error)
    }
}

impl<I: KernelCardIo> KernelCard<I> {
    #[cfg(test)]
    fn with_io(io: I) -> Self {
        Self(io)
    }

    /// Returns the state of the module and the configuration table.
    pub(crate) fn info(&self) -> Result<IocInfo, TransportError> {
        self.0.info().map_err(failed("GET_INFO via pm8011_hba module".to_owned()))
    }

    /// Returns the log and whether the firmware has printed while it was copied.
    pub(crate) fn read_log(&self) -> Result<(FirmwareLog, bool), ClientError> {
        let mut text = vec![0; LOG_LIMIT];
        let (len, flags, is_overwritten) = self.0.read_log(&mut text).map_err(|error| match error.raw_os_error() {
            Some(EOPNOTSUPP | ENODATA) => ClientError::NoLog,
            _ => failed("READ_LOG via pm8011_hba module".to_owned())(error).into(),
        })?;
        Ok((FirmwareLog::from_text(&text[..len], flags), is_overwritten))
    }

    /// Runs `IDENTIFY_CONTROLLER`.
    pub(crate) fn identify(&self) -> Result<IdentifyData, ClientError> {
        let opcode = Opcode::IdentifyController;
        let (status, data) = self.0.identify().map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(IdentifyData::from_bytes(&data))
    }

    /// Runs `ECHO_DMA`; the module compares the data.
    pub(crate) fn echo_dma(&self, len: u32) -> Result<EchoReport, ClientError> {
        let opcode = Opcode::EchoDma;
        let (status, crc) = self.0.echo_dma(len).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(EchoReport { len, crc })
    }

    /// Runs `PHY_INFO`.
    pub(crate) fn phy_info(&self) -> Result<PhyInfoTable, ClientError> {
        let opcode = Opcode::PhyInfo;
        let (status, table) = self.0.phy_info().map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(PhyInfoTable::from_bytes(&table))
    }

    /// Runs `PHY_CONTROL` with the given action and optional rate mask (0 keeps current rates).
    pub(crate) fn phy_control(&self, phy: PhyId, action: PhyAction, rate_mask: u8) -> Result<(), ClientError> {
        let opcode = Opcode::PhyControl;
        let status =
            self.0.phy_control(phy.number(), action as u32, u32::from(rate_mask)).map_err(request_failed(opcode))?;
        check_status(opcode, status)
    }

    /// Asks a SATA disk who it is (by HBA PHY `0..=7` or ITCT handle `8..=255`).
    pub(crate) fn sat_identify(&self, target: TargetId) -> Result<AtaIdentity, ClientError> {
        AtaIdentity::parse(&self.probe_disk(Opcode::StpExec, target, PROBE_SATA_IDENTIFY, 512)?)
    }

    /// Asks a SAS disk who it is (by HBA PHY `0..=7` or ITCT handle `8..=255`).
    pub(crate) fn scsi_inquiry(&self, target: TargetId) -> Result<ScsiIdentity, ClientError> {
        let data = self.probe_disk(Opcode::SspExec, target, PROBE_SAS_INQUIRY, 36)?;
        data.first_chunk().map(ScsiIdentity::parse).ok_or(ClientError::ShortData { missing: 36 })
    }

    /// Returns the answer of a disk, which must have at least `needed` bytes.
    fn probe_disk(
        &self,
        opcode: Opcode,
        target: TargetId,
        protocol: u32,
        needed: u32,
    ) -> Result<[u8; 512], ClientError> {
        let (status, data, len) = self.0.probe_disk(target.number(), protocol).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        if len < needed { Err(ClientError::ShortData { missing: needed - len }) } else { Ok(data) }
    }

    /// Runs `TARGET_LIST`.
    pub(crate) fn target_list(&self) -> Result<TargetList, ClientError> {
        let opcode = Opcode::TargetList;
        let mut buf = vec![0_u8; TARGET_LIST_BUF_SIZE];
        let (status, written) = self.0.target_list(&mut buf).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        TargetList::parse(&buf[..written])
    }

    /// Runs `TARGET_RESET` on one target identified by ITCT handle (`8..=255`).
    pub(crate) fn target_reset(&self, handle: TargetHandle, action: TargetResetAction) -> Result<(), ClientError> {
        let opcode = Opcode::TargetReset;
        let status = self.0.target_reset(handle.number(), action as u32).map_err(request_failed(opcode))?;
        check_status(opcode, status)
    }

    /// Runs `LOAD_WCS`; the module then starts the disks.
    pub(crate) fn load_wcs(&self, microcode: &[u8; WCS_SIZE]) -> Result<WcsReport, ClientError> {
        let opcode = Opcode::LoadWcs;
        let (status, crc, capabilities) = self.0.load_wcs(microcode).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(WcsReport { crc, capabilities: u64::from(capabilities) })
    }

    /// Chooses the bank without the queues, which do not work afterwards. Returns `fw_state` reported by the module.
    pub(crate) fn emergency_switch_bank(&self, bank: FlashBank) -> Result<u32, ClientError> {
        match self.0.emergency_switch(bank as u8, SWITCH_MAGIC).map_err(switch_failed)? {
            (0, fw_state) => Ok(fw_state),
            (code, _) => Err(ClientError::EmergencySwitch(code)),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::io;

    use pm8011_proto::cfg::IdentifyData;
    use pm8011_proto::flash::FlashBank;
    use pm8011_proto::queue::{Opcode, StatusCode};
    use pm8011_proto::sas::{
        LinkRate, PhyAction, PhyControlCmd, PhyInfoTable, PhyProtocol, TargetEntry, TargetListHeader,
        TargetResetAction, WCS_SIZE,
    };

    use super::{KernelCard, KernelCardIo, check_status, request_failed, switch_failed};
    use crate::client::{ClientError, PhyId, TargetHandle, TargetId};
    use crate::sys::IocInfo;

    struct MockCardIo {
        log: &'static [u8],
        phy_control_call: RefCell<Option<(u32, u32, u32)>>,
        target_reset_call: RefCell<Option<(u32, u32)>>,
        probe_target_call: RefCell<Option<(u32, u32)>>,
        emergency_result: (u32, u32),
        fail_errno: Option<i32>,
    }

    impl Default for MockCardIo {
        fn default() -> Self {
            Self {
                log: b"hello\n",
                phy_control_call: RefCell::new(None),
                target_reset_call: RefCell::new(None),
                probe_target_call: RefCell::new(None),
                emergency_result: (0, 0x504d_0002),
                fail_errno: None,
            }
        }
    }

    impl MockCardIo {
        fn maybe_fail(&self) -> io::Result<()> {
            match self.fail_errno {
                Some(code) => Err(io::Error::from_raw_os_error(code)),
                None => Ok(()),
            }
        }
    }

    impl KernelCardIo for MockCardIo {
        fn info(&self) -> io::Result<IocInfo> {
            self.maybe_fail()?;
            Ok(IocInfo::zeroed_for_test())
        }

        fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)> {
            self.maybe_fail()?;
            let n = self.log.len().min(out.len());
            out[..n].copy_from_slice(&self.log[..n]);
            Ok((n, 0, false))
        }

        fn identify(&self) -> io::Result<((u32, u32), [u8; 256])> {
            self.maybe_fail()?;
            let mut id = IdentifyData::zeroed();
            id.ddr_size_mib = 256;
            Ok(((0, 0), id.to_bytes()))
        }

        fn echo_dma(&self, _len: u32) -> io::Result<((u32, u32), u32)> {
            self.maybe_fail()?;
            Ok(((0, 0), 0x1234_5678))
        }

        fn phy_info(&self) -> io::Result<((u32, u32), [u8; 512])> {
            self.maybe_fail()?;
            Ok(((0, 0), PhyInfoTable::zeroed().to_bytes()))
        }

        fn phy_control(&self, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)> {
            self.maybe_fail()?;
            *self.phy_control_call.borrow_mut() = Some((phy_id, action, rate_mask));
            Ok((0, 0))
        }

        fn probe_disk(&self, phy_id: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)> {
            self.maybe_fail()?;
            *self.probe_target_call.borrow_mut() = Some((phy_id, protocol));
            let mut data = [0_u8; 512];
            if protocol == 2 {
                data[8..16].copy_from_slice(b"HP      ");
                data[16..32].copy_from_slice(b"EG0300FARTT     ");
                data[32..36].copy_from_slice(b"HPD6");
                Ok(((0, 0), data, 36))
            } else {
                Ok(((0, 0), data, 512))
            }
        }

        fn load_wcs(&self, _microcode: &[u8; WCS_SIZE]) -> io::Result<((u32, u32), u32, u32)> {
            self.maybe_fail()?;
            Ok(((0, 0), 0x9abc_28a7, 0xfff))
        }

        fn emergency_switch(&self, _bank: u8, _magic: [u8; 3]) -> io::Result<(u32, u32)> {
            self.maybe_fail()?;
            Ok(self.emergency_result)
        }

        fn target_list(&self, out: &mut [u8]) -> io::Result<((u32, u32), usize)> {
            self.maybe_fail()?;
            let hdr = TargetListHeader { count: 1, total_targets: 1, generation: 5, flags: 0, reserved: 0 };
            let entry = TargetEntry {
                itct_handle: 11,
                protocol: PhyProtocol::SasSsp as u8,
                link_rate: LinkRate::Gen3 as u8,
                port_id: 0,
                parent_phy_mask: 0x0f,
                expander_phy_id: 7,
                flags: TargetEntry::BEHIND_EXPANDER,
                sas_addr: 0x5000_c500_1234_5678,
                parent_sas_addr: 0x5001_4380_aaaa_bbbb,
                parent_handle: 10,
                reserved: [0; 6],
            };
            out[..TargetListHeader::SIZE].copy_from_slice(&hdr.to_bytes());
            out[TargetListHeader::SIZE..TargetListHeader::SIZE + TargetEntry::SIZE].copy_from_slice(&entry.to_bytes());
            Ok(((0, 0), TargetListHeader::SIZE + TargetEntry::SIZE))
        }

        fn target_reset(&self, target_handle: u32, action: u32) -> io::Result<(u32, u32)> {
            self.maybe_fail()?;
            *self.target_reset_call.borrow_mut() = Some((target_handle, action));
            Ok((0, 0))
        }
    }

    #[test]
    fn a_status_of_the_firmware_is_told_from_an_unknown_one() {
        assert!(check_status(Opcode::EchoDma, (0, 7)).is_ok());
        let error = check_status(Opcode::EchoDma, (6, 7)).unwrap_err();
        assert!(matches!(error, ClientError::Command { code: StatusCode::DeviceError, detail: 7, .. }));
        let error = check_status(Opcode::EchoDma, (0x1_0000, 7)).unwrap_err();
        assert!(matches!(error, ClientError::UnknownStatus { status: 0xffff, .. }));
    }

    #[test]
    fn an_error_of_the_module_has_its_reason() {
        let os = io::Error::from_raw_os_error;
        assert!(matches!(request_failed(Opcode::EchoDma)(os(95)), ClientError::Unsupported(Opcode::EchoDma)));
        assert!(matches!(request_failed(Opcode::LoadWcs)(os(16)), ClientError::DisksAttached));
        assert!(matches!(request_failed(Opcode::EchoDma)(os(16)), ClientError::Transport(_)));
        assert!(matches!(switch_failed(os(95)), ClientError::NoEmergencySwitch));
        assert!(matches!(switch_failed(os(16)), ClientError::DisksAttached));
    }

    #[test]
    fn every_kernel_card_method_delegates_and_decodes() {
        let card = KernelCard::with_io(MockCardIo::default());
        assert_eq!(card.info().unwrap().state, 0);
        let (log, overwritten) = card.read_log().unwrap();
        assert_eq!((log.text.as_str(), overwritten), ("hello\n", false));
        assert_eq!(card.identify().unwrap().ddr_size_mib, 256);
        assert_eq!(card.echo_dma(4096).unwrap().crc, 0x1234_5678);
        assert_eq!(card.phy_info().unwrap().entries.len(), 8);
        let phy = PhyId::new(3).unwrap();
        card.phy_control(phy, PhyAction::Enable, PhyControlCmd::RATE_GEN3).unwrap();
        assert_eq!(
            *card.0.phy_control_call.borrow(),
            Some((3, PhyAction::Enable as u32, u32::from(PhyControlCmd::RATE_GEN3)))
        );
        assert_eq!(card.scsi_inquiry(TargetId::from(phy)).unwrap().product, "EG0300FARTT");
        assert_eq!(*card.0.probe_target_call.borrow(), Some((3, 2)));
        let handle = TargetHandle::new(11).unwrap();
        assert_eq!(card.sat_identify(TargetId::from(handle)).unwrap().sectors, 0);
        assert_eq!(*card.0.probe_target_call.borrow(), Some((11, 1)));
        let list = card.target_list().unwrap();
        assert_eq!((list.header.generation, list.entries.len(), list.entries[0].itct_handle), (5, 1, 11));
        card.target_reset(handle, TargetResetAction::HardReset).unwrap();
        assert_eq!(*card.0.target_reset_call.borrow(), Some((11, TargetResetAction::HardReset as u32)));
        assert_eq!(card.load_wcs(&[0; WCS_SIZE]).unwrap().crc, 0x9abc_28a7);
        assert_eq!(card.emergency_switch_bank(FlashBank::First).unwrap(), 0x504d_0002);
    }

    #[test]
    fn kernel_card_maps_errors_from_the_module() {
        let card = KernelCard::with_io(MockCardIo { fail_errno: Some(95), ..MockCardIo::default() });
        assert!(matches!(card.read_log(), Err(ClientError::NoLog)));
        assert!(matches!(card.echo_dma(64), Err(ClientError::Unsupported(Opcode::EchoDma))));
        assert!(matches!(card.target_list(), Err(ClientError::Unsupported(Opcode::TargetList))));
        assert!(matches!(
            card.target_reset(TargetHandle::new(8).unwrap(), TargetResetAction::LinkReset),
            Err(ClientError::Unsupported(Opcode::TargetReset))
        ));
        assert!(matches!(card.emergency_switch_bank(FlashBank::First), Err(ClientError::NoEmergencySwitch)));

        let card = KernelCard::with_io(MockCardIo { emergency_result: (0x22, 0x504d_0002), ..MockCardIo::default() });
        assert!(matches!(card.emergency_switch_bank(FlashBank::First), Err(ClientError::EmergencySwitch(0x22))));
    }
}
