//! A card that belongs to the module `pm8011_hba`, through its character device `/dev/pm8011_hba<N>`.
//!
//! The kernel makes the commands and the buffers of the DMA itself, so neither `vfio-pci` nor its reset of the bus is
//! needed. The rules of the flash are those of every [`FlashBackend`]; here are only its commands.

use std::fs::{File, OpenOptions};
use std::io;
use std::path::Path;

use pm8011_proto::cfg::{Capabilities, CfgTable, IdentifyData};
use pm8011_proto::flash::{FlashBank, FlashInfoData, SECTOR_SIZE, SWITCH_MAGIC};
use pm8011_proto::queue::{Opcode, StatusCode};
use pm8011_proto::sas::{PhyAction, PhyInfoTable, SspDetail, TargetResetAction, WCS_SIZE};

use crate::bmic::EmbeddedPolicy;
use crate::client::{
    AtaIdentity, CardBackend, ClientError, EchoReport, FirmwareLog, FlashBackend, FlashBoardIdentity, PhyId,
    ScsiIdentity, TARGET_LIST_BUF_SIZE, TargetHandle, TargetId, TargetList, WcsReport, ata_error, decode_flash_status,
    echo_crc,
};
use crate::sys::{self, EchoAnswer, IocInfo};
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

/// The requests to the module, abstracted for the tests without a card. A pair in a result is the status and the detail
/// of the firmware.
pub(crate) trait KernelIo {
    fn info(&self) -> io::Result<IocInfo>;
    fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)>;
    fn identify(&self) -> io::Result<((u32, u32), [u8; 256])>;
    fn echo_dma(&self, len: u32) -> io::Result<EchoAnswer>;
    fn phy_info(&self) -> io::Result<((u32, u32), [u8; 512])>;
    fn phy_control(&self, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)>;
    fn probe_disk(&self, phy_id: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)>;
    fn load_wcs(&self, microcode: &[u8; WCS_SIZE]) -> io::Result<((u32, u32), u32, u32)>;
    fn emergency_switch(&self, bank: u8, magic: [u8; 3]) -> io::Result<(u32, u32)>;
    fn target_list(&self, out: &mut [u8]) -> io::Result<((u32, u32), usize)>;
    fn target_reset(&self, target_handle: u32, action: u32) -> io::Result<(u32, u32)>;
    fn flash_info(&self) -> io::Result<(u32, u32, [u8; FlashInfoData::SIZE])>;
    fn flash_read(&self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)>;
    fn flash_write_sector(&self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> io::Result<(u32, u32)>;
    fn flash_switch_bank(&self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)>;
}

impl KernelIo for File {
    fn info(&self) -> io::Result<IocInfo> {
        sys::info_ioctl(self)
    }

    fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)> {
        sys::read_log_ioctl(self, out)
    }

    fn identify(&self) -> io::Result<((u32, u32), [u8; 256])> {
        sys::identify_ioctl(self)
    }

    fn echo_dma(&self, len: u32) -> io::Result<EchoAnswer> {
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

    fn flash_info(&self) -> io::Result<(u32, u32, [u8; FlashInfoData::SIZE])> {
        sys::flash_info_ioctl(self)
    }

    fn flash_read(&self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)> {
        sys::flash_read_ioctl(self, offset, out)
    }

    fn flash_write_sector(&self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> io::Result<(u32, u32)> {
        sys::flash_write_sector_ioctl(self, offset, data)
    }

    fn flash_switch_bank(&self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)> {
        sys::flash_switch_bank_ioctl(self, target_bank, magic)
    }
}

/// The device of the module.
#[derive(Debug)]
pub(crate) struct KernelDevice<I = File>(I);

/// Returns the function that makes the error of a request the module has not brought to a completion.
fn request_failed(opcode: Opcode) -> impl FnOnce(io::Error) -> ClientError {
    move |error| match error.raw_os_error() {
        Some(EOPNOTSUPP) => ClientError::Unsupported(opcode),
        _ if opcode == Opcode::LoadWcs && error.kind() == io::ErrorKind::ResourceBusy => ClientError::DisksAttached,
        _ => failed(format!("{opcode:?} via pm8011_hba module"))(error).into(),
    }
}

/// Returns the error of an emergency switch the module has refused.
fn switch_failed(error: io::Error) -> ClientError {
    match error.raw_os_error() {
        Some(EOPNOTSUPP) => ClientError::NoEmergencySwitch,
        _ if error.kind() == io::ErrorKind::ResourceBusy => ClientError::DisksAttached,
        _ => failed("emergency bank switch via pm8011_hba module")(error).into(),
    }
}

/// Returns the status as the protocol has it. One that does not fit its 16 bits is unknown as well.
fn wire_status(status: u32) -> u16 {
    u16::try_from(status).unwrap_or(u16::MAX)
}

/// Checks the status and the detail of the firmware.
fn check_status(opcode: Opcode, (status, detail): (u32, u32)) -> Result<(), ClientError> {
    let status = wire_status(status);
    match StatusCode::from_raw(status) {
        Some(StatusCode::Ok) => Ok(()),
        Some(code) => Err(ClientError::Command { opcode, code, detail }),
        None => Err(ClientError::UnknownStatus { opcode, status, detail }),
    }
}

/// [`check_status`] for a command of the flash, which names the failure of the chip.
fn check_flash_status(opcode: Opcode, (status, detail): (u32, u32)) -> Result<(), ClientError> {
    decode_flash_status(opcode, wire_status(status), detail)
}

impl KernelDevice {
    /// Opens the device of the module. Nothing is sent to the card.
    ///
    /// # Errors
    ///
    /// [`TransportError`] when the file does not open: the module has no card, or the process is not of root.
    pub(crate) fn open(path: &Path) -> Result<Self, TransportError> {
        let error = failed(format!("opening {path:?}"));
        OpenOptions::new().read(true).write(true).open(path).map(Self).map_err(error)
    }
}

impl<I: KernelIo> KernelDevice<I> {
    /// Returns the state of the module and the configuration table.
    pub(crate) fn info(&self) -> Result<IocInfo, TransportError> {
        self.0.info().map_err(failed("GET_INFO via pm8011_hba module"))
    }

    /// Returns the log and whether the firmware has printed while it was copied.
    pub(crate) fn read_log(&self) -> Result<(FirmwareLog, bool), ClientError> {
        let mut text = vec![0; LOG_LIMIT];
        let (len, flags, is_overwritten) = self.0.read_log(&mut text).map_err(|error| match error.raw_os_error() {
            Some(EOPNOTSUPP | ENODATA) => ClientError::NoLog,
            _ => failed("READ_LOG via pm8011_hba module")(error).into(),
        })?;
        Ok((FirmwareLog::from_text(&text[..len], flags), is_overwritten))
    }

    /// Chooses the bank without the queues, which do not work afterwards. Returns `fw_state` reported by the module.
    ///
    /// # Errors
    ///
    /// [`ClientError::EmbeddedController`] before the request, [`ClientError::EmergencySwitch`] when the firmware has
    /// not selected the bank.
    pub(crate) fn emergency_switch_bank(
        &mut self,
        bank: FlashBank,
        embedded: EmbeddedPolicy,
    ) -> Result<u32, ClientError> {
        self.board_identity()?.check_embedded(embedded)?;
        match self.0.emergency_switch(bank as u8, SWITCH_MAGIC).map_err(switch_failed)? {
            (0, fw_state) => Ok(fw_state),
            (code, _) => Err(ClientError::EmergencySwitch(code)),
        }
    }

    /// Returns the answer of a disk, which must have at least `needed` bytes. `disk_error` makes the error of a command
    /// that the disk has failed, of the detail and the data.
    fn probe_disk(
        &self,
        opcode: Opcode,
        target: TargetId,
        protocol: u32,
        needed: u32,
        disk_error: impl FnOnce(u32, &[u8; 512]) -> ClientError,
    ) -> Result<[u8; 512], ClientError> {
        let (status, data, len) = self.0.probe_disk(target.number(), protocol).map_err(request_failed(opcode))?;
        match check_status(opcode, status) {
            Err(ClientError::Command { code: StatusCode::DeviceError, detail, .. }) => {
                return Err(disk_error(detail, &data));
            }
            checked => checked?,
        }
        if len < needed { Err(ClientError::ShortData { missing: needed - len }) } else { Ok(data) }
    }
}

impl<I: KernelIo> CardBackend for KernelDevice<I> {
    fn capabilities(&mut self) -> Result<Capabilities, ClientError> {
        Ok(Capabilities::from_raw(CfgTable::from_bytes(&self.info()?.cfg_table).capabilities))
    }

    fn identify(&mut self) -> Result<IdentifyData, ClientError> {
        let opcode = Opcode::IdentifyController;
        let (status, data) = self.0.identify().map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(IdentifyData::from_bytes(&data))
    }

    fn phy_info(&mut self) -> Result<PhyInfoTable, ClientError> {
        let opcode = Opcode::PhyInfo;
        let (status, table) = self.0.phy_info().map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(PhyInfoTable::from_bytes(&table))
    }

    /// The module compares the data, and does not tell where it differs: [`ClientError::EchoReturn`].
    fn echo_dma(&mut self, len: u32) -> Result<EchoReport, ClientError> {
        let opcode = Opcode::EchoDma;
        let (status, crc, is_damaged) = self.0.echo_dma(len).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        if !is_damaged {
            return Ok(EchoReport { len, crc });
        }
        let expected = echo_crc(len);
        Err(if crc == expected { ClientError::EchoReturn } else { ClientError::EchoCrc { expected, actual: crc } })
    }

    /// The module then starts the disks. It gives only the low half of the capabilities.
    fn load_wcs(&mut self, microcode: &[u8; WCS_SIZE]) -> Result<WcsReport, ClientError> {
        let opcode = Opcode::LoadWcs;
        let (status, crc, capabilities) = self.0.load_wcs(microcode).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(WcsReport { crc, capabilities: u64::from(capabilities) })
    }

    fn phy_control(&mut self, phy: PhyId, action: PhyAction, rate_mask: u8) -> Result<(), ClientError> {
        let opcode = Opcode::PhyControl;
        let status =
            self.0.phy_control(phy.number(), action as u32, u32::from(rate_mask)).map_err(request_failed(opcode))?;
        check_status(opcode, status)
    }

    fn target_list(&mut self) -> Result<TargetList, ClientError> {
        let opcode = Opcode::TargetList;
        let mut buf = vec![0_u8; TARGET_LIST_BUF_SIZE];
        let (status, written) = self.0.target_list(&mut buf).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        TargetList::parse(&buf[..written])
    }

    fn target_reset(&mut self, handle: TargetHandle, action: TargetResetAction) -> Result<(), ClientError> {
        let opcode = Opcode::TargetReset;
        let status = self.0.target_reset(handle.number(), action as u32).map_err(request_failed(opcode))?;
        check_status(opcode, status)
    }

    fn sat_identify(&mut self, target: TargetId) -> Result<AtaIdentity, ClientError> {
        let error = |detail, _: &[u8; 512]| ata_error(detail);
        AtaIdentity::parse(&self.probe_disk(Opcode::StpExec, target, PROBE_SATA_IDENTIFY, 512, error)?)
    }

    fn scsi_inquiry(&mut self, target: TargetId) -> Result<ScsiIdentity, ClientError> {
        // After an error the data is the sense data.
        let error = |detail, data: &[u8; 512]| {
            let detail = SspDetail::from_raw(detail);
            ClientError::Scsi { status: detail.status, sense: data[..usize::from(detail.sense_len)].to_vec() }
        };
        let data = self.probe_disk(Opcode::SspExec, target, PROBE_SAS_INQUIRY, 36, error)?;
        data.first_chunk().map(ScsiIdentity::parse).ok_or(ClientError::ShortData { missing: 36 })
    }
}

impl<I: KernelIo> FlashBackend for KernelDevice<I> {
    fn board_identity(&mut self) -> Result<FlashBoardIdentity, ClientError> {
        let info = self.info()?;
        let table = CfgTable::from_bytes(&info.cfg_table);
        let bdf = format!("{:04x}:{:02x}:{:02x}.{}", info.pci_domain, info.pci_bus, info.pci_dev, info.pci_fn);
        Ok(FlashBoardIdentity {
            subsys_vendor: table.subsys_vendor,
            subsys_device: table.subsys_device,
            pci_bdf: Some(bdf),
        })
    }

    fn flash_info(&mut self) -> Result<FlashInfoData, ClientError> {
        let opcode = Opcode::FlashInfo;
        let (status, detail, data) = self.0.flash_info().map_err(request_failed(opcode))?;
        check_flash_status(opcode, (status, detail))?;
        Ok(FlashInfoData::from_bytes(&data))
    }

    fn read_flash_chunk(&mut self, offset: u32, out: &mut [u8]) -> Result<(), ClientError> {
        let opcode = Opcode::FlashRead;
        check_flash_status(opcode, self.0.flash_read(offset, out).map_err(request_failed(opcode))?)
    }

    fn write_flash_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> Result<(), ClientError> {
        let opcode = Opcode::FlashWriteSector;
        check_flash_status(opcode, self.0.flash_write_sector(offset, data).map_err(request_failed(opcode))?)
    }

    fn switch_bank_raw(&mut self, target: FlashBank) -> Result<(), ClientError> {
        let (opcode, number) = (Opcode::FlashSwitchBank, target as u32);
        check_flash_status(opcode, self.0.flash_switch_bank(number, SWITCH_MAGIC).map_err(request_failed(opcode))?)
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::{env, fs, io, process};

    use pm8011_proto::cfg::{Capabilities, IdentifyData};
    use pm8011_proto::flash::{FlashBank, FlashFault};
    use pm8011_proto::queue::{Opcode, StatusCode};
    use pm8011_proto::sas::{
        LinkRate, PhyAction, PhyControlCmd, PhyInfoTable, PhyProtocol, TargetEntry, TargetListHeader,
        TargetResetAction, WCS_SIZE,
    };

    use super::{KernelDevice, KernelIo, check_status, request_failed, switch_failed};
    use crate::bmic::EmbeddedPolicy;
    use crate::bmic::mock::image;
    use crate::card_command::update_inactive;
    use crate::client::{
        CardBackend, ClientError, FlashBackend, FlashRange, PhyId, TargetHandle, TargetId, read_flash_range,
        switch_bank_checked,
    };
    use crate::sys::{EchoAnswer, IocInfo};
    use crate::transport::mock::{Fault, MockDevice};

    const SECTOR: usize = 0x1_0000;
    const BANK: usize = 0x40_0000;

    /// A request the module has got, of those that a test looks at.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Request {
        PhyControl { phy_id: u32, action: u32, rate_mask: u32 },
        ProbeDisk { target: u32, protocol: u32 },
        TargetReset { handle: u32, action: u32 },
        EmergencySwitch { bank: u8 },
        FlashInfo,
        FlashRead { offset: u32, len: usize },
        FlashWrite { offset: u32 },
        FlashSwitch { target_bank: u32 },
    }

    /// The module in front of a mock card. A clone is the same module, so a test keeps one.
    #[derive(Clone)]
    struct MockIo {
        card: MockDevice,
        requests: Rc<RefCell<Vec<Request>>>,
        /// The answer to the reads and the writes of the flash, which is touched only when the status is 0.
        flash_answer: (u32, u32),
        emergency_answer: (u32, u32),
        echo: EchoAnswer,
        /// The detail and the sense data of a disk that fails its command.
        disk_error: Option<(u32, &'static [u8])>,
        /// The error of every request but `GET_INFO`, which works in every state of the module.
        errno: Option<i32>,
    }

    impl MockIo {
        /// Returns a module whose card runs from the second bank; both banks have an image.
        fn new() -> Self {
            Self {
                card: MockDevice::autonomous(2),
                requests: Rc::default(),
                flash_answer: (0, 0),
                emergency_answer: (0, 0x504d_0002),
                echo: ((0, 0), 0x1234_5678, false),
                disk_error: None,
                errno: None,
            }
        }

        fn device(&self) -> KernelDevice<Self> {
            KernelDevice(self.clone())
        }

        fn requests(&self) -> Vec<Request> {
            self.requests.borrow().clone()
        }

        fn fail(&self) -> io::Result<()> {
            self.errno.map_or(Ok(()), |errno| Err(io::Error::from_raw_os_error(errno)))
        }

        fn take(&self, request: Request) -> io::Result<()> {
            self.requests.borrow_mut().push(request);
            self.fail()
        }
    }

    impl KernelIo for MockIo {
        fn info(&self) -> io::Result<IocInfo> {
            let mut info = IocInfo::zeroed_for_test();
            info.cfg_table = self.card.card().table.to_bytes();
            Ok(info)
        }

        fn read_log(&self, out: &mut [u8]) -> io::Result<(usize, u32, bool)> {
            self.fail()?;
            out[..6].copy_from_slice(b"hello\n");
            Ok((6, 0, false))
        }

        fn identify(&self) -> io::Result<((u32, u32), [u8; 256])> {
            self.fail()?;
            Ok(((0, 0), IdentifyData { ddr_size_mib: 256, ..IdentifyData::zeroed() }.to_bytes()))
        }

        fn echo_dma(&self, _len: u32) -> io::Result<EchoAnswer> {
            self.fail()?;
            Ok(self.echo)
        }

        fn phy_info(&self) -> io::Result<((u32, u32), [u8; 512])> {
            self.fail()?;
            Ok(((0, 0), PhyInfoTable::zeroed().to_bytes()))
        }

        fn phy_control(&self, phy_id: u32, action: u32, rate_mask: u32) -> io::Result<(u32, u32)> {
            self.take(Request::PhyControl { phy_id, action, rate_mask })?;
            Ok((0, 0))
        }

        fn probe_disk(&self, target: u32, protocol: u32) -> io::Result<((u32, u32), [u8; 512], u32)> {
            self.take(Request::ProbeDisk { target, protocol })?;
            let mut data = [0_u8; 512];
            if let Some((detail, sense)) = self.disk_error {
                data[..sense.len()].copy_from_slice(sense);
                return Ok(((6, detail), data, 0));
            }
            if protocol == 1 {
                return Ok(((0, 0), data, 512));
            }
            data[8..36].copy_from_slice(b"HP      EG0300FARTT     HPD6");
            Ok(((0, 0), data, 36))
        }

        fn load_wcs(&self, _microcode: &[u8; WCS_SIZE]) -> io::Result<((u32, u32), u32, u32)> {
            self.fail()?;
            Ok(((0, 0), 0x9abc_28a7, 0xfff))
        }

        fn emergency_switch(&self, bank: u8, magic: [u8; 3]) -> io::Result<(u32, u32)> {
            self.take(Request::EmergencySwitch { bank })?;
            assert_eq!(&magic, b"SWB");
            Ok(self.emergency_answer)
        }

        fn target_list(&self, out: &mut [u8]) -> io::Result<((u32, u32), usize)> {
            self.fail()?;
            let header = TargetListHeader { count: 1, total_targets: 1, generation: 5, flags: 0, reserved: 0 };
            let entry = TargetEntry {
                itct_handle: 11,
                protocol: PhyProtocol::SasSsp as u8,
                link_rate: LinkRate::Gen3 as u8,
                ..TargetEntry::zeroed()
            };
            let answer = [&header.to_bytes()[..], &entry.to_bytes()].concat();
            out[..answer.len()].copy_from_slice(&answer);
            Ok(((0, 0), answer.len()))
        }

        fn target_reset(&self, handle: u32, action: u32) -> io::Result<(u32, u32)> {
            self.take(Request::TargetReset { handle, action })?;
            Ok((0, 0))
        }

        fn flash_info(&self) -> io::Result<(u32, u32, [u8; 64])> {
            self.take(Request::FlashInfo)?;
            Ok((0, 0, self.card.card().flash_info().to_bytes()))
        }

        fn flash_read(&self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)> {
            self.take(Request::FlashRead { offset, len: out.len() })?;
            if self.flash_answer.0 == 0 {
                out.copy_from_slice(&self.card.card().flash[offset as usize..][..out.len()]);
            }
            Ok(self.flash_answer)
        }

        fn flash_write_sector(&self, offset: u32, data: &[u8; SECTOR]) -> io::Result<(u32, u32)> {
            self.take(Request::FlashWrite { offset })?;
            if self.flash_answer.0 == 0 {
                self.card.card_mut().flash[offset as usize..][..SECTOR].copy_from_slice(data);
            }
            Ok(self.flash_answer)
        }

        fn flash_switch_bank(&self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)> {
            self.take(Request::FlashSwitch { target_bank })?;
            assert_eq!(&magic, b"SWB");
            let mut card = self.card.card_mut();
            if self.flash_answer.0 == 0 && card.fault != Fault::StuckSelector {
                card.flash[BANK] = target_bank as u8;
            }
            Ok(self.flash_answer)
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
    fn every_command_of_the_card_goes_to_the_module_and_is_decoded() {
        let io = MockIo::new();
        let mut card = io.device();
        assert_eq!(card.info().unwrap().state, 0);
        assert_eq!(card.capabilities().unwrap(), Capabilities::from_raw(0x385));
        let (log, overwritten) = card.read_log().unwrap();
        assert_eq!((log.text.as_str(), overwritten), ("hello\n", false));
        assert_eq!(card.identify().unwrap().ddr_size_mib, 256);
        assert_eq!(card.echo_dma(4096).unwrap().crc, 0x1234_5678);
        assert_eq!(card.phy_info().unwrap(), PhyInfoTable::zeroed());
        let list = card.target_list().unwrap();
        assert_eq!((list.header.generation, list.entries.len(), list.entries[0].itct_handle), (5, 1, 11));
        assert_eq!(card.load_wcs(&[0; WCS_SIZE]).unwrap().crc, 0x9abc_28a7);

        let (phy, handle) = (PhyId::new(3).unwrap(), TargetHandle::new(11).unwrap());
        card.phy_control(phy, PhyAction::Enable, PhyControlCmd::RATE_GEN3).unwrap();
        assert_eq!(card.scsi_inquiry(TargetId::from(phy)).unwrap().product, "EG0300FARTT");
        assert_eq!(card.sat_identify(TargetId::from(handle)).unwrap().sectors, 0);
        card.target_reset(handle, TargetResetAction::HardReset).unwrap();
        assert_eq!(card.emergency_switch_bank(FlashBank::First, EmbeddedPolicy::Refuse).unwrap(), 0x504d_0002);
        let (enable, gen3) = (PhyAction::Enable as u32, u32::from(PhyControlCmd::RATE_GEN3));
        let expected = [
            Request::PhyControl { phy_id: 3, action: enable, rate_mask: gen3 },
            Request::ProbeDisk { target: 3, protocol: 2 },
            Request::ProbeDisk { target: 11, protocol: 1 },
            Request::TargetReset { handle: 11, action: TargetResetAction::HardReset as u32 },
            Request::EmergencySwitch { bank: 1 },
        ];
        assert_eq!(io.requests(), expected);
    }

    #[test]
    fn a_request_the_module_refuses_is_an_error_of_its_command() {
        let mut card = MockIo { errno: Some(95), ..MockIo::new() }.device();
        assert!(matches!(card.read_log(), Err(ClientError::NoLog)));
        assert!(matches!(card.echo_dma(64), Err(ClientError::Unsupported(Opcode::EchoDma))));
        assert!(matches!(card.target_list(), Err(ClientError::Unsupported(Opcode::TargetList))));
        let reset = card.target_reset(TargetHandle::new(8).unwrap(), TargetResetAction::LinkReset);
        assert!(matches!(reset, Err(ClientError::Unsupported(Opcode::TargetReset))));
        let switched = card.emergency_switch_bank(FlashBank::First, EmbeddedPolicy::Refuse);
        assert!(matches!(switched, Err(ClientError::NoEmergencySwitch)));

        let mut card = MockIo { emergency_answer: (0x22, 0x504d_0002), ..MockIo::new() }.device();
        let switched = card.emergency_switch_bank(FlashBank::First, EmbeddedPolicy::Refuse);
        assert!(matches!(switched, Err(ClientError::EmergencySwitch(0x22))));
    }

    #[test]
    fn an_embedded_controller_gets_no_emergency_switch_without_the_permission() {
        for (subsys_device, expected_name) in [(0x3245, "P410i"), (0x324a, "P712m"), (0x324b, "P711m")] {
            let io = MockIo::new();
            io.card.card_mut().table.subsys_device = subsys_device;
            let error = io.device().emergency_switch_bank(FlashBank::Second, EmbeddedPolicy::Refuse).unwrap_err();
            let is_named = matches!(&error, ClientError::EmbeddedController { board } if board.contains(expected_name));
            assert!(is_named, "{subsys_device:#06x}: {error}");
            assert!(io.requests().is_empty(), "{subsys_device:#06x}");

            io.device().emergency_switch_bank(FlashBank::Second, EmbeddedPolicy::Allow).unwrap();
            assert_eq!(io.requests(), [Request::EmergencySwitch { bank: 2 }], "{subsys_device:#06x}");
        }
    }

    #[test]
    fn a_damaged_echo_tells_the_direction() {
        // The CRC-32 of the byte 0, the first one of the pattern
        let echo = |crc| MockIo { echo: ((0, 0), crc, true), ..MockIo::new() }.device().echo_dma(1).unwrap_err();
        let error = echo(0x1234_5678);
        let is_crc = matches!(error, ClientError::EchoCrc { expected: 0xd202_ef8d, actual: 0x1234_5678 });
        assert!(is_crc, "{error}");
        let error = echo(0xd202_ef8d);
        assert!(matches!(error, ClientError::EchoReturn), "{error}");
    }

    #[test]
    fn an_error_of_a_disk_keeps_what_the_disk_has_said() {
        let card = |detail, sense| MockIo { disk_error: Some((detail, sense)), ..MockIo::new() }.device();
        let target = TargetId::new(11).unwrap();
        // ERR and ABRT, with a FIS of 20 bytes
        let error = card(0x0014_0451, &[]).sat_identify(target).unwrap_err();
        assert!(matches!(error, ClientError::Ata { status: 0x51, error: 0x04 }), "{error}");
        // CHECK CONDITION with 4 bytes of sense data
        let error = card(0x0002_0402, &[0x72, 0x05, 0x20, 0x00]).scsi_inquiry(target).unwrap_err();
        let is_kept = matches!(&error, ClientError::Scsi { status: 2, sense } if *sense == [0x72, 0x05, 0x20, 0x00]);
        assert!(is_kept, "{error}");
    }

    #[test]
    fn the_info_of_the_flash_comes_from_the_data_of_the_request() {
        let info = MockIo::new().device().flash_info().unwrap();
        assert_eq!((info.manuf_id, info.device_id), (0x00c2, 0x22cb));
        assert_eq!((info.active_bank, info.booted_bank, info.bank1_valid, info.bank2_valid), (2, 2, 1, 1));
    }

    #[test]
    fn a_long_read_goes_a_sector_at_a_time() {
        let io = MockIo::new();
        let bytes = read_flash_range(&mut io.device(), FlashRange::new(0x3f_fff0, 0x1_0020).unwrap()).unwrap();
        assert!(bytes == io.card.card().flash[0x3f_fff0..0x41_0010]);
        let expected = [
            Request::FlashRead { offset: 0x3f_fff0, len: 0x1_0000 },
            Request::FlashRead { offset: 0x40_fff0, len: 0x20 },
        ];
        assert_eq!(io.requests(), expected);
    }

    #[test]
    fn a_sector_goes_to_its_offset() {
        let io = MockIo::new();
        let before = io.card.card().flash.clone();
        io.device().write_flash_sector(0x2_0000, &[0x5a; SECTOR]).unwrap();
        let card = io.card.card();
        assert!(card.flash[0x2_0000..0x3_0000] == [0x5a; SECTOR]);
        assert!(card.flash[..0x2_0000] == before[..0x2_0000] && card.flash[0x3_0000..] == before[0x3_0000..]);
    }

    #[test]
    fn a_failure_of_the_chip_is_named_with_its_offset() {
        for (code, expected) in [(1, FlashFault::Timeout), (2, FlashFault::Failed), (3, FlashFault::Verify)] {
            let mut device = MockIo { flash_answer: (6, (code << 24) | 0x2_0000), ..MockIo::new() }.device();
            for error in [
                device.write_flash_sector(0x2_0000, &[0; SECTOR]).unwrap_err(),
                device.switch_bank_raw(FlashBank::First).unwrap_err(),
            ] {
                let is_named = matches!(error, ClientError::Flash { fault, offset: 0x2_0000 } if fault == expected);
                assert!(is_named, "{code}: {error}");
            }
        }
    }

    #[test]
    fn a_refusal_of_the_firmware_keeps_its_status() {
        let write = |flash_answer| {
            let mut device = MockIo { flash_answer, ..MockIo::new() }.device();
            device.write_flash_sector(0x2_0000, &[0; SECTOR]).unwrap_err()
        };
        let error = write((8, 0));
        assert!(matches!(error, ClientError::Command { code: StatusCode::Busy, .. }), "{error}");
        // A failure of the device whose detail names no fault of the chip
        let error = write((6, 0));
        assert!(matches!(error, ClientError::Command { code: StatusCode::DeviceError, .. }), "{error}");
        // The low 16 bits of the last one are those of a success.
        for (status, shown) in [(10, 10), (0x1_0000, 0xffff)] {
            let error = write((status, 1));
            let is_unknown = matches!(error, ClientError::UnknownStatus { status, detail: 1, .. } if status == shown);
            assert!(is_unknown, "{status:#x}: {error}");
        }
    }

    #[test]
    fn an_error_of_the_module_is_no_status_of_the_firmware() {
        let info = |errno| MockIo { errno: Some(errno), ..MockIo::new() }.device().flash_info().unwrap_err();
        let error = info(95);
        assert!(matches!(error, ClientError::Unsupported(Opcode::FlashInfo)), "{error}");
        let error = info(19);
        assert!(matches!(error, ClientError::Transport(_)), "{error}");
        assert!(error.to_string().starts_with("FlashInfo via pm8011_hba module: "), "{error}");
    }

    #[test]
    fn an_empty_bank_is_not_even_asked_for() {
        let io = MockIo::new();
        io.card.card_mut().flash[SECTOR] = 0;
        let error = switch_bank_checked(&mut io.device(), FlashBank::First, EmbeddedPolicy::Refuse).unwrap_err();
        assert!(matches!(error, ClientError::EmptyBank(FlashBank::First)), "{error}");
        assert_eq!(io.requests(), [Request::FlashInfo]);
    }

    #[test]
    fn a_selector_that_has_not_changed_is_noticed() {
        let io = MockIo::new();
        io.card.card_mut().fault = Fault::StuckSelector;
        let error = switch_bank_checked(&mut io.device(), FlashBank::First, EmbeddedPolicy::Refuse).unwrap_err();
        assert!(matches!(error, ClientError::BankNotSwitched { target: FlashBank::First, active: 2 }), "{error}");
        assert_eq!(io.requests(), [Request::FlashInfo, Request::FlashSwitch { target_bank: 1 }, Request::FlashInfo]);
    }

    #[test]
    fn an_update_writes_the_free_bank_and_selects_it_last() {
        let io = MockIo::new();
        io.card.card_mut().flash[SECTOR..0x39_0000].fill(0xff);
        let before = io.card.card().flash.clone();
        let path = env::temp_dir().join(format!("pm8011-vfio-kernel-update-{}", process::id()));
        fs::write(&path, image()).unwrap();
        let mut out = Vec::new();
        let updated = update_inactive(|| Ok(io.device()), &path, EmbeddedPolicy::Refuse, &mut out);
        fs::remove_file(&path).unwrap();
        updated.unwrap();
        let text = String::from_utf8(out).unwrap();
        assert!(text.contains("Board:        P212 (103c:3241), PCI 0000:01:00.0\n"), "{text}");
        assert!(text.ends_with("Sectors written: 56. Bank 1 selected for next start\n"), "{text}");

        let card = io.card.card();
        assert!(card.flash[SECTOR..0x39_0000] == image()[SECTOR..0x39_0000]);
        assert!(card.flash[..SECTOR] == before[..SECTOR] && card.flash[0x39_0000..BANK] == before[0x39_0000..BANK]);
        assert!(card.flash[BANK] == 1 && card.flash[BANK + 1..] == before[BANK + 1..]);

        let requests = io.requests();
        assert_eq!(requests[..2], [Request::FlashInfo, Request::FlashRead { offset: 0, len: SECTOR }]);
        let writes: Vec<Request> = (1..=56).map(|sector| Request::FlashWrite { offset: sector * 0x1_0000 }).collect();
        assert_eq!(requests[2..58], writes);
        let choice = [Request::FlashInfo, Request::FlashSwitch { target_bank: 1 }, Request::FlashInfo];
        assert_eq!(requests[58..], choice);
    }
}
