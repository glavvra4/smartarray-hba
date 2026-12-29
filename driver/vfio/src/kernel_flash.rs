//! The flash of a card that belongs to the module `pm8011_hba`, through its character device `/dev/pm8011_hba<N>`.
//!
//! The kernel makes the commands and the buffers of the DMA itself, so neither `vfio-pci` nor its reset of the bus is
//! needed. The rules of the flash are those of every [`FlashBackend`]; here are only its four commands.

use std::fs::{File, OpenOptions};
use std::io;
use std::path::Path;

use pm8011_proto::cfg::CfgTable;
use pm8011_proto::flash::{FlashBank, FlashInfoData, SECTOR_SIZE, SWITCH_MAGIC};
use pm8011_proto::queue::Opcode;

use crate::client::{ClientError, FlashBackend, FlashBoardIdentity, decode_flash_status};
use crate::sys::{self, IocInfo};
use crate::transport::{TransportError, failed};

/// The error of the module for a firmware without the commands of the flash.
const EOPNOTSUPP: i32 = 95;

/// The requests to the module. A pair in a result is the status and the detail of the firmware.
pub(crate) trait KernelFlashIo {
    /// Runs `GET_INFO` to obtain the controller's `CfgTable` and PCI BDF.
    fn get_info(&mut self) -> io::Result<IocInfo>;

    /// Runs `FLASH_INFO`; the last part of the result is its data.
    fn flash_info(&mut self) -> io::Result<(u32, u32, [u8; FlashInfoData::SIZE])>;

    /// Runs `FLASH_READ` of at most a sector.
    fn flash_read(&mut self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)>;

    /// Runs `FLASH_WRITE_SECTOR`.
    fn flash_write_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> io::Result<(u32, u32)>;

    /// Runs `FLASH_SWITCH_BANK`.
    fn flash_switch_bank(&mut self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)>;
}

/// The device of the module.
#[derive(Debug)]
pub(crate) struct OsKernelFlashIo(File);

impl KernelFlashIo for OsKernelFlashIo {
    fn get_info(&mut self) -> io::Result<IocInfo> {
        sys::info_ioctl(&self.0)
    }

    fn flash_info(&mut self) -> io::Result<(u32, u32, [u8; FlashInfoData::SIZE])> {
        sys::flash_info_ioctl(&self.0)
    }

    fn flash_read(&mut self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)> {
        sys::flash_read_ioctl(&self.0, offset, out)
    }

    fn flash_write_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> io::Result<(u32, u32)> {
        sys::flash_write_sector_ioctl(&self.0, offset, data)
    }

    fn flash_switch_bank(&mut self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)> {
        sys::flash_switch_bank_ioctl(&self.0, target_bank, magic)
    }
}

/// The flash behind the module.
#[derive(Debug)]
pub(crate) struct KernelFlashDevice<I = OsKernelFlashIo> {
    io: I,
}

impl KernelFlashDevice {
    /// Opens the device of the module. Nothing is sent to the card.
    ///
    /// # Errors
    ///
    /// [`TransportError`] when the file does not open: the module has no card, or the process is not of root.
    pub(crate) fn open(path: &Path) -> Result<Self, TransportError> {
        let error = failed(format!("opening {path:?}"));
        let file = OpenOptions::new().read(true).write(true).open(path).map_err(error)?;
        Ok(Self { io: OsKernelFlashIo(file) })
    }
}

/// Returns the function that makes the error of a request the module has not brought to a completion.
fn request_failed(opcode: Opcode) -> impl FnOnce(io::Error) -> ClientError {
    move |error| match error.raw_os_error() {
        Some(EOPNOTSUPP) => ClientError::Unsupported(opcode),
        _ => failed(format!("{opcode:?} via pm8011_hba module"))(error).into(),
    }
}

/// Checks the status of the firmware. One that does not fit the 16 bits of the protocol is unknown as well.
fn check_status(opcode: Opcode, status: u32, detail: u32) -> Result<(), ClientError> {
    decode_flash_status(opcode, u16::try_from(status).unwrap_or(u16::MAX), detail)
}

impl<I: KernelFlashIo> FlashBackend for KernelFlashDevice<I> {
    fn board_identity(&mut self) -> Result<FlashBoardIdentity, ClientError> {
        let info = self.io.get_info().map_err(|err| failed("GET_INFO via pm8011_hba module".to_owned())(err))?;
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
        let (status, detail, data) = self.io.flash_info().map_err(request_failed(opcode))?;
        check_status(opcode, status, detail)?;
        Ok(FlashInfoData::from_bytes(&data))
    }

    fn read_flash_chunk(&mut self, offset: u32, out: &mut [u8]) -> Result<(), ClientError> {
        let opcode = Opcode::FlashRead;
        let (status, detail) = self.io.flash_read(offset, out).map_err(request_failed(opcode))?;
        check_status(opcode, status, detail)
    }

    fn write_flash_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> Result<(), ClientError> {
        let opcode = Opcode::FlashWriteSector;
        let (status, detail) = self.io.flash_write_sector(offset, data).map_err(request_failed(opcode))?;
        check_status(opcode, status, detail)
    }

    fn switch_bank_raw(&mut self, target: FlashBank) -> Result<(), ClientError> {
        let (opcode, number) = (Opcode::FlashSwitchBank, target as u32);
        let (status, detail) = self.io.flash_switch_bank(number, SWITCH_MAGIC).map_err(request_failed(opcode))?;
        check_status(opcode, status, detail)
    }
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;
    use std::{env, fs, io, process};

    use pm8011_proto::flash::{FlashBank, FlashFault};
    use pm8011_proto::queue::{Opcode, StatusCode};

    use super::{KernelFlashDevice, KernelFlashIo};
    use crate::bmic::EmbeddedPolicy;
    use crate::bmic::mock::image;
    use crate::card_command::update_inactive_with;
    use crate::client::{ClientError, FlashBackend, FlashRange, read_flash_range, switch_bank_checked};
    use crate::sys::IocInfo;
    use crate::transport::mock::{Fault, MockDevice};

    const SECTOR: usize = 0x1_0000;
    const BANK: usize = 0x40_0000;

    /// A request the module has got.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum Request {
        Info,
        Read { offset: u32, len: usize },
        Write { offset: u32 },
        Switch { target_bank: u32 },
    }

    /// The module in front of the flash of a mock card. A clone is the same module, so a test keeps one.
    #[derive(Clone)]
    struct MockIo {
        card: MockDevice,
        requests: Rc<RefCell<Vec<Request>>>,
        /// The answer to every request but that of the info; the flash is touched only when its status is 0.
        answer: (u32, u32),
        /// The error of every request.
        errno: Option<i32>,
    }

    impl MockIo {
        /// Returns a module whose card runs from the second bank; both banks have an image.
        fn new() -> Self {
            Self { card: MockDevice::autonomous(2), requests: Rc::default(), answer: (0, 0), errno: None }
        }

        fn device(&self) -> KernelFlashDevice<Self> {
            KernelFlashDevice { io: self.clone() }
        }

        fn requests(&self) -> Vec<Request> {
            self.requests.borrow().clone()
        }

        fn take(&self, request: Request) -> io::Result<()> {
            self.requests.borrow_mut().push(request);
            self.errno.map_or(Ok(()), |errno| Err(io::Error::from_raw_os_error(errno)))
        }
    }

    impl KernelFlashIo for MockIo {
        fn get_info(&mut self) -> io::Result<IocInfo> {
            let mut info = IocInfo::zeroed_for_test();
            info.cfg_table = self.card.card().table.to_bytes();
            Ok(info)
        }

        fn flash_info(&mut self) -> io::Result<(u32, u32, [u8; 64])> {
            self.take(Request::Info)?;
            Ok((0, 0, self.card.card().flash_info().to_bytes()))
        }

        fn flash_read(&mut self, offset: u32, out: &mut [u8]) -> io::Result<(u32, u32)> {
            self.take(Request::Read { offset, len: out.len() })?;
            if self.answer.0 == 0 {
                out.copy_from_slice(&self.card.card().flash[offset as usize..][..out.len()]);
            }
            Ok(self.answer)
        }

        fn flash_write_sector(&mut self, offset: u32, data: &[u8; SECTOR]) -> io::Result<(u32, u32)> {
            self.take(Request::Write { offset })?;
            if self.answer.0 == 0 {
                self.card.card_mut().flash[offset as usize..][..SECTOR].copy_from_slice(data);
            }
            Ok(self.answer)
        }

        fn flash_switch_bank(&mut self, target_bank: u32, magic: [u8; 3]) -> io::Result<(u32, u32)> {
            self.take(Request::Switch { target_bank })?;
            assert_eq!(&magic, b"SWB");
            let mut card = self.card.card_mut();
            if self.answer.0 == 0 && card.fault != Fault::StuckSelector {
                card.flash[BANK] = target_bank as u8;
            }
            Ok(self.answer)
        }
    }

    #[test]
    fn the_info_comes_from_the_data_of_the_request() {
        let info = MockIo::new().device().flash_info().unwrap();
        assert_eq!((info.manuf_id, info.device_id), (0x00c2, 0x22cb));
        assert_eq!((info.active_bank, info.booted_bank, info.bank1_valid, info.bank2_valid), (2, 2, 1, 1));
    }

    #[test]
    fn a_long_read_goes_a_sector_at_a_time() {
        let io = MockIo::new();
        let bytes = read_flash_range(&mut io.device(), FlashRange::new(0x3f_fff0, 0x1_0020).unwrap()).unwrap();
        assert!(bytes == io.card.card().flash[0x3f_fff0..0x41_0010]);
        let expected =
            [Request::Read { offset: 0x3f_fff0, len: 0x1_0000 }, Request::Read { offset: 0x40_fff0, len: 0x20 }];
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
            let mut device = MockIo { answer: (6, (code << 24) | 0x2_0000), ..MockIo::new() }.device();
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
        let write = |answer| {
            MockIo { answer, ..MockIo::new() }.device().write_flash_sector(0x2_0000, &[0; SECTOR]).unwrap_err()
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
        assert_eq!(io.requests(), [Request::Info]);
    }

    #[test]
    fn a_selector_that_has_not_changed_is_noticed() {
        let io = MockIo::new();
        io.card.card_mut().fault = Fault::StuckSelector;
        let error = switch_bank_checked(&mut io.device(), FlashBank::First, EmbeddedPolicy::Refuse).unwrap_err();
        assert!(matches!(error, ClientError::BankNotSwitched { target: FlashBank::First, active: 2 }), "{error}");
        assert_eq!(io.requests(), [Request::Info, Request::Switch { target_bank: 1 }, Request::Info]);
    }

    #[test]
    fn an_update_writes_the_free_bank_and_selects_it_last() {
        let io = MockIo::new();
        io.card.card_mut().flash[SECTOR..0x39_0000].fill(0xff);
        let before = io.card.card().flash.clone();
        let path = env::temp_dir().join(format!("pm8011-vfio-kernel-update-{}", process::id()));
        fs::write(&path, image()).unwrap();
        let mut out = Vec::new();
        let updated = update_inactive_with(|| Ok(io.device()), &path, EmbeddedPolicy::Refuse, &mut out);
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
        assert_eq!(requests[..2], [Request::Info, Request::Read { offset: 0, len: SECTOR }]);
        let writes: Vec<Request> = (1..=56).map(|sector| Request::Write { offset: sector * 0x1_0000 }).collect();
        assert_eq!(requests[2..58], writes);
        assert_eq!(requests[58..], [Request::Info, Request::Switch { target_bank: 1 }, Request::Info]);
    }
}
