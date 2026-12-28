//! A card that belongs to the module `pm8011_hba`, through its character device: every command but those of the flash,
//! which are in `kernel_flash.rs`.

use std::fs::{File, OpenOptions};
use std::io;
use std::path::Path;

use pm8011_proto::cfg::IdentifyData;
use pm8011_proto::flash::{FlashBank, SWITCH_MAGIC};
use pm8011_proto::queue::{Opcode, StatusCode};
use pm8011_proto::sas::{PhyAction, PhyInfoTable, WCS_SIZE};

use crate::client::{AtaIdentity, ClientError, EchoReport, FirmwareLog, PhyId, ScsiIdentity, WcsReport};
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

/// The device of the module.
#[derive(Debug)]
pub(crate) struct KernelCard(File);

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

impl KernelCard {
    /// Opens the device of the module. Nothing is sent to the card.
    pub(crate) fn open(path: &Path) -> Result<Self, TransportError> {
        let error = failed(format!("opening {path:?}"));
        OpenOptions::new().read(true).write(true).open(path).map(Self).map_err(error)
    }

    /// Returns the state of the module and the configuration table.
    pub(crate) fn info(&self) -> Result<IocInfo, TransportError> {
        sys::info_ioctl(&self.0).map_err(failed("GET_INFO via pm8011_hba module".to_owned()))
    }

    /// Returns the log and whether the firmware has printed while it was copied.
    pub(crate) fn read_log(&self) -> Result<(FirmwareLog, bool), ClientError> {
        let mut text = vec![0; LOG_LIMIT];
        let (len, flags, is_overwritten) =
            sys::read_log_ioctl(&self.0, &mut text).map_err(|error| match error.raw_os_error() {
                Some(EOPNOTSUPP | ENODATA) => ClientError::NoLog,
                _ => failed("READ_LOG via pm8011_hba module".to_owned())(error).into(),
            })?;
        Ok((FirmwareLog::from_text(&text[..len], flags), is_overwritten))
    }

    /// Runs `IDENTIFY_CONTROLLER`.
    pub(crate) fn identify(&self) -> Result<IdentifyData, ClientError> {
        let opcode = Opcode::IdentifyController;
        let (status, data) = sys::identify_ioctl(&self.0).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(IdentifyData::from_bytes(&data))
    }

    /// Runs `ECHO_DMA`; the module compares the data.
    pub(crate) fn echo_dma(&self, len: u32) -> Result<EchoReport, ClientError> {
        let opcode = Opcode::EchoDma;
        let (status, crc) = sys::echo_dma_ioctl(&self.0, len).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(EchoReport { len, crc })
    }

    /// Runs `PHY_INFO`.
    pub(crate) fn phy_info(&self) -> Result<PhyInfoTable, ClientError> {
        let opcode = Opcode::PhyInfo;
        let (status, table) = sys::phy_info_ioctl(&self.0).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(PhyInfoTable::from_bytes(&table))
    }

    /// Resets a PHY; the module waits for its disk.
    pub(crate) fn phy_reset(&self, phy: PhyId) -> Result<(), ClientError> {
        let (opcode, action) = (Opcode::PhyControl, PhyAction::HardReset as u32);
        let status = sys::phy_control_ioctl(&self.0, phy.number(), action).map_err(request_failed(opcode))?;
        check_status(opcode, status)
    }

    /// Asks a SATA disk who it is.
    pub(crate) fn sat_identify(&self, phy: PhyId) -> Result<AtaIdentity, ClientError> {
        AtaIdentity::parse(&self.probe_disk(Opcode::StpExec, phy, PROBE_SATA_IDENTIFY, 512)?)
    }

    /// Asks a SAS disk who it is.
    pub(crate) fn scsi_inquiry(&self, phy: PhyId) -> Result<ScsiIdentity, ClientError> {
        let data = self.probe_disk(Opcode::SspExec, phy, PROBE_SAS_INQUIRY, 36)?;
        data.first_chunk().map(ScsiIdentity::parse).ok_or(ClientError::ShortData { missing: 36 })
    }

    /// Returns the answer of a disk, which must have at least `needed` bytes.
    fn probe_disk(&self, opcode: Opcode, phy: PhyId, protocol: u32, needed: u32) -> Result<[u8; 512], ClientError> {
        let (status, data, len) =
            sys::probe_disk_ioctl(&self.0, phy.number(), protocol).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        if len < needed { Err(ClientError::ShortData { missing: needed - len }) } else { Ok(data) }
    }

    /// Runs `LOAD_WCS`; the module then starts the disks.
    pub(crate) fn load_wcs(&self, microcode: &[u8; WCS_SIZE]) -> Result<WcsReport, ClientError> {
        let opcode = Opcode::LoadWcs;
        let (status, crc, capabilities) = sys::load_wcs_ioctl(&self.0, microcode).map_err(request_failed(opcode))?;
        check_status(opcode, status)?;
        Ok(WcsReport { crc, capabilities: u64::from(capabilities) })
    }

    /// Chooses the bank without the queues, which do not work afterwards.
    pub(crate) fn emergency_switch_bank(&self, bank: FlashBank) -> Result<(), ClientError> {
        match sys::emergency_switch_ioctl(&self.0, bank as u8, SWITCH_MAGIC).map_err(switch_failed)? {
            0 => Ok(()),
            code => Err(ClientError::EmergencySwitch(code)),
        }
    }
}

#[cfg(test)]
mod tests {
    use std::io;

    use pm8011_proto::queue::{Opcode, StatusCode};

    use super::{check_status, request_failed, switch_failed};
    use crate::client::ClientError;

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
}
