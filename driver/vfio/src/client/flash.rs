//! The commands of the flash and the emergency switch of the bank. The firmware itself refuses what would harm the ILA or
//! the bank it runs from.
//!
//! A way to the card gives the four commands as a [`FlashBackend`]; the rules above them are the same for every way.

use std::mem::offset_of;
use std::time::Duration;

use pm8011_image::BoardModel;
use pm8011_proto::cfg::{Capabilities, CfgTable};
use pm8011_proto::flash::{
    EMERGENCY_SWITCH_MAGIC, FLASH_SIZE, FlashBank, FlashFault, FlashInfoData, FlashRwParams, FlashSwitchParams,
    SECTOR_SIZE, SWITCH_MAGIC,
};
use pm8011_proto::queue::{Direction, Opcode, Sqe, SqeFlags, StatusCode};
use pm8011_proto::regs;

use super::{Client, ClientError, Session, check_length};
use crate::bmic::{EmbeddedPolicy, is_guarded_embedded_board};
use crate::transport::{BarTransport, DmaBuffer};

/// The erase of the sector of the selector alone may take 5 seconds.
const EMERGENCY_SWITCH_LIMIT: Duration = Duration::from_secs(15);

/// Bytes of the flash: at least one, all of them inside.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FlashRange {
    offset: u32,
    len: u32,
}

impl FlashRange {
    /// Returns the range, `None` when it is empty or leaves the flash.
    pub(crate) fn new(offset: u32, len: u32) -> Option<Self> {
        let is_inside = offset.checked_add(len).is_some_and(|end| end <= FLASH_SIZE);
        (len > 0 && is_inside).then_some(Self { offset, len })
    }

    /// Returns the offset of the first byte.
    pub(crate) const fn offset(self) -> u32 {
        self.offset
    }

    /// Returns the number of bytes, at least one.
    pub(crate) const fn len(self) -> u32 {
        self.len
    }
}

/// Board subsystem identity and PCI BDF of the controller backing a [`FlashBackend`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct FlashBoardIdentity {
    pub(crate) subsys_vendor: u16,
    pub(crate) subsys_device: u16,
    pub(crate) pci_bdf: Option<String>,
}

impl FlashBoardIdentity {
    /// Returns the board model identified by the subsystem IDs.
    pub(crate) fn board_model(&self) -> BoardModel {
        BoardModel::from_subsys(self.subsys_vendor, self.subsys_device)
    }

    /// Formats board model, subsystem IDs and optional PCI BDF for human-facing flash plans and errors.
    pub(crate) fn describe(&self) -> String {
        let model = self.board_model();
        let name = model.name().unwrap_or("unknown");
        match &self.pci_bdf {
            Some(bdf) => format!("{name} ({:04x}:{:04x}), PCI {bdf}", self.subsys_vendor, self.subsys_device),
            None => format!("{name} ({:04x}:{:04x})", self.subsys_vendor, self.subsys_device),
        }
    }

    /// Refuses embedded controllers (`P410i`, `P711m`, `P712m`) unless `embedded == EmbeddedPolicy::Allow`.
    pub(crate) fn check_embedded(&self, embedded: EmbeddedPolicy) -> Result<(), ClientError> {
        if embedded == EmbeddedPolicy::Refuse && is_guarded_embedded_board(self.board_model()) {
            return Err(ClientError::EmbeddedController { board: self.describe() });
        }
        Ok(())
    }
}

/// The commands of the flash as the firmware has them, without any check of the bank.
pub(crate) trait FlashBackend {
    /// Returns the board identity (subsystem IDs and optional PCI BDF) for safety guards and flash plans.
    fn board_identity(&mut self) -> Result<FlashBoardIdentity, ClientError>;

    /// Runs `FLASH_INFO`.
    fn flash_info(&mut self) -> Result<FlashInfoData, ClientError>;

    /// Fills `out`, 1 to [`SECTOR_SIZE`] bytes, with one `FLASH_READ`.
    fn read_flash_chunk(&mut self, offset: u32, out: &mut [u8]) -> Result<(), ClientError>;

    /// Writes one sector with `FLASH_WRITE_SECTOR`; the firmware compares it.
    ///
    /// # Errors
    ///
    /// [`ClientError::Flash`] when the sector does not hold the data; its content is not defined then.
    fn write_flash_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> Result<(), ClientError>;

    /// Runs `FLASH_SWITCH_BANK`; [`switch_bank_checked`] is the command for the human.
    fn switch_bank_raw(&mut self, target: FlashBank) -> Result<(), ClientError>;
}

/// Reads the bytes a sector at a time.
pub(crate) fn read_flash_range(backend: &mut impl FlashBackend, range: FlashRange) -> Result<Vec<u8>, ClientError> {
    let mut bytes = vec![0; range.len() as usize];
    let step = SECTOR_SIZE as usize;
    for (chunk, offset) in bytes.chunks_mut(step).zip((range.offset()..).step_by(step)) {
        backend.read_flash_chunk(offset, chunk)?;
    }
    Ok(bytes)
}

/// Selects the bank of the next start after checking the embedded-controller guard and re-reading `FLASH_INFO` to
/// confirm target bank validity, then reads the choice back.
///
/// # Errors
///
/// [`ClientError::EmbeddedController`] when targeting an embedded board without `--allow-embedded`,
/// [`ClientError::EmptyBank`] when the bank has no valid image, [`ClientError::BankNotSwitched`] when the selector has
/// not changed.
pub(crate) fn switch_bank_checked(
    backend: &mut impl FlashBackend,
    target: FlashBank,
    embedded: EmbeddedPolicy,
) -> Result<(), ClientError> {
    backend.board_identity()?.check_embedded(embedded)?;
    let info = backend.flash_info()?;
    let is_valid = match target {
        FlashBank::First => info.bank1_valid,
        FlashBank::Second => info.bank2_valid,
    };
    if is_valid != 1 {
        return Err(ClientError::EmptyBank(target));
    }
    backend.switch_bank_raw(target)?;
    let active = backend.flash_info()?.active_bank;
    if active == target as u8 { Ok(()) } else { Err(ClientError::BankNotSwitched { target, active }) }
}

/// Checks the status of a command of the flash and names the failure of the chip.
///
/// # Errors
///
/// [`ClientError::Flash`] for a failure of the chip, [`ClientError::Command`] for any other,
/// [`ClientError::UnknownStatus`] for a status the protocol does not have.
pub(crate) fn decode_flash_status(opcode: Opcode, raw_status: u16, detail: u32) -> Result<(), ClientError> {
    let Some(code) = StatusCode::from_raw(raw_status) else {
        return Err(ClientError::UnknownStatus { opcode, status: raw_status, detail });
    };
    match (code, FlashFault::from_detail(detail)) {
        (StatusCode::Ok, _) => Ok(()),
        (StatusCode::DeviceError, Some((fault, offset))) => Err(ClientError::Flash { fault, offset }),
        _ => Err(ClientError::Command { opcode, code, detail }),
    }
}

impl<T: BarTransport> Client<T> {
    /// Returns the board by the table of the firmware.
    fn board_identity(&self) -> FlashBoardIdentity {
        FlashBoardIdentity {
            subsys_vendor: self.table.subsys_vendor,
            subsys_device: self.table.subsys_device,
            pci_bdf: self.pci_bdf.clone(),
        }
    }

    /// Selects the bank of the next start through the registers and the table alone: without a queue, without DMA and in
    /// every state of the firmware, a fault among them. Queues that work are stopped.
    ///
    /// # Errors
    ///
    /// [`ClientError::EmbeddedController`] and [`ClientError::NoEmergencySwitch`] before the first write,
    /// [`ClientError::DoorbellTimeout`] when the firmware does not answer, [`ClientError::EmergencySwitch`] when it has
    /// not selected the bank.
    pub(crate) fn emergency_switch_bank(
        &mut self,
        target: FlashBank,
        embedded: EmbeddedPolicy,
    ) -> Result<u32, ClientError> {
        self.board_identity().check_embedded(embedded)?;
        if !Capabilities::from_raw(self.table.capabilities).contains(Capabilities::EMERGENCY_BANK_SWITCH) {
            return Err(ClientError::NoEmergencySwitch);
        }
        // The magic comes last, so it never stands next to the bank of an older request.
        self.write_emergency_request([
            (offset_of!(CfgTable, emergency_bank), target as u32),
            (offset_of!(CfgTable, emergency_magic), EMERGENCY_SWITCH_MAGIC),
        ]);
        let answered = self.ring_doorbell(regs::DB_EMERGENCY_SWITCH_BANK, EMERGENCY_SWITCH_LIMIT);
        // Without the magic a stray doorbell selects nothing.
        self.write_emergency_request([
            (offset_of!(CfgTable, emergency_magic), 0),
            (offset_of!(CfgTable, emergency_bank), 0),
        ]);
        answered?;
        let last_error = self.transport.read32(self.table_offset + offset_of!(CfgTable, last_error) as u32);
        let fw_state = self.transport.read32(regs::SCRATCHPAD);
        match last_error {
            0 => Ok(fw_state),
            code => Err(ClientError::EmergencySwitch(code)),
        }
    }

    /// Writes the words of the table at the offsets, in their order.
    fn write_emergency_request(&mut self, words: [(usize, u32); 2]) {
        for (field, value) in words {
            self.transport.write32(self.table_offset + field as u32, value);
        }
    }
}

impl<T: BarTransport> FlashBackend for Session<T> {
    fn board_identity(&mut self) -> Result<FlashBoardIdentity, ClientError> {
        Ok(self.client.board_identity())
    }

    fn flash_info(&mut self) -> Result<FlashInfoData, ClientError> {
        self.require(Capabilities::FLASH_OPS, Opcode::FlashInfo)?;
        let data = self.read_from_controller(Opcode::FlashInfo)?;
        Ok(FlashInfoData::from_bytes(&data))
    }

    fn read_flash_chunk(&mut self, offset: u32, out: &mut [u8]) -> Result<(), ClientError> {
        self.require(Capabilities::FLASH_OPS, Opcode::FlashRead)?;
        let buffer = self.sector_buffer()?;
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::FromDevice).raw(),
            data_len: out.len() as u32,
            sgl_addr: buffer.iova(),
            cmd: FlashRwParams { offset, ..FlashRwParams::zeroed() }.to_bytes(),
            ..Sqe::zeroed()
        };
        check_length(&self.run(sqe, Opcode::FlashRead)?)?;
        self.client.transport.read_dma(buffer, 0, out);
        Ok(())
    }

    fn write_flash_sector(&mut self, offset: u32, data: &[u8; SECTOR_SIZE as usize]) -> Result<(), ClientError> {
        self.require(Capabilities::FLASH_OPS, Opcode::FlashWriteSector)?;
        let buffer = self.sector_buffer()?;
        self.client.transport.write_dma(buffer, 0, data);
        let sqe = Sqe {
            flags: SqeFlags::new(Direction::ToDevice).raw(),
            data_len: SECTOR_SIZE,
            sgl_addr: buffer.iova(),
            cmd: FlashRwParams { offset, ..FlashRwParams::zeroed() }.to_bytes(),
            ..Sqe::zeroed()
        };
        self.run_flash_write(sqe, Opcode::FlashWriteSector)
    }

    fn switch_bank_raw(&mut self, target: FlashBank) -> Result<(), ClientError> {
        self.require(Capabilities::FLASH_OPS, Opcode::FlashSwitchBank)?;
        let params = FlashSwitchParams { target_bank: target as u8, magic: SWITCH_MAGIC, reserved: [0; 28] };
        let sqe = Sqe { flags: SqeFlags::new(Direction::None).raw(), cmd: params.to_bytes(), ..Sqe::zeroed() };
        self.run_flash_write(sqe, Opcode::FlashSwitchBank)
    }
}

impl<T: BarTransport> Session<T> {
    /// Runs a command that changes the flash and names the failure of the chip.
    fn run_flash_write(&mut self, sqe: Sqe, opcode: Opcode) -> Result<(), ClientError> {
        let (cqe, code) = self.execute(sqe, opcode)?;
        decode_flash_status(opcode, code as u16, cqe.detail)
    }

    fn sector_buffer(&mut self) -> Result<DmaBuffer, ClientError> {
        let buffer = match self.sector {
            Some(buffer) => buffer,
            None => self.client.transport.alloc_dma(SECTOR_SIZE as usize)?,
        };
        self.sector = Some(buffer);
        Ok(buffer)
    }
}
