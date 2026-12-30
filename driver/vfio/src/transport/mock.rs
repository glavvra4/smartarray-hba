//! A card for the tests: BAR0, the firmware behind it and the memory of the host.
//!
//! The firmware checks what the client writes with the functions of the protocol crate, and panics on what a real one
//! would have to refuse.

use std::cell::{Ref, RefCell, RefMut};
use std::rc::Rc;
use std::time::Duration;

use pm8011_image::checksum::sum8;
use pm8011_proto::cfg::{Capabilities, CfgTable, IdentifyData, QueueDesc, SIGNATURE};
use pm8011_proto::crc32::crc32;
use pm8011_proto::flash::{EmergencySwitchError, FlashBank, FlashInfoData, FlashRwParams, FlashSwitchParams};
use pm8011_proto::queue::{CqCursor, Cqe, Opcode, RingState, Sqe, SqeFlags, StatusCode};
use pm8011_proto::regs::{self, DoorbellWord};
use pm8011_proto::sas::{
    LinkRate, NO_HANDLE, NO_PORT, PhyControlCmd, PhyInfoEntry, PhyInfoTable, PhyProtocol, SspExecCmd, StpExecCmd,
    TargetEntry, TargetListDetail, TargetListHeader, TargetResetCmd,
};

use super::{BarTransport, DmaBuffer, TransportError};
use crate::bmic::mock::image;

const TABLE_OFFSET: u32 = 0x1000;
/// The place of the log and its size.
const LOG_OFFSET: u32 = 0x2000;
const LOG_SIZE: usize = 0x2000;
/// The size of a bank of the flash and the offset of the selector.
const BANK: usize = 0x40_0000;
const SECTOR: usize = 0x1_0000;
const READY: u32 = 0x504d_0002;
const RUNNING: u32 = 0x504d_0003;
/// The distance between the addresses of two buffers.
const BUFFER_STEP: u64 = 0x100_0000;

/// What goes wrong on the card.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Fault {
    /// Nothing.
    None,
    /// The firmware does not clear the bits of the doorbell.
    StuckDoorbell,
    /// The firmware refuses every configuration with the code 3.
    RefuseConfig,
    /// The firmware completes no command.
    Silent,
    /// A completion has the tag of another command.
    WrongTag,
    /// The firmware reads the buffer of `ECHO_DMA` with an error.
    EchoRead,
    /// The firmware loses the byte 300 on the way back.
    EchoWrite,
    /// The checksum of IDENTIFY DEVICE is wrong.
    IdentifyChecksum,
    /// The disk sends 4 bytes less.
    ShortData,
    /// Both disks answer with an error.
    DiskError,
    /// The first sector written to the flash reads back different.
    FlashWrite,
    /// The selector of the bank does not change, though the command succeeds.
    StuckSelector,
}

#[derive(Debug)]
struct Engine {
    queue: QueueDesc,
    ring: RingState,
    cursor: CqCursor,
}

/// The state of the card, which a test changes and looks at.
#[derive(Debug)]
pub(crate) struct Card {
    pub(crate) bar_len: u64,
    pub(crate) scratchpad: u32,
    pub(crate) ctcfg: u32,
    pub(crate) ctmem: u32,
    pub(crate) table: CfgTable,
    pub(crate) fault: Fault,
    /// After so many pauses the firmware is ready.
    pub(crate) boot_pauses: u32,
    /// Every write to BAR0: the offset and the value.
    pub(crate) writes: Vec<(u32, u32)>,
    /// Every command the firmware has got.
    pub(crate) commands: Vec<Sqe>,
    pub(crate) is_dma_enabled: bool,
    pub(crate) paused: Duration,
    /// The bytes of BAR0 from `0x2000`, where the log lies; zeros when there is none.
    pub(crate) log: Vec<u8>,
    /// The flash, empty on a card without its commands.
    pub(crate) flash: Vec<u8>,
    /// The bank the firmware has started from.
    booted_bank: u8,
    doorbell: u32,
    memory: Vec<Vec<u8>>,
    engine: Option<Engine>,
}

/// The transport of a [`Card`]. A clone is the same card, so a test keeps one.
#[derive(Debug, Clone)]
pub(crate) struct MockDevice(Rc<RefCell<Card>>);

impl MockDevice {
    /// Returns a P212 with the firmware PM8011-HBA, a SATA disk on the PHY 0 and a SAS disk on the PHY 1.
    pub(crate) fn new() -> Self {
        let table = CfgTable {
            signature: SIGNATURE,
            proto_major: 1,
            fw_version: 0x0102_0003,
            asic_rev: 2,
            // DMA_64BIT, ECHO_DMA, SAS_STP and SAS_SSP
            capabilities: 0x1d,
            max_queues: 4,
            max_queue_depth: 64,
            max_sgl_entries: 64,
            max_phys: 8,
            max_transfer_bytes: 0x2_0000,
            heartbeat: 7,
            subsys_vendor: 0x103c,
            subsys_device: 0x3241,
            board_id: 1,
            ..CfgTable::zeroed()
        };
        Self(Rc::new(RefCell::new(Card {
            bar_len: 0x10_0000,
            scratchpad: READY,
            ctcfg: 0x10,
            ctmem: TABLE_OFFSET,
            table,
            fault: Fault::None,
            boot_pauses: 0,
            writes: Vec::new(),
            commands: Vec::new(),
            is_dma_enabled: false,
            paused: Duration::ZERO,
            log: vec![0; LOG_SIZE],
            flash: Vec::new(),
            booted_bank: 0,
            doorbell: 0,
            memory: Vec::new(),
            engine: None,
        })))
    }

    /// Returns a card with protocol 1.3 and `Capabilities::EXPANDER` enabled.
    pub(crate) fn with_expander() -> Self {
        let device = Self::new();
        {
            let mut card = device.card_mut();
            card.table.proto_minor = 3;
            card.table.capabilities |= Capabilities::EXPANDER.raw();
        }
        device
    }

    /// Returns a card with the version 1.1 of the protocol that has started from the bank and waits for the microcode.
    /// Both banks have the synthetic image.
    pub(crate) fn autonomous(booted_bank: u8) -> Self {
        let device = Self::new();
        let mut card = device.card_mut();
        card.table.proto_minor = 1;
        // DMA_64BIT, ECHO_DMA, LOG_RING, LOAD_WCS and FLASH_OPS
        card.table.capabilities = 0x385;
        (card.table.log_offset, card.table.log_size) = (LOG_OFFSET, LOG_SIZE as u32);
        card.flash = [image(), image()].concat();
        card.flash[BANK..BANK + SECTOR].fill(0xff);
        card.flash[BANK] = booted_bank;
        card.booted_bank = booted_bank;
        drop(card);
        device
    }

    /// Puts a log into BAR0: the text, the position of the next byte and the flags.
    pub(crate) fn set_log(&self, text: &[u8], write_pos: u32, flags: u32) {
        let mut card = self.card_mut();
        card.log[..4].copy_from_slice(b"LOG1");
        card.log[4..8].copy_from_slice(&0x1ff0_u32.to_le_bytes());
        card.log[8..12].copy_from_slice(&write_pos.to_le_bytes());
        card.log[12..16].copy_from_slice(&flags.to_le_bytes());
        card.log[16..16 + text.len()].copy_from_slice(text);
    }

    /// Returns a card with the stock firmware.
    pub(crate) fn stock() -> Self {
        let device = Self::new();
        device.card_mut().scratchpad = 0xffff_0000;
        device.card_mut().table.signature = *b"CISS\x04\0\0\0";
        device
    }

    /// Returns a card where the thing goes wrong.
    pub(crate) fn with_fault(fault: Fault) -> Self {
        let device = Self::new();
        device.card_mut().fault = fault;
        device
    }

    pub(crate) fn card(&self) -> Ref<'_, Card> {
        self.0.borrow()
    }

    pub(crate) fn card_mut(&self) -> RefMut<'_, Card> {
        self.0.borrow_mut()
    }
}

impl BarTransport for MockDevice {
    fn bar_len(&self) -> u64 {
        self.card().bar_len
    }

    fn read32(&mut self, offset: u32) -> u32 {
        self.card().read_register(offset)
    }

    fn write32(&mut self, offset: u32, value: u32) {
        self.card_mut().write_register(offset, value);
    }

    fn enable_dma(&mut self) -> Result<(), TransportError> {
        self.card_mut().is_dma_enabled = true;
        Ok(())
    }

    fn alloc_dma(&mut self, len: usize) -> Result<DmaBuffer, TransportError> {
        let mut card = self.card_mut();
        card.memory.push(vec![0; len]);
        let index = card.memory.len() - 1;
        Ok(DmaBuffer { index, iova: (index as u64 + 1) * BUFFER_STEP })
    }

    fn read_dma(&self, buffer: DmaBuffer, offset: usize, out: &mut [u8]) {
        out.copy_from_slice(&self.card().memory[buffer.index][offset..][..out.len()]);
    }

    fn write_dma(&mut self, buffer: DmaBuffer, offset: usize, bytes: &[u8]) {
        self.card_mut().memory[buffer.index][offset..][..bytes.len()].copy_from_slice(bytes);
    }

    fn pause(&mut self, time: Duration) {
        let mut card = self.card_mut();
        card.paused += time;
        if card.boot_pauses > 0 {
            card.boot_pauses -= 1;
            if card.boot_pauses == 0 {
                card.scratchpad = READY;
            }
        }
    }
}

impl Card {
    fn read_register(&self, offset: u32) -> u32 {
        match offset {
            regs::INBOUND_DOORBELL => self.doorbell,
            regs::SCRATCHPAD => self.scratchpad,
            regs::CTCFG_OFFSET => self.ctcfg,
            regs::CTMEM_OFFSET => self.ctmem,
            LOG_OFFSET..0x4000 if !self.is_in_table(offset) => word(&self.log, (offset - LOG_OFFSET) as usize),
            _ => word(&self.table.to_bytes(), self.table_index(offset)),
        }
    }

    fn is_in_table(&self, offset: u32) -> bool {
        (offset.wrapping_sub(self.ctmem) as usize) < CfgTable::SIZE
    }

    fn write_register(&mut self, offset: u32, value: u32) {
        self.writes.push((offset, value));
        match offset {
            regs::INBOUND_DOORBELL if self.fault == Fault::StuckDoorbell => self.doorbell = value,
            regs::INBOUND_DOORBELL if value == regs::DB_CFG_COMMIT => self.commit(),
            regs::INBOUND_DOORBELL if value == regs::DB_SOFT_RESET => {
                self.engine = None;
                self.scratchpad = READY;
            }
            regs::INBOUND_DOORBELL if value == regs::DB_EMERGENCY_SWITCH_BANK => {
                self.table.last_error = self.emergency_switch();
            }
            regs::INBOUND_POST_Q => self.run_queue(value),
            regs::OUTBOUND_INTR_MASK => assert_eq!(value, regs::INTR_MASK),
            _ => {
                let at = self.table_index(offset);
                assert!(at >= 0x80, "a write to the half of the firmware at {at:#x}");
                let mut raw = self.table.to_bytes();
                raw[at..at + 4].copy_from_slice(&value.to_le_bytes());
                self.table = CfgTable::from_bytes(&raw);
            }
        }
    }

    /// Returns the place in the table of an aligned word. Panics on another offset.
    fn table_index(&self, offset: u32) -> usize {
        let index = offset.wrapping_sub(self.ctmem) as usize;
        assert!(index < CfgTable::SIZE && index.is_multiple_of(4), "an access to BAR0 at {offset:#x}");
        index
    }

    fn commit(&mut self) {
        if self.fault == Fault::RefuseConfig {
            self.table.last_error = 3;
            return;
        }
        assert!(self.is_dma_enabled, "the configuration is committed before the DMA is enabled");
        let Ok(config) = self.table.host_config() else { panic!("a wrong configuration: {:?}", self.table) };
        let queue = QueueDesc::from_bytes(&self.fetch(config.queue_desc_addr()));
        assert_eq!(config.check_queue(&queue), Ok(()));
        assert_eq!((config.num_queues(), queue.flags), (1, QueueDesc::ENABLE));
        let depth = config.depth();
        self.engine = Some(Engine { queue, ring: RingState::new(depth), cursor: CqCursor::new(depth) });
        self.scratchpad = RUNNING;
    }

    /// Selects the bank of the table and returns the value of `last_error`.
    fn emergency_switch(&mut self) -> u32 {
        let Ok(target) = self.table.emergency_target() else { panic!("a wrong request: {:?}", self.table) };
        let info = self.flash_info();
        let is_valid = match target {
            FlashBank::First => info.bank1_valid,
            FlashBank::Second => info.bank2_valid,
        };
        if is_valid != 1 {
            return EmergencySwitchError::NoImage as u32;
        }
        self.flash[BANK] = target as u8;
        0
    }

    /// Returns the buffer and the offset in it of an address of the DMA.
    fn locate(address: u64) -> (usize, usize) {
        assert!(address >= BUFFER_STEP, "a DMA to {address:#x}");
        ((address / BUFFER_STEP) as usize - 1, (address % BUFFER_STEP) as usize)
    }

    fn load(&self, address: u64, len: usize) -> Vec<u8> {
        let (index, offset) = Self::locate(address);
        self.memory[index][offset..][..len].to_vec()
    }

    fn fetch<const N: usize>(&self, address: u64) -> [u8; N] {
        let mut raw = [0; N];
        raw.copy_from_slice(&self.load(address, N));
        raw
    }

    fn store(&mut self, address: u64, bytes: &[u8]) {
        let (index, offset) = Self::locate(address);
        self.memory[index][offset..][..bytes.len()].copy_from_slice(bytes);
    }

    fn run_queue(&mut self, raw: u32) {
        let Some(word) = DoorbellWord::decode(raw) else { panic!("a wrong doorbell word: {raw:#010x}") };
        let Some(mut engine) = self.engine.take() else { panic!("a command for a queue that is stopped") };
        assert_eq!(word.queue_id(), 0);
        assert_eq!(engine.ring.set_tail(word.sq_tail()), Ok(()));
        while let Some(slot) = engine.ring.pop() {
            let sqe = Sqe::from_bytes(&self.fetch(engine.queue.sq_dma_addr + u64::from(slot) * 64));
            self.commands.push(sqe.clone());
            if self.fault == Fault::Silent {
                continue;
            }
            let (code, residual, detail) = self.execute(&sqe);
            let tag = if self.fault == Fault::WrongTag { sqe.tag + 1 } else { sqe.tag };
            let status = Cqe::encode_status(code, engine.cursor.phase());
            let cqe = Cqe { tag, sq_head: engine.ring.head(), status, residual, detail };
            self.store(engine.queue.cq_dma_addr + u64::from(engine.cursor.index()) * 16, &cqe.to_bytes());
            engine.cursor.advance();
        }
        self.engine = Some(engine);
    }

    /// Runs a command. Returns its code, the residual and the detail.
    fn execute(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        assert!(SqeFlags::from_raw(sqe.flags).is_some_and(|flags| !flags.is_sgl_indirect() && !flags.is_ncq()));
        match Opcode::from_raw(sqe.opcode) {
            Some(Opcode::Nop) => (StatusCode::Ok, 0, 0),
            Some(Opcode::IdentifyController) => {
                assert_eq!((sqe.flags, sqe.data_len), (2, 256));
                self.store(sqe.sgl_addr, &controller().to_bytes());
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::EchoDma) => (StatusCode::Ok, self.echo(sqe), 0),
            Some(Opcode::PhyInfo) => {
                assert_eq!((sqe.flags, sqe.data_len), (2, 512));
                self.store(sqe.sgl_addr, &phys().to_bytes());
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::PhyControl) => {
                assert!(PhyControlCmd::from_bytes(&sqe.cmd).is_valid());
                assert_eq!((sqe.flags, sqe.data_len), (0, 0));
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::TargetList) => self.run_target_list(sqe),
            Some(Opcode::TargetReset) => {
                assert!(TargetResetCmd::from_bytes(&sqe.cmd).is_valid());
                assert_eq!((sqe.flags, sqe.data_len), (0, 0));
                assert!((8..=255).contains(&sqe.target_id), "invalid target handle {}", sqe.target_id);
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::StpExec) => self.run_sata(sqe),
            Some(Opcode::SspExec) => self.run_sas(sqe),
            Some(Opcode::LoadWcs) => {
                assert_eq!((sqe.flags, sqe.data_len, sqe.cmd), (1, 2048, [0; 32]));
                // SAS_STP and SAS_SSP
                self.table.capabilities |= 0x18;
                (StatusCode::Ok, crc32(&self.load(sqe.sgl_addr, 2048)), 0)
            }
            Some(Opcode::FlashInfo) => {
                assert_eq!((sqe.flags, sqe.data_len), (2, 64));
                self.store(sqe.sgl_addr, &self.flash_info().to_bytes());
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::FlashRead) => {
                assert!(sqe.flags == 2 && (1..=SECTOR as u32).contains(&sqe.data_len));
                let start = FlashRwParams::from_bytes(&sqe.cmd).offset as usize;
                let data = self.flash[start..start + sqe.data_len as usize].to_vec();
                self.store(sqe.sgl_addr, &data);
                (StatusCode::Ok, 0, 0)
            }
            Some(Opcode::FlashWriteSector) => self.write_sector(sqe),
            Some(Opcode::FlashSwitchBank) => self.switch_bank(sqe),
            _ => (StatusCode::InvalidOpcode, 0, 0),
        }
    }

    /// Returns what `FLASH_INFO` tells about the flash.
    pub(crate) fn flash_info(&self) -> FlashInfoData {
        let is_valid = |base: usize| {
            let data = &self.flash[base + 0x1_0000..base + 0x39_0000];
            u8::from(data.starts_with(b"SANDMAN") && sum8(data) == 0)
        };
        let active = self.flash[BANK];
        let mut info = FlashInfoData {
            manuf_id: 0xc2,
            device_id: 0x22cb,
            total_size: 0x80_0000,
            sector_size: 0x1_0000,
            bank_size: 0x40_0000,
            active_bank: if matches!(active, 1 | 2) { active } else { 0 },
            booted_bank: self.booted_bank,
            bank1_valid: is_valid(0),
            bank2_valid: is_valid(BANK),
            ..FlashInfoData::zeroed()
        };
        info.bank1_header.copy_from_slice(&self.flash[SECTOR..SECTOR + 20]);
        info.bank2_header.copy_from_slice(&self.flash[BANK + SECTOR..BANK + SECTOR + 20]);
        info
    }

    fn write_sector(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        assert_eq!((sqe.flags, sqe.data_len), (1, 0x1_0000));
        let start = FlashRwParams::from_bytes(&sqe.cmd).offset as usize;
        assert!(start.is_multiple_of(SECTOR) && start != 0 && start != BANK, "a write of the sector {start:#x}");
        assert_eq!(self.flash[BANK], self.booted_bank);
        assert_ne!(start / BANK + 1, usize::from(self.booted_bank), "a write of the bank that runs");
        if self.fault == Fault::FlashWrite {
            return (StatusCode::DeviceError, 0, 0x0300_0000 | start as u32);
        }
        let data = self.load(sqe.sgl_addr, SECTOR);
        self.flash[start..start + SECTOR].copy_from_slice(&data);
        (StatusCode::Ok, 0, 0)
    }

    fn switch_bank(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        let params = FlashSwitchParams::from_bytes(&sqe.cmd);
        assert_eq!((sqe.flags, sqe.data_len, params.magic, params.reserved), (0, 0, *b"SWB", [0; 28]));
        assert!(matches!(params.target_bank, 1 | 2));
        if self.fault != Fault::StuckSelector {
            self.flash[BANK] = params.target_bank;
        }
        (StatusCode::Ok, 0, 0)
    }

    /// Copies the data and returns its CRC-32.
    fn echo(&mut self, sqe: &Sqe) -> u32 {
        assert_eq!((sqe.flags, sqe.cmd), (3, [0; 32]));
        let mut data = self.load(sqe.sgl_addr, sqe.data_len as usize);
        if self.fault == Fault::EchoRead {
            data[0] ^= 1;
        }
        let crc = crc32(&data);
        if self.fault == Fault::EchoWrite {
            // What the host has put into the target stays there.
            self.store(sqe.aux_addr, &data[..300]);
            self.store(sqe.aux_addr + 301, &data[301..]);
        } else {
            self.store(sqe.aux_addr, &data);
        }
        crc
    }

    fn run_target_list(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        assert_eq!(sqe.flags, 2);
        assert!(sqe.data_len as usize >= TargetListHeader::SIZE);
        let entries = [
            TargetEntry {
                itct_handle: 10,
                protocol: PhyProtocol::SasExpander as u8,
                link_rate: LinkRate::Gen3 as u8,
                port_id: 0,
                parent_phy_mask: 0x0f,
                expander_phy_id: 0,
                flags: TargetEntry::DIRECT_ATTACH,
                sas_addr: 0x5001_4380_aaaa_bbbb,
                parent_sas_addr: 0,
                parent_handle: NO_HANDLE,
                reserved: [0; 6],
            },
            TargetEntry {
                itct_handle: 11,
                protocol: PhyProtocol::SasSsp as u8,
                link_rate: LinkRate::Gen2 as u8,
                port_id: 0,
                parent_phy_mask: 0x0f,
                expander_phy_id: 7,
                flags: TargetEntry::BEHIND_EXPANDER,
                sas_addr: 0x5000_c500_1234_5678,
                parent_sas_addr: 0x5001_4380_aaaa_bbbb,
                parent_handle: 10,
                reserved: [0; 6],
            },
            TargetEntry {
                itct_handle: 12,
                protocol: PhyProtocol::Sata as u8,
                link_rate: LinkRate::Gen3 as u8,
                port_id: 0,
                parent_phy_mask: 0x0f,
                expander_phy_id: 8,
                flags: TargetEntry::BEHIND_EXPANDER | TargetEntry::NCQ_CAPABLE,
                sas_addr: 0x5001_4380_aaaa_bb08,
                parent_sas_addr: 0x5001_4380_aaaa_bbbb,
                parent_handle: 10,
                reserved: [0; 6],
            },
        ];
        let hdr = TargetListHeader {
            count: entries.len() as u16,
            total_targets: entries.len() as u16,
            generation: 3,
            flags: 0,
            reserved: 0,
        };
        let mut raw = Vec::with_capacity(TargetListHeader::SIZE + entries.len() * TargetEntry::SIZE);
        raw.extend_from_slice(&hdr.to_bytes());
        for entry in &entries {
            raw.extend_from_slice(&entry.to_bytes());
        }
        let written = raw.len().min(sqe.data_len as usize);
        self.store(sqe.sgl_addr, &raw[..written]);
        let residual = if self.fault == Fault::ShortData { sqe.data_len } else { sqe.data_len - written as u32 };
        let detail = TargetListDetail { count: hdr.count, total_targets: hdr.total_targets }.to_raw();
        (StatusCode::Ok, residual, detail)
    }

    fn run_sata(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        let cmd = StpExecCmd::from_bytes(&sqe.cmd);
        assert!(cmd.is_valid());
        assert_eq!((sqe.flags, sqe.data_len, cmd.protocol), (2, 512, 5));
        assert_eq!(cmd.fis[..3], [0x27, 0x80, 0xec]);
        if !matches!(sqe.target_id, 0 | 12) {
            return (StatusCode::LinkDown, 0, 0);
        }
        if self.fault == Fault::DiskError {
            // ERR and ABRT, with a FIS of 20 bytes
            self.store(sqe.aux_addr, &[0x34, 0x40, 0x51, 0x04]);
            return (StatusCode::DeviceError, 512, 0x0014_0451);
        }
        let mut data = sata_disk();
        if self.fault == Fault::IdentifyChecksum {
            data[511] ^= 1;
        }
        self.store(sqe.sgl_addr, &data);
        (StatusCode::Ok, self.disk_residual(), 0)
    }

    fn run_sas(&mut self, sqe: &Sqe) -> (StatusCode, u32, u32) {
        let cmd = SspExecCmd::from_bytes(&sqe.cmd);
        assert!(cmd.is_valid());
        assert_eq!((sqe.flags, sqe.data_len, cmd.aux_len), (2, 36, 256));
        assert_eq!((cmd.lun, cmd.cdb_len, &cmd.cdb[..6]), ([0; 8], 6, &[0x12, 0, 0, 0, 36, 0][..]));
        if !matches!(sqe.target_id, 1 | 11) {
            return (StatusCode::LinkDown, 0, 0);
        }
        if self.fault == Fault::DiskError {
            // CHECK CONDITION with 4 bytes of sense data
            self.store(sqe.aux_addr, &[0x72, 0x05, 0x20, 0x00]);
            return (StatusCode::DeviceError, 36, 0x0002_0402);
        }
        self.store(sqe.sgl_addr, b"\x00\x00\x06\x12\x1f\x00\x00\x02HP      EG0300FARTT     HPD6");
        (StatusCode::Ok, self.disk_residual(), 0)
    }

    fn disk_residual(&self) -> u32 {
        if self.fault == Fault::ShortData { 4 } else { 0 }
    }
}

/// Returns the little-endian word at the place.
fn word(bytes: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([bytes[at], bytes[at + 1], bytes[at + 2], bytes[at + 3]])
}

fn controller() -> IdentifyData {
    let mut data = IdentifyData {
        proto_major: 1,
        fw_version: 0x0102_0003,
        ddr_size_mib: 256,
        sas_wwn: 0x5001_4380_1234_5670,
        phy_present_mask: 0xff,
        phy_enabled_mask: 0x0f,
        ..IdentifyData::zeroed()
    };
    data.model[..16].copy_from_slice(b"Smart Array P212");
    // A control sequence, which must not reach the terminal
    data.fw_build[..6].copy_from_slice(b"v1\x1b[2J");
    data
}

fn phys() -> PhyInfoTable {
    let mut table = PhyInfoTable::zeroed();
    for (number, entry) in (0..).zip(&mut table.entries) {
        entry.phy_id = number;
        entry.link_state = 1;
        entry.flags = PhyInfoEntry::PRESENT | PhyInfoEntry::ENABLED;
        entry.itct_handle = 0xffff;
        entry.port_id = NO_PORT;
    }
    let sata = &mut table.entries[0];
    (sata.link_state, sata.link_rate, sata.protocol, sata.itct_handle) = (2, 0x0a, 1, 8);
    (sata.port_id, sata.port_phy_mask) = (0, 0x01);
    sata.invalid_dword_count = 3;
    let sas = &mut table.entries[1];
    (sas.link_state, sas.link_rate, sas.protocol, sas.itct_handle) = (2, 9, 2, 9);
    (sas.port_id, sas.port_phy_mask) = (1, 0x02);
    sas.attached_sas_addr = 0x5000_c500_1234_5678;
    table
}

/// Returns the data of IDENTIFY DEVICE. Each pair of characters is swapped, as on the wire.
fn sata_disk() -> [u8; 512] {
    let mut data = [0; 512];
    data[20..94].fill(b' ');
    data[20..28].copy_from_slice(b"DW1-32 4");
    data[46..54].copy_from_slice(b"280.A028");
    data[54..66].copy_from_slice(b"DW CDW04FEXR");
    // The sectors with LBA28, the support of LBA48 and the sectors with it
    data[120..124].copy_from_slice(&[0xff, 0xff, 0xff, 0x0f]);
    data[166..168].copy_from_slice(&[0x00, 0x04]);
    data[200..208].copy_from_slice(&[0xb0, 0xbe, 0xc0, 0xd1, 0x01, 0, 0, 0]);
    data[510] = 0xa5;
    data[511] = data.iter().fold(0_u8, |sum, byte| sum.wrapping_sub(*byte));
    data
}
