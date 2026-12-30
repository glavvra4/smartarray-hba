//! The commands to the disks from the ring of the host to the frames of the SAS block, which is a mock here.

extern crate std;

use std::boxed::Box;
use std::cell::{RefCell, RefMut};
use std::collections::{BTreeMap, VecDeque};
use std::rc::Rc;
use std::string::String;
use std::vec;
use std::vec::Vec;

use pm8011_boot::line::LineBuf;
use pm8011_pac::sas::{PhyId, PortId};
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::crc32::crc32;
use pm8011_proto::queue::{Cqe, Direction, SglEntry, Sqe, SqeFlags, StatusCode};
use pm8011_proto::regs::FwState;
use pm8011_proto::sas::{
    DfeState, LinkRate, NO_HANDLE, PhyProtocol, SmpExecCmd, SspExecCmd, SspTmfCmd, StpExecCmd, TargetEntry,
    TargetListDetail, TargetListHeader, TargetResetAction, TargetResetCmd, WCS_SIZE,
};

use super::{DESTINATION, Event, READY, Rig, SOURCE, async_event, cq_addr, echo, identify, identity, nop};
use crate::bus::TableWord;
use crate::identity::Identity;
use crate::sas::deferred::{DeferredTransport, SasSetup};
use crate::sas::dfe::DfeStatus;
use crate::sas::frame::{
    FrameHeader, FramePayload, IMQ_SMP_RESPONSE_STATUS, NCQ_LOG_SIZE, ReceivedFrame, RxFrameKind, Slot,
};
use crate::sas::iost::{IostEntry, IostTag};
use crate::sas::itct::{ItctEntry, ItctTag};
use crate::sas::phy::{LinkEvents, PhyCounters, SasHw, SasHwError, StuckSlot};
use crate::sas::sgl::SglList;
use crate::sas::transport::{SasMemory, SasTransport};
use crate::sas::wcs::{WcsError, WcsImage};

/// Locally assigned SAS address of the controller in tests (matches `hw/mod.rs`).
const LOCAL_SAS_ADDR: u64 = 0x3000_0000_8011_0001;
/// Bits 15:0 of the second word of the ITCT entries, as the `boot_cfg` of the P212 has them: not the default.
const ITCT_WORD1_LO: u16 = 0x0014;
/// Mock DDR physical address returned by `write_smp_body`.
const SMP_DDR_PHYS: u32 = 0x001b_0000;

/// The second buffer of the commands.
const ANSWER: u64 = 0x28_0000;
/// The error of a PHY whose transfers do not end.
const STUCK: SasHwError = SasHwError::Timeout("the transfers of a PHY");
/// The first FIS of a disk.
const SIGNATURE: [u8; 20] = [0x34, 0, 0x50, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0];
/// The FIS Set Device Bits of a disk whose queue has failed: the status 0x41 and the error 0x40.
const DEVICE_BITS: [u8; 8] = [0xa1, 0, 0x41, 0x40, 0, 0, 0, 0];
/// The element of a slot of a data descriptor.
const SLOT: u32 = 0x9_3000;

/// A step of the end of commands on a PHY that goes on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Transfers {
    /// The PHY starts no transfer.
    Pause(u8),
    /// The entry of a command was taken back.
    Take(u16),
    /// The PHY starts transfers again.
    Resume(u8),
    /// `ITCT+0x10` recovery bit was set or cleared.
    SetRecovery(bool),
    /// The state of a command whose time is over was logged.
    Diagnose { port: u8, phy: Option<u8>, itct: u16, iost: u16 },
}

/// A step of the start and of the end of a device, and what is done to a PHY in between.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LinkOp {
    /// The entry of the device was written.
    Install(u16),
    /// The PHY has got its port.
    Bind(u8),
    /// `PHY_RESET` has ended.
    Accept(u8),
    /// The events of a SAS device or an expander were enabled.
    SasEvents(u8),
    /// The transport of the PHY was reset.
    ResetTransport(u8),
    /// The open connections of the PHY have ended.
    Drain(u8),
    /// The connection of the PHY with a device was ended.
    Release { phy: u8, target: u16 },
    /// The PHY has lost its port.
    Unbind(u8),
}

/// A received frame as it lies in the memory of the hardware.
struct RxSlot {
    /// The first two words of the slot of the header.
    head: [u32; 2],
    /// The bytes at `hdr+0x2c`.
    prefix: [u8; 4],
    /// The bytes at `hdr+0x10`.
    inline: Vec<u8>,
    /// The buffer of the slot.
    buffer: Vec<u8>,
}

impl RxSlot {
    /// Both bits of the second word that say that the buffer holds a part of the frame.
    const HAS_BUFFER: u32 = 0xc000_0000;

    fn identify(frame: &[u8]) -> Self {
        let head = [(1 << 16) | frame.len() as u32, 0];
        Self { head, prefix: [0xee; 4], inline: frame.to_vec(), buffer: Vec::new() }
    }

    /// Returns the response of a SAS device, which is all in the buffer.
    fn ssp(response: &[u8]) -> Self {
        let head = [(1 << 16) | response.len() as u32, Self::HAS_BUFFER];
        Self { head, prefix: [0xee; 4], inline: Vec::new(), buffer: response.to_vec() }
    }

    /// Returns a FIS: its first four bytes are in the slot of the header, and there is no buffer without the others.
    fn sata(fis: &[u8]) -> Self {
        let (prefix, rest) = fis.split_first_chunk().unwrap();
        let head = [rest.len() as u32, if rest.is_empty() { 0 } else { Self::HAS_BUFFER }];
        Self { head, prefix: *prefix, inline: vec![0xee; 28], buffer: rest.to_vec() }
    }

    /// Returns what an expander sends: an SMP response or a FIS of a disk behind it. Both are split as a FIS is, and
    /// the bit 16 says that the link is a SAS one.
    fn expander(frame: &[u8]) -> Self {
        let slot = Self::sata(frame);
        Self { head: [slot.head[0] | (1 << 16), slot.head[1]], ..slot }
    }

    /// Returns the answer to a command: a FIS by its first byte, or the response of a SAS device.
    fn answer(frame: &[u8], is_behind_expander: bool) -> Self {
        match frame.first() {
            Some(0x34 | 0xa1) if is_behind_expander => Self::expander(frame),
            Some(0x34 | 0xa1) => Self::sata(frame),
            _ => Self::ssp(frame),
        }
    }
}

/// Phase ordering trace for reset verification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResetOp {
    Stop(u8),
    DrainEvent,
    Start(u8),
}

/// What the SAS block has been told and what it will answer.
struct Chip {
    set_up_result: Result<(), SasHwError>,
    /// The CRC-32 of the microcode of each setup.
    loaded: Vec<u32>,
    links: [Option<LinkRate>; 8],
    lost: [bool; 8],
    signal: [bool; 8],
    tries_6g: [bool; 8],
    broadcast: [bool; 8],
    receivers: [DfeStatus; 8],
    /// How many times the receivers were given the time for a step.
    receiver_polls: usize,
    /// The PHYs whose receivers were calibrated again, each with the number of all starts before that.
    recalibrations: Vec<(u8, usize)>,
    bdma_busy: [bool; 8],
    /// The starts of the PHYs with their rates.
    starts: Vec<(u8, u8)>,
    /// Lightweight OOB restarts (without `PHY_RESET`) triggered by `EVENT_SIGNAL`.
    oob_restarts: Vec<(u8, u8)>,
    /// What was done to the devices that have named themselves and to their PHYs, in order.
    link_ops: Vec<LinkOp>,
    hard_resets: Vec<u8>,
    /// The PHYs that have sent NOTIFY (ENABLE SPINUP), in order.
    notifies: Vec<u8>,
    reset_ops: Vec<ResetOp>,
    stop_result: Result<(), SasHwError>,
    /// How many times a PHY was stopped with a wait.
    stops: usize,
    /// Whether the transfers of a PHY end after a pause.
    pause_result: bool,
    /// What was done to transfers and entries of commands, in order.
    transfers: Vec<Transfers>,
    /// The marks of the recovery that the device has got.
    recovery: Vec<bool>,
    /// The slots of data descriptors by their elements, and those given back with the memory of their queue.
    slots: BTreeMap<u32, StuckSlot>,
    freed: Vec<(u32, u8)>,
    /// The lines of the log.
    lines: Vec<String>,
    send_result: Result<(), SasHwError>,
    /// The entries of the devices that are attached, by their handles.
    devices: BTreeMap<u16, [u32; 24]>,
    /// `hsst.phy_port[phy]` values (`1 << port` or `0`).
    phy_ports: [u32; 8],
    /// `P+0x3064` (`sata_itct`) values per PHY: the tag of a SATA or SAS device attached directly, 0 for an expander.
    sata_itct: [u16; 8],
    /// Last indirect SMP request body written to DDR.
    smp_tx_body: Vec<u8>,
    /// The entries of the commands and the bytes that were transferred.
    commands: BTreeMap<u16, [u32; 8]>,
    transferred: u32,
    transferred_by_iost: BTreeMap<u16, u32>,
    lists: BTreeMap<u16, Vec<u32>>,
    sent: Vec<(u8, Vec<u32>)>,
    events: VecDeque<[u32; 4]>,
    /// The received frames by the elements of their headers.
    frames: BTreeMap<u32, RxSlot>,
    log: [u8; NCQ_LOG_SIZE],
}

impl Chip {
    fn new() -> Self {
        Self {
            set_up_result: Ok(()),
            loaded: Vec::new(),
            links: [None; 8],
            lost: [false; 8],
            signal: [false; 8],
            tries_6g: [false; 8],
            broadcast: [false; 8],
            receivers: [DfeStatus::IDLE; 8],
            receiver_polls: 0,
            recalibrations: Vec::new(),
            bdma_busy: [false; 8],
            starts: Vec::new(),
            oob_restarts: Vec::new(),
            link_ops: Vec::new(),
            hard_resets: Vec::new(),
            notifies: Vec::new(),
            reset_ops: Vec::new(),
            stop_result: Ok(()),
            stops: 0,
            pause_result: true,
            transfers: Vec::new(),
            recovery: Vec::new(),
            slots: BTreeMap::new(),
            freed: Vec::new(),
            lines: Vec::new(),
            send_result: Ok(()),
            devices: BTreeMap::new(),
            phy_ports: [0; 8],
            sata_itct: [0; 8],
            smp_tx_body: Vec::new(),
            commands: BTreeMap::new(),
            transferred: 0,
            transferred_by_iost: BTreeMap::new(),
            lists: BTreeMap::new(),
            sent: Vec::new(),
            events: VecDeque::new(),
            frames: BTreeMap::new(),
            log: [0; NCQ_LOG_SIZE],
        }
    }
}

/// The hardware that the transport owns and the test looks into.
struct MockSasHw(Rc<RefCell<Chip>>);

impl MockSasHw {
    fn chip(&self) -> RefMut<'_, Chip> {
        self.0.borrow_mut()
    }
}

fn index(phy: PhyId) -> usize {
    usize::from(phy.number())
}

impl SasHw for MockSasHw {
    fn start_phy(&mut self, phy: PhyId, rates: u8) {
        self.chip().starts.push((phy.number(), rates));
        self.chip().reset_ops.push(ResetOp::Start(phy.number()));
    }

    fn restart_oob(&mut self, phy: PhyId, rates: u8) {
        self.chip().oob_restarts.push((phy.number(), rates));
    }

    fn stop_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        self.chip().links[index(phy)] = None;
        self.chip().stops += 1;
        self.chip().reset_ops.push(ResetOp::Stop(phy.number()));
        self.chip().stop_result
    }

    fn is_bdma_idle(&mut self, phy: PhyId) -> bool {
        let chip = self.chip();
        // A PHY without a link is one that was stopped, and its transfers go on as long as the stop fails.
        let is_stuck = chip.stop_result.is_err() && chip.links[index(phy)].is_none();
        !chip.bdma_busy[index(phy)] && !is_stuck
    }

    fn reset_phy_transport(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        self.chip().link_ops.push(LinkOp::ResetTransport(phy.number()));
        Ok(())
    }

    fn drain_expander_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        self.chip().link_ops.push(LinkOp::Drain(phy.number()));
        Ok(())
    }

    fn pause_phy_bdma(&mut self, phy: PhyId) -> bool {
        self.chip().transfers.push(Transfers::Pause(phy.number()));
        self.chip().pause_result
    }

    fn resume_phy_bdma(&mut self, phy: PhyId) {
        self.chip().transfers.push(Transfers::Resume(phy.number()));
    }

    fn send_hard_reset(&mut self, phy: PhyId) {
        self.chip().hard_resets.push(phy.number());
    }

    fn send_notify_enable_spinup(&mut self, phy: PhyId) {
        self.chip().notifies.push(phy.number());
    }

    fn take_link_events(&mut self, phy: PhyId) -> LinkEvents {
        let mut chip = self.chip();
        LinkEvents {
            is_lost: core::mem::take(&mut chip.lost[index(phy)]),
            has_signal: core::mem::take(&mut chip.signal[index(phy)]),
            tries_6g: core::mem::take(&mut chip.tries_6g[index(phy)]),
            has_broadcast: core::mem::take(&mut chip.broadcast[index(phy)]),
        }
    }

    fn poll_receivers(&mut self) {
        self.chip().receiver_polls += 1;
    }

    fn receiver_status(&self, phy: PhyId) -> DfeStatus {
        self.chip().receivers[index(phy)]
    }

    fn recalibrate_receiver(&mut self, phy: PhyId) {
        let mut chip = self.chip();
        let starts = chip.starts.len();
        chip.recalibrations.push((phy.number(), starts));
    }

    fn poll_link_rate(&mut self, phy: PhyId) -> Option<LinkRate> {
        self.chip().links[index(phy)]
    }

    fn accept_link(&mut self, phy: PhyId) {
        self.chip().link_ops.push(LinkOp::Accept(phy.number()));
    }

    fn enable_sas_events(&mut self, phy: PhyId) {
        self.chip().link_ops.push(LinkOp::SasEvents(phy.number()));
    }

    fn counters(&mut self, _phy: PhyId) -> Result<PhyCounters, SasHwError> {
        Ok(PhyCounters { invalid_dwords: 1, disparity_errors: 2, sync_losses: 3, failed_resets: 4 })
    }

    fn clear_counters(&mut self, _phy: PhyId) {}

    fn install_itct(&mut self, tag: ItctTag, entry: &ItctEntry) {
        self.chip().link_ops.push(LinkOp::Install(tag.index()));
        self.chip().devices.insert(tag.index(), *entry.words());
    }

    fn remove_itct(&mut self, tag: ItctTag) {
        self.chip().devices.remove(&tag.index());
    }

    fn bind_phy_port(&mut self, phy: PhyId, port: PortId, sata_itct: Option<ItctTag>) {
        let mut chip = self.chip();
        chip.link_ops.push(LinkOp::Bind(phy.number()));
        chip.phy_ports[index(phy)] = 1 << port.number();
        chip.sata_itct[index(phy)] = sata_itct.map_or(0, ItctTag::raw);
    }

    fn unbind_phy_port(&mut self, phy: PhyId) {
        let mut chip = self.chip();
        chip.link_ops.push(LinkOp::Unbind(phy.number()));
        chip.phy_ports[index(phy)] = 0;
        chip.sata_itct[index(phy)] = 0;
    }

    fn drain_port_queue(&mut self, _port: PortId) {}

    fn set_recovery(&mut self, _tag: ItctTag, is_on: bool) {
        self.chip().recovery.push(is_on);
        self.chip().transfers.push(Transfers::SetRecovery(is_on));
    }

    fn release_target_connection(&mut self, phy: PhyId, target: ItctTag) {
        self.chip().link_ops.push(LinkOp::Release { phy: phy.number(), target: target.index() });
    }

    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError> {
        self.chip().commands.insert(index, *entry.words());
        Ok(())
    }

    fn take_iost(&mut self, index: u16) -> Result<u32, SasHwError> {
        let mut chip = self.chip();
        chip.transfers.push(Transfers::Take(index));
        Ok(chip.transferred_by_iost.get(&index).copied().unwrap_or(chip.transferred))
    }

    fn write_list(&mut self, slot: u16, list: &SglList<'_>) -> Result<u16, SasHwError> {
        self.chip().lists.insert(slot, list.words().collect());
        Ok(slot)
    }

    fn write_smp_body(&mut self, body: &[u8]) -> u32 {
        self.chip().smp_tx_body = body.to_vec();
        SMP_DDR_PHYS
    }

    fn send(&mut self, port: PortId, frame: &Slot) -> Result<(), SasHwError> {
        self.chip().sent.push((port.number(), frame.words().collect()));
        self.chip().send_result
    }

    fn next_event(&mut self) -> Option<[u32; 4]> {
        let event = self.chip().events.pop_front();
        if event.is_some() {
            self.chip().reset_ops.push(ResetOp::DrainEvent);
        }
        event
    }

    fn take_frame(&mut self, header: u32, kind: RxFrameKind, frame: &mut ReceivedFrame) -> bool {
        let Some(slot) = self.chip().frames.remove(&header) else { return false };
        let header = FrameHeader::parse(slot.head, kind);
        let source: &[u8] = match header.payload {
            FramePayload::None => &[],
            FramePayload::Inline => &slot.inline,
            FramePayload::Buffer => &slot.buffer,
        };
        let payload = frame.start(&header, slot.prefix);
        payload.copy_from_slice(&source[..payload.len()]);
        true
    }

    fn log_address(&self, _slot: u8) -> u32 {
        0x0012_3400
    }

    fn read_log(&mut self, _slot: u8, log: &mut [u8; NCQ_LOG_SIZE]) {
        *log = self.chip().log;
    }

    fn stuck_slot(&mut self, element: u32) -> Option<StuckSlot> {
        self.chip().slots.get(&element).copied()
    }

    fn free_stuck_slot(&mut self, element: u32, space: u8) {
        self.chip().freed.push((element, space));
    }

    fn data_space(&mut self, index: u16) -> u8 {
        (self.chip().commands[&index][1] & 0x3) as u8
    }

    fn diagnose_timeout(&mut self, port: PortId, phy: Option<PhyId>, itct: ItctTag, iost: IostTag) {
        let (port, phy) = (port.number(), phy.map(PhyId::number));
        self.chip().transfers.push(Transfers::Diagnose { port, phy, itct: itct.index(), iost: iost.index() });
    }

    fn log_event(&mut self, line: &mut LineBuf) {
        self.chip().lines.push(String::from(line.as_str()));
    }
}

/// The parts of the stack over the mock, before the microcode.
struct MockSetup(Rc<RefCell<Chip>>);

impl SasSetup for MockSetup {
    type Transport = SasTransport<'static, MockSasHw>;

    fn set_up(&mut self, wcs: &WcsImage) -> Result<(), SasHwError> {
        self.0.borrow_mut().loaded.push(wcs.crc32());
        self.0.borrow().set_up_result
    }

    fn into_transport(self) -> Self::Transport {
        let memory = Box::leak(Box::new(SasMemory::new()));
        SasTransport::new(MockSasHw(self.0), memory, 0xff, LOCAL_SAS_ADDR, ITCT_WORD1_LO)
    }
}

type Transport = DeferredTransport<MockSetup>;

/// The driver, the engine with the SAS stack and the mock behind it.
struct Disks {
    rig: Rig<Transport>,
    chip: Rc<RefCell<Chip>>,
}

impl Disks {
    /// Returns a controller with two queue pairs that work and a limit of time for the commands.
    fn with_limit(cmd_timeout_ms: u32) -> Self {
        let chip = Rc::new(RefCell::new(Chip::new()));
        let transport: Transport = DeferredTransport::Running(MockSetup(Rc::clone(&chip)).into_transport());
        let mut rig = Rig::with_transport(identity(0x103c, 0x3241), transport);
        rig.write_desc(0, |_| {});
        rig.write_desc(1, |_| {});
        rig.commit(|table| table.cmd_timeout_ms = cmd_timeout_ms);
        Self { rig, chip }
    }

    /// Returns a controller with queues that work, whose stack has no microcode yet. The host has one in its memory.
    fn waiting(asic_rev: u32) -> Self {
        let chip = Rc::new(RefCell::new(Chip::new()));
        let identity = Identity { asic_rev, ..identity(0x103c, 0x3241) };
        let mut rig = Rig::with_transport(identity, DeferredTransport::Waiting(MockSetup(Rc::clone(&chip))));
        rig.configure();
        rig.bus().write(SOURCE, &microcode());
        Self { rig, chip }
    }

    /// Returns a controller with a SATA disk on the PHY 0 and a SAS disk on the PHY 1.
    fn attached() -> Self {
        let mut disks = Self::with_limit(0);
        disks.attach_sata();
        disks.connect(1, LinkRate::Gen2, true, &identify_frame(0x10));
        disks
    }

    fn attach_sata(&mut self) {
        self.connect(0, LinkRate::Gen3, false, &SIGNATURE);
    }

    /// Brings a link up and lets the device send its first frame.
    fn connect(&mut self, phy: u8, rate: LinkRate, is_identify: bool, frame: &[u8]) {
        self.chip.borrow_mut().links[usize::from(phy)] = Some(rate);
        let slot = if is_identify { RxSlot::identify(frame) } else { RxSlot::sata(frame) };
        self.chip.borrow_mut().frames.insert(0x47_8000, slot);
        self.event([(3 << 1) | (u32::from(phy) << 8), 0xffff_ffff, 0x8000_0040, 0x47_8000]);
    }

    /// Attaches a SAS disk with an address of its own to a PHY, without a step of the clock.
    fn attach_sas_now(&mut self, phy: u8) {
        let frame = identify_frame_with_addr(0x10, 0x5000_c500_0000_0000 + u64::from(phy));
        self.chip.borrow_mut().links[usize::from(phy)] = Some(LinkRate::Gen3);
        self.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::identify(&frame));
        let event = [(3 << 1) | (u32::from(phy) << 8), 0xffff_ffff, 0x8000_0040, 0x47_8000];
        self.chip.borrow_mut().events.push_back(event);
        self.pass(0);
    }

    /// Lets the engine handle an event a millisecond later.
    fn event(&mut self, words: [u32; 4]) {
        self.chip.borrow_mut().events.push_back(words);
        self.pass(1);
    }

    /// Lets the engine see the result of a command: the opcode 0, the PHY, the number of the command and the frame.
    fn answer(&mut self, phy: u32, iost: u32, status: u32, frame: &[u8]) {
        let has_frame = if frame.is_empty() { 0 } else { 1 << 31 };
        // Only a device attached directly has its tag in the registers of the PHY.
        let is_behind_expander = self.chip.borrow().sata_itct[phy as usize] == 0;
        self.chip.borrow_mut().frames.insert(0x47_8060, RxSlot::answer(frame, is_behind_expander));
        self.event([phy << 8, iost << 16, status | has_frame, 0x47_8060]);
    }

    /// Delivers an SMP response via hardware `hdr+0x2c` (first 4 bytes) + `0x7f` buffer (remaining bytes) with IMQ
    /// `opcode == 3` and `status == 0x8001_0040`.
    fn smp_answer(&mut self, phy: u32, itct: u32, iost: u32, response: &[u8]) {
        self.chip.borrow_mut().frames.insert(0x47_8060, RxSlot::expander(response));
        self.event([(3 << 1) | (phy << 8), (iost << 16) | itct, IMQ_SMP_RESPONSE_STATUS, 0x47_8060]);
    }

    /// Lets the disk on the PHY 0 send Set Device Bits that no command has asked for.
    fn set_device_bits(&mut self, fis: [u8; 8]) {
        self.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::sata(&fis));
        self.event([3 << 1, 0xffff_ffff, 0x8000_0040, 0x47_8000]);
    }

    fn pass(&mut self, milliseconds: u64) {
        self.rig.bus().now_ms += milliseconds;
        self.rig.engine.poll();
    }

    fn submit(&mut self, sqe: &Sqe) {
        self.rig.submit_in(0, sqe);
    }

    /// Returns the tag, the status, the residual and the detail of the next completion.
    fn result(&mut self) -> (u32, StatusCode, u32, u32) {
        let cqe = self.rig.completion(0);
        (cqe.tag, cqe.code().unwrap(), cqe.residual, cqe.detail)
    }

    /// Returns the status of a command that ends at once.
    fn status(&mut self, sqe: &Sqe) -> StatusCode {
        self.submit(sqe);
        self.result().1
    }

    /// Returns the status of a command that the engine completes in the next round.
    fn status_after_poll(&mut self, sqe: &Sqe) -> StatusCode {
        self.submit(sqe);
        self.pass(0);
        self.result().1
    }

    /// Returns the entry of a PHY in `PHY_INFO`.
    fn phy_info(&mut self, phy: u64) -> Vec<u8> {
        assert_eq!(self.status(&phy_info()), StatusCode::Ok);
        self.rig.bus().bytes(DESTINATION + 64 * phy, 64).to_vec()
    }

    /// Returns the last frame that was sent.
    fn last_sent(&self) -> (u8, Vec<u32>) {
        self.chip.borrow().sent.last().unwrap().clone()
    }
}

/// Returns a table that is no microcode and passes for one.
fn microcode() -> Vec<u8> {
    (0..WCS_SIZE).map(|index| (index % 251) as u8).collect()
}

fn load_wcs() -> Sqe {
    Sqe { opcode: 0x0004, flags: 1, tag: 4, data_len: 2048, sgl_addr: SOURCE, ..Sqe::zeroed() }
}

/// Returns the IDENTIFY frame of a device whose type is in the first byte.
fn identify_frame(first: u8) -> [u8; 28] {
    let mut frame = [0; 28];
    frame[0] = first;
    if first == 0x10 {
        frame[3] = 0x08;
    }
    frame[0x0c..0x14].copy_from_slice(&0x5000_c500_1234_5678_u64.to_be_bytes());
    frame
}

fn phy_info() -> Sqe {
    Sqe { opcode: 0x0010, tag: 0x10, sgl_addr: DESTINATION, data_len: 512, flags: 2, ..Sqe::zeroed() }
}

fn phy_control(phy: u16, action: u8) -> Sqe {
    let mut cmd = [0; 32];
    cmd[0] = action;
    Sqe { opcode: 0x0011, tag: 0x11, target_id: phy, cmd, ..Sqe::zeroed() }
}

/// Returns IDENTIFY DEVICE for the disk on the PHY 0.
fn identify_device() -> Sqe {
    let mut command = StpExecCmd { protocol: 5, ..StpExecCmd::zeroed() };
    command.fis[..3].copy_from_slice(&[0x27, 0x80, 0xec]);
    let cmd = command.to_bytes();
    Sqe { opcode: 0x0020, flags: 2, tag: 0x20, data_len: 512, sgl_addr: DESTINATION, cmd, ..Sqe::zeroed() }
}

/// Returns READ FPDMA QUEUED of 4 KiB with a tag, which the entry repeats above 0x100.
fn read_queued(ncq_tag: u8, stp_flags: u32) -> Sqe {
    let mut command = StpExecCmd { protocol: 7, ncq_tag, aux_len: 20, stp_flags, ..StpExecCmd::zeroed() };
    command.fis[..3].copy_from_slice(&[0x27, 0x80, 0x60]);
    command.fis[12] = ncq_tag << 3;
    Sqe {
        opcode: 0x0020,
        flags: SqeFlags::new(Direction::FromDevice).raw() | SqeFlags::NCQ,
        tag: 0x100 + u32::from(ncq_tag),
        data_len: 0x1000,
        sgl_addr: DESTINATION,
        aux_addr: ANSWER,
        cmd: command.to_bytes(),
        ..Sqe::zeroed()
    }
}

/// Returns a command of a protocol for the disk on the PHY 0; a queued one has the tag of NCQ as well.
fn ata(protocol: u8, tag: u32) -> Sqe {
    let sqe = match protocol {
        7 => read_queued(tag as u8, 0),
        5 | 6 => identify_device(),
        _ => Sqe { flags: 0, data_len: 0, sgl_addr: 0, ..identify_device() },
    };
    let mut cmd = sqe.cmd;
    cmd[0x14] = protocol;
    Sqe { tag, cmd, ..sqe }
}

/// Returns INQUIRY for the disk on the PHY 1.
fn inquiry(tag: u32) -> Sqe {
    let mut command = SspExecCmd { cdb_len: 6, aux_len: 96, ..SspExecCmd::zeroed() };
    (command.cdb[0], command.cdb[4]) = (0x12, 96);
    let (data_len, sgl_addr, cmd) = (96, DESTINATION, command.to_bytes());
    Sqe { opcode: 0x0021, flags: 2, tag, target_id: 1, data_len, sgl_addr, aux_addr: ANSWER, cmd, ..Sqe::zeroed() }
}

fn abort_task(managed_tag: u32) -> Sqe {
    let cmd = SspTmfCmd { function: 1, managed_tag, ..SspTmfCmd::zeroed() }.to_bytes();
    Sqe { opcode: 0x0022, tag: 0x22, target_id: 1, cmd, ..Sqe::zeroed() }
}

/// Returns REPORT GENERAL for the expander on a PHY.
fn report_general(phy: u16) -> Sqe {
    let cmd = SmpExecCmd { resp_len: 64, ..SmpExecCmd::zeroed() }.to_bytes();
    let (sgl_addr, aux_addr) = (SOURCE, ANSWER);
    Sqe { opcode: 0x0023, flags: 3, tag: 0x23, target_id: phy, data_len: 4, sgl_addr, aux_addr, cmd, ..Sqe::zeroed() }
}

/// Returns an SSP response with 4 bytes of data.
fn ssp_response(data_present: u8, status: u8, data: [u8; 4]) -> [u8; 28] {
    let mut frame = [0; 28];
    (frame[0x0a], frame[0x0b], frame[0x13], frame[0x17]) = (data_present, status, 4, 4);
    frame[0x18..].copy_from_slice(&data);
    frame
}

#[test]
fn the_stack_adds_its_capabilities_and_enables_the_phys() {
    let mut disks = Disks::with_limit(0);
    // MSIX, ECHO_DMA, SAS_STP, SAS_SSP, NCQ, SMP, LOG_RING, LOAD_WCS, FLASH_OPS, and EXPANDER.
    assert_eq!(disks.rig.bus().table_word(0x18), 0x13fe);
    assert_eq!(disks.status(&identify()), StatusCode::Ok);
    assert_eq!(disks.rig.bus().bytes(DESTINATION + 0x20, 8), [0xff, 0, 0, 0, 0xff, 0, 0, 0]);
    let starts: Vec<(u8, u8)> = (0..8).map(|phy| (phy, 7)).collect();
    assert_eq!(disks.chip.borrow().starts, starts);
}

#[test]
fn a_sata_disk_works_from_the_link_to_the_reset() {
    let mut disks = Disks::with_limit(0);
    disks.attach_sata();
    #[rustfmt::skip]
    let expected = [
        0, 2, 0x0a, 1, 7, 0, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0, // 6 Gbit/s, SATA, the handle 8
        1, 0, 0, 0, 2, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0, // the counters
        0x34, 0, 0x50, 1, 1, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0, // the first FIS
        0, 1, 0, 0, 0, 0xff, 0, 0, 0, 0, 0, 0, // port_id=0, port_phy_mask=0x01, the receiver is not adapted
    ];
    assert_eq!(disks.phy_info(0), expected);
    assert_eq!(disks.chip.borrow().devices[&8][..2], [0xaa00_ffff, 0x0000_0014]);

    // IDENTIFY DEVICE with a direct buffer.
    disks.submit(&identify_device());
    let (phy, words) = disks.last_sent();
    assert_eq!((phy, &words[..5]), (0, &[0xb002_0200, 0x0001_0008, 0x14, 8, 0x00ec_8027][..]));
    assert_eq!(disks.chip.borrow().commands[&1], [0xe004_0000, 0x0008_0001, 512, 0, 0x30_0000, 0, 0, 0]);
    disks.chip.borrow_mut().transferred = 512;
    disks.answer(0, 1, 0x200, &[]);
    assert_eq!(disks.result(), (0x20, StatusCode::Ok, 0, 0));

    // A queued read with a list of three entries, which fails.
    let mut list = Vec::new();
    for (addr_lo, len, flags) in [(0x31_0000, 0x800, 0), (0x32_0000, 0x600, 0), (0x33_0000, 0x200, SglEntry::LAST)] {
        list.extend(SglEntry { addr_lo, addr_hi: 0, len, flags }.to_bytes());
    }
    disks.rig.bus().write(SOURCE, &list);
    let mut read = read_queued(5, 0);
    read.flags |= SqeFlags::SGL_INDIRECT;
    (read.sgl_count, read.sgl_addr) = (3, SOURCE);
    disks.submit(&read);
    assert_eq!(disks.last_sent().1[..5], [0xb022_0200, 0x0002_0008, 0x0005_0014, 8, 0x0060_8027]);
    assert_eq!(disks.chip.borrow().commands[&2], [0xe004_0000, 0x0008_0101, 0x1000, 0, 0, 0, 0, 0]);
    let copied = [0x31_0000, 0, 0x800, 0, 0x32_0000, 0, 0x600, 0, 0x33_0000, 0, 0x200, 0x4000_0000];
    assert_eq!(disks.chip.borrow().lists[&0], copied);
    let fis = [0x34, 0x40, 0x41, 0x40, 0x11, 0x22, 0x33, 0x40, 0, 0, 0, 0, 0x28, 0, 0, 0, 0, 0, 0, 0];
    disks.answer(0, 2, 0x100, &fis);
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xe00, 0x0014_4041));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 20), fis);

    // COMRESET: the same disk comes back as another device.
    assert_eq!(disks.status_after_poll(&phy_control(0, 2)), StatusCode::Ok);
    assert_eq!((disks.phy_info(0)[1], disks.chip.borrow().devices.len()), (1, 0));
    assert!(disks.chip.borrow().hard_resets.is_empty());
    disks.attach_sata();
    assert_eq!(disks.phy_info(0)[6..8], [9, 0]);
}

#[test]
fn a_sas_disk_answers_with_status_and_sense_data() {
    let mut disks = Disks::attached();
    let entry = disks.phy_info(1);
    assert_eq!(entry[..8], [1, 2, 9, 2, 3, 0, 9, 0]);
    assert_eq!(entry[8..16], 0x5000_c500_1234_5678_u64.to_le_bytes());

    disks.chip.borrow_mut().transferred = 36;
    disks.submit(&inquiry(1));
    let (phy, words) = disks.last_sent();
    let expected = [0xb002_0106, 0x0001_0009, 0xffff_001c, 9, 0, 0, 0, 0x0000_0012, 0x60];
    assert_eq!((phy, &words[..9]), (1, &expected[..]));
    assert_eq!(disks.chip.borrow().commands[&1], [0xf00c_0000, 0x0009_0001, 96, 0, 0x30_0000, 0, 0, 0]);
    disks.answer(1, 1, 1, &[]);
    assert_eq!(disks.result(), (1, StatusCode::Ok, 60, 0));

    // CHECK CONDITION. The handle names the disk as well as the number of its PHY.
    disks.submit(&Sqe { target_id: 9, ..inquiry(2) });
    disks.answer(1, 2, 2, &ssp_response(2, 2, [0x70, 0, 5, 0]));
    assert_eq!(disks.result(), (2, StatusCode::DeviceError, 60, 0x0002_0402));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 5), [0x70, 0, 5, 0, 0]);
}

#[test]
fn an_aborted_task_is_completed_before_the_function() {
    let mut disks = Disks::attached();
    disks.submit(&inquiry(1));
    disks.submit(&inquiry(2));
    disks.submit(&abort_task(2));
    let expected = [0xb002_0116, 0x0003_0009, 0xffff_001c, 9, 0, 0, 0x0001_0000, 0x0200];
    assert_eq!(disks.last_sent().1[..8], expected);
    disks.chip.borrow_mut().transfers.clear();
    disks.answer(1, 3, 2, &ssp_response(1, 0, [0, 0, 0, 0]));
    // The entry of the aborted task is taken back while the PHY moves no data; the first one belongs to the answer.
    let expected = [Transfers::Take(3), Transfers::Pause(1), Transfers::Take(2), Transfers::Resume(1)];
    assert_eq!(disks.chip.borrow().transfers, expected);
    assert_eq!(disks.result(), (2, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x22, StatusCode::Ok, 0, 0));
    // The other command goes on, and the late answer of the aborted one is nobody's.
    disks.answer(1, 2, 1, &[]);
    disks.answer(1, 1, 1, &[]);
    assert_eq!(disks.result().0, 1);
    // Now there is nothing to abort.
    let sent = disks.chip.borrow().sent.len();
    assert_eq!(disks.status(&abort_task(2)), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().sent.len(), sent);
}

#[test]
fn an_aborted_task_whose_data_does_not_stop_restarts_the_phy() {
    let mut disks = Disks::attached();
    disks.submit(&inquiry(1));
    disks.submit(&inquiry(2));
    disks.submit(&abort_task(1));
    disks.chip.borrow_mut().pause_result = false;
    disks.answer(1, 3, 2, &ssp_response(1, 0, [0, 0, 0, 0]));
    assert_eq!(disks.result(), (1, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (2, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x22, StatusCode::Ok, 0, 0));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(1, 7)));
    // A PHY that starts again must not be paused, and the hardware has given all the entries back.
    let expected = [
        Transfers::Take(3),
        Transfers::Pause(1),
        Transfers::Resume(1),
        Transfers::Take(1),
        Transfers::Take(2),
        Transfers::Take(3),
    ];
    assert_eq!(disks.chip.borrow().transfers, expected);
}

#[test]
fn a_function_that_the_disk_refuses_aborts_nothing() {
    let mut disks = Disks::attached();
    disks.submit(&inquiry(1));
    disks.submit(&abort_task(1));
    disks.answer(1, 2, 2, &ssp_response(1, 0, [0, 0, 0, 5]));
    assert_eq!(disks.result(), (0x22, StatusCode::Ok, 0, 5));
    disks.answer(1, 1, 1, &[]);
    assert_eq!(disks.result().1, StatusCode::Ok);
}

#[test]
fn an_expander_answers_a_request() {
    let mut disks = Disks::with_limit(0);
    disks.connect(2, LinkRate::Gen3, true, &identify_frame(0x20));
    assert_eq!(disks.phy_info(2)[3], 3);
    // Wait out 150 ms initial discovery debounce and complete discovery (0 PHYs) on IOST 1.
    disks.pass(150);
    let mut rg_resp = [0_u8; 16];
    rg_resp[0] = 0x41;
    disks.smp_answer(2, 8, 1, &rg_resp);

    // Inline SMP request (4 B): REPORT GENERAL.
    disks.rig.bus().write(SOURCE, &[0x40, 0x00, 0x11, 0x00]);
    disks.submit(&report_general(2));
    assert_eq!(
        disks.last_sent(),
        (2, vec![0xb000_0040, 0x0002_0008, 0x1100_0000, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
    );
    assert_eq!(disks.chip.borrow().commands[&2][0], 0xc010_0000);
    let mut resp = vec![0xaa; 32];
    resp[..4].copy_from_slice(&[0x41, 0x00, 0x00, 0x07]);
    // A count of bytes means nothing for an inline SMP command without data.
    disks.chip.borrow_mut().transferred = 32;
    disks.smp_answer(2, 8, 2, &resp);
    assert_eq!(disks.result(), (0x23, StatusCode::Ok, 32, 0));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 32), resp);

    // Indirect SMP request via DDR (64 B = 4 B header + 60 B body).
    let mut big_req = vec![0_u8; 64];
    big_req[..4].copy_from_slice(&[0x40, 0x91, 0x00, 0x0f]);
    for (i, b) in big_req[4..].iter_mut().enumerate() {
        *b = (i as u8).wrapping_add(1);
    }
    disks.rig.bus().write(SOURCE, &big_req);
    disks.submit(&Sqe { data_len: 64, ..report_general(2) });
    assert_eq!(disks.last_sent().1[..6], [0xd800_0040, 0x0003_0008, 0x0091_003c, 0x0f, 60, 0]);
    assert_eq!(disks.chip.borrow().commands[&3], [0xc000_0000, 0x0008_0000, 60, 0, SMP_DDR_PHYS, 0, 0, 0]);
    assert_eq!(disks.chip.borrow().smp_tx_body, big_req[4..]);
    disks.smp_answer(2, 8, 3, &[0x41, 0x91, 0x00, 0x00]);
    assert_eq!(disks.result(), (0x23, StatusCode::Ok, 60, 0));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 4), [0x41, 0x91, 0x00, 0x00]);

    // Too short (< 4) or too long (> 1028) is refused with InvalidParam.
    assert_eq!(disks.status(&Sqe { data_len: 3, ..report_general(2) }), StatusCode::InvalidParam);
    assert_eq!(disks.status(&Sqe { data_len: 1029, ..report_general(2) }), StatusCode::InvalidParam);
}

#[test]
fn a_reset_of_a_phy_first_ends_its_commands() {
    let mut disks = Disks::attached();
    disks.submit(&inquiry(1));
    disks.submit(&read_queued(0, 0));
    disks.submit(&read_queued(1, 0));
    disks.submit(&phy_control(0, 1));
    disks.pass(0);
    assert_eq!(disks.result(), (0x100, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x101, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x11, StatusCode::Ok, 0, 0));
    // The SAS disk has not noticed.
    disks.answer(1, 1, 1, &[]);
    assert_eq!(disks.result().0, 1);
    assert_eq!(disks.status_after_poll(&phy_control(1, 2)), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().hard_resets, [1]);
}

#[test]
fn a_disabled_phy_stays_off_until_it_is_enabled() {
    let mut disks = Disks::attached();
    let starts = disks.chip.borrow().starts.len();
    assert_eq!(disks.status_after_poll(&phy_control(0, 3)), StatusCode::Ok);
    disks.pass(5000);
    assert_eq!(disks.phy_info(0)[..8], [0, 0, 0, 0, 1, 0, 0xff, 0xff]);
    assert_eq!(disks.status(&phy_control(0, 1)), StatusCode::LinkDown);
    assert!(disks.chip.borrow().starts[starts..].iter().all(|(phy, _)| *phy != 0));
    let mut enable = phy_control(0, 0x12);
    enable.cmd[1] = 1;
    assert_eq!(disks.status(&enable), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 1)));
}

#[test]
fn the_log_of_the_disk_tells_which_queued_command_has_failed() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 2));
    disks.submit(&read_queued(5, 2));
    disks.answer(0, 1, 0x100, &[0xa1, 0, 0x41, 0x40, 0x28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    // The firmware reads the log to its own memory, and the host waits.
    assert_eq!(disks.last_sent().1[..5], [0xb00a_0a00, 0x0003_0008, 0x14, 8, 0x002f_8027]);
    assert_eq!(disks.chip.borrow().commands[&3], [0xe004_0000, 0x0008_0000, 512, 0, 0x0012_3400, 0, 0, 0]);
    assert_eq!(disks.status(&read_queued(6, 0)), StatusCode::Busy);

    // The tag 5, status 0x41, error 0x40 and an LBA; the last byte makes the sum 0.
    let head = [5, 0, 0x41, 0x40, 0x11, 0x22, 0x33, 0x40];
    disks.chip.borrow_mut().log[..8].copy_from_slice(&head);
    disks.chip.borrow_mut().log[511] = 0xd4;
    disks.chip.borrow_mut().transferred = 0x200;
    disks.answer(0, 3, 0x200, &[]);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xe00, 0x0014_4041));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 8), [0x34, 0, 0x41, 0x40, 0x11, 0x22, 0x33, 0x40]);
    assert_eq!(disks.chip.borrow().recovery, [true, false]);
    disks.submit(&read_queued(6, 0));
    assert_eq!(disks.last_sent().1[1], 0x0004_0008);
}

/// Returns a SATA disk with two queued commands, whose error names the second one, and with the log about it.
fn recovering() -> Disks {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 2));
    disks.submit(&read_queued(5, 2));
    disks.chip.borrow_mut().transfers.clear();
    disks.chip.borrow_mut().transferred = 0x300;
    disks.answer(0, 2, 0x100, &DEVICE_BITS);
    disks.chip.borrow_mut().log[..4].copy_from_slice(&[5, 0, 0x41, 0x40]);
    disks.chip.borrow_mut().log[511] = 0x7a;
    // ReadLog transfers 512 bytes (residual == 0); a second look at command 2 would get 0xe00 instead of 0xd00.
    disks.chip.borrow_mut().transferred = 0x200;
    disks
}

#[test]
fn the_entry_of_the_failed_command_is_taken_back_once() {
    let mut disks = recovering();
    disks.answer(0, 3, 0x200, &[]);
    let expected = [
        Transfers::Take(2),
        Transfers::SetRecovery(true),
        Transfers::Take(3),
        Transfers::Pause(0),
        Transfers::Take(1),
        Transfers::Resume(0),
        Transfers::SetRecovery(false),
    ];
    assert_eq!(disks.chip.borrow().transfers, expected);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xd00, 0x0014_4041));
}

#[test]
fn a_recovery_whose_data_does_not_stop_is_logged_as_failed() {
    let mut disks = recovering();
    disks.chip.borrow_mut().pause_result = false;
    disks.answer(0, 3, 0x200, &[]);
    let expected =
        ["IMQ: AtaError phy=0 detail=0x100", "NCQ recovery phy=0 start", "NCQ recovery phy=0 fail", "PHY 0: reset"];
    assert_eq!(disks.chip.borrow().lines[5..], expected);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xd00, 0x0014_4041));
    // set_recovery(false) is NOT called when pause_phy_bdma failed and restarted the PHY.
    assert_eq!(disks.chip.borrow().recovery, [true]);
}

#[test]
fn a_broken_log_restarts_the_link_and_fails_the_first_command() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 2));
    disks.submit(&read_queued(5, 2));
    disks.answer(0, 2, 0x100, &[0xa1, 0, 0x41, 0x40, 0x28, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    disks.chip.borrow_mut().log[0] = 5;
    disks.chip.borrow_mut().transferred = 0x200;
    disks.answer(0, 3, 0x200, &[]);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0x1000, 0x0014_4041));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
}

#[test]
fn an_error_that_names_no_command_goes_only_to_the_one_in_the_log() {
    let mut disks = Disks::attached();
    let innocent = ANSWER + 0x100;
    disks.submit(&Sqe { aux_addr: innocent, ..read_queued(3, 2) });
    disks.submit(&read_queued(5, 2));
    disks.answer(0, 0xffff, 0x100, &DEVICE_BITS);
    disks.chip.borrow_mut().log[..4].copy_from_slice(&[5, 0, 0x41, 0x40]);
    disks.chip.borrow_mut().log[511] = 0x7a;
    disks.chip.borrow_mut().transferred_by_iost.insert(3, 0x200);
    disks.answer(0, 3, 0x200, &[]);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0x1000, 0x0014_4041));
    assert_eq!(disks.rig.bus().bytes(innocent, 20), [0; 20]);
    let expected = ["IMQ: AtaError phy=0 detail=0x100", "NCQ recovery phy=0 start", "NCQ recovery phy=0 ok"];
    assert_eq!(disks.chip.borrow().lines[5..], expected);
}

#[test]
fn the_disk_may_report_an_error_of_its_queue_by_itself() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 0));
    disks.submit(&read_queued(5, 0));
    disks.rig.bus().take_log();
    disks.set_device_bits([0xa1, 0, 0x50, 0, 0, 0, 0, 0]);
    assert!(disks.rig.bus().log.is_empty());

    disks.set_device_bits(DEVICE_BITS);
    assert_eq!(disks.result(), (0x105, StatusCode::Aborted, 0, 0));
    // The length 0 of the FIS: nobody knows whether this command is the one.
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0, 0x0000_4041));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 20), [0; 20]);
    let expected = ["IMQ: SetDeviceBits phy=0 detail=0x50", "IMQ: AtaError phy=0 detail=0x4041"];
    assert_eq!(disks.chip.borrow().lines[5..], expected);
}

#[test]
fn the_host_reads_the_log_of_an_error_that_it_recovers_from_itself() {
    let mut disks = Disks::attached();
    let starts = disks.chip.borrow().starts.len();
    let mut read_log = identify_device();
    (read_log.cmd[2], read_log.cmd[4]) = (0x2f, 0x10);
    // Without an error it is a command like others.
    disks.submit(&read_log);
    assert_eq!(disks.last_sent().1[0], 0xb002_0200);
    disks.answer(0, 1, 0x200, &[]);
    assert_eq!(disks.result().1, StatusCode::Ok);

    disks.submit(&read_queued(3, 0));
    disks.answer(0, 2, 0x100, &DEVICE_BITS);
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0x1000, 0x0014_4041));
    // The device goes on without its active tags, and the link stays.
    assert_eq!(disks.chip.borrow().recovery, [false]);
    assert_eq!(disks.chip.borrow().starts.len(), starts);

    // Without the bit C in the byte 1 the FIS is no command, so it is not the read of the log, and the error stays.
    for (iost, fis_flags, kind) in [(3, 0x00, 0xb002_0200), (4, 0x80, 0xb00a_0a00), (5, 0x80, 0xb002_0200)] {
        read_log.cmd[1] = fis_flags;
        disks.submit(&read_log);
        assert_eq!(disks.last_sent().1[0], kind, "the command {iost}");
        disks.answer(0, iost, 0x200, &[]);
        assert_eq!(disks.result().1, StatusCode::Ok);
    }
}

#[test]
fn a_disk_works_on_its_queue_or_on_one_other_command() {
    for (active, next) in [(7, 4), (7, 5), (7, 6), (6, 4), (6, 5), (6, 6), (6, 7)] {
        let mut disks = Disks::attached();
        disks.submit(&ata(active, 1));
        disks.submit(&ata(next, 2));
        assert_eq!(disks.result(), (2, StatusCode::Busy, 0, 0), "{next} after {active}");
        assert_eq!(disks.chip.borrow().sent.len(), 1, "{next} after {active}");
    }
    // One more command of the queue, and what resets the disk.
    for (active, next) in [(7, 7), (7, 1), (7, 2), (7, 8), (6, 1), (6, 2), (6, 8)] {
        let mut disks = Disks::attached();
        disks.submit(&ata(active, 1));
        disks.submit(&ata(next, 2));
        assert_eq!(disks.chip.borrow().sent.len(), 2, "{next} after {active}");
    }
}

#[test]
fn a_stuck_slot_goes_to_the_queue_of_its_memory_and_its_command_fails() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    // The data is for the host, whatever queue the slot is from.
    disks.chip.borrow_mut().slots.insert(SLOT, StuckSlot { space: 0, iost: IostTag::from_raw(1) });
    disks.event([6 << 1, SLOT, 1, 0]);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x6000_0001));
    assert_eq!(disks.chip.borrow().freed, [(SLOT, 1)]);
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
    assert_eq!(disks.chip.borrow().lines[5..], ["IMQ: StuckSlot phy=0 detail=0x60000001", "PHY 0: reset"]);
}

#[test]
fn a_stuck_slot_without_a_command_only_goes_back() {
    type Case = (&'static str, u32, u16, u32, &'static [(u32, u8)]);
    let cases: [Case; 3] = [
        ("another status", SLOT, 1, 2, &[(SLOT, 2)]),
        ("a tag that is over", SLOT, 0x4001, 1, &[(SLOT, 2)]),
        ("an element of no queue", SLOT + 1, 1, 1, &[]),
    ];
    for (case, element, tag, status, freed) in cases {
        let mut disks = Disks::attached();
        disks.submit(&identify_device());
        disks.chip.borrow_mut().slots.insert(SLOT, StuckSlot { space: 2, iost: IostTag::from_raw(tag) });
        disks.event([6 << 1, element, status, 0]);
        assert_eq!(disks.chip.borrow().freed, freed, "{case}");
        // The command goes on.
        disks.answer(0, 1, 0x200, &[]);
        assert_eq!(disks.result(), (0x20, StatusCode::Ok, 512, 0), "{case}");
    }
}

#[test]
fn a_transfer_of_more_than_the_data_is_an_error() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().transferred = 513;
    disks.answer(0, 1, 0x200, &[]);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x200));
}

#[test]
fn a_device_that_does_not_name_itself_gets_a_new_link() {
    let mut disks = Disks::with_limit(0);
    disks.chip.borrow_mut().links[0] = Some(LinkRate::Gen2);
    disks.pass(1);
    let starts = |disks: &Disks| disks.chip.borrow().starts.iter().filter(|(phy, _)| *phy == 0).count();
    disks.pass(34_999);
    assert_eq!((disks.phy_info(0)[1], starts(&disks)), (2, 1));
    disks.pass(1);
    assert_eq!((disks.phy_info(0)[1], starts(&disks)), (1, 2));
}

#[test]
fn new_rates_of_a_phy_that_works_end_its_commands_and_restart_it() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    let mut enable = phy_control(0, 0x12);
    enable.cmd[1] = 3;
    disks.submit(&enable);
    disks.pass(0);
    assert_eq!(disks.result(), (0x20, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x11, StatusCode::Ok, 0, 0));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 3)));
    // The same rates change nothing.
    let starts = disks.chip.borrow().starts.len();
    assert_eq!(disks.status(&enable), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().starts.len(), starts);
}

#[test]
fn the_log_tells_what_happens_to_the_links() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.event([1 << 1, 1 << 16, 0x1124, 0]);
    disks.event([(4 << 1) | (1 << 8), 0, 7, 0]);
    disks.attach_sata();
    disks.chip.borrow_mut().lost[0] = true;
    disks.pass(1);
    let expected = [
        "PHY 0: up 6G",
        "PHY 0: attached SATA P0 h=8",
        "PHY 1: up 3G",
        "PHY 1: attached SAS P1 h=9 5000c50012345678",
        "PHY 1: SSU",
        "IMQ: TransferError phy=0 detail=0x10001124",
        "IO err h=8 sc=3/0x10001124",
        "PHY 0: reset",
        "IMQ: SequencerFault phy=1 detail=0x40000007",
        "PHY 1: reset",
        "PHY 0: up 6G",
        "PHY 0: attached SATA P0 h=10",
        "PHY 0: down",
    ];
    assert_eq!(disks.chip.borrow().lines, expected);
}

#[test]
fn a_command_without_an_answer_ends_when_its_time_is_over() {
    let mut disks = Disks::with_limit(100);
    disks.attach_sata();
    disks.submit(&identify_device());
    disks.rig.bus().take_log();
    disks.pass(99);
    assert!(disks.rig.bus().log.is_empty());
    disks.pass(1);
    assert_eq!(disks.result(), (0x20, StatusCode::Timeout, 0, 0));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
    assert_eq!(disks.chip.borrow().lines[2..], ["IO tmo h=8 ign=0x0 n=0 fl=0", "PHY 0: reset"]);
    let diagnosis = Transfers::Diagnose { port: 0, phy: Some(0), itct: 8, iost: 1 };
    assert_eq!(disks.chip.borrow().transfers, [diagnosis, Transfers::Take(1)]);
}

#[test]
fn a_command_whose_time_is_over_is_logged_once_while_its_phy_does_not_stop() {
    let mut disks = Disks::with_limit(100);
    disks.attach_sata();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().stop_result = Err(STUCK);
    disks.pass(100);
    disks.pass(1);
    disks.pass(1);
    assert_eq!(disks.chip.borrow().lines[2..], ["IO tmo h=8 ign=0x0 n=0 fl=0"]);
}

#[test]
fn a_link_is_accepted_only_after_its_device_has_an_entry_and_a_port() {
    let mut disks = Disks::with_limit(0);
    // The links of two PHYs are ready long before the frames; the frame of the third one is faster than the look at it.
    for phy in 0..2 {
        disks.chip.borrow_mut().links[phy] = Some(LinkRate::Gen2);
    }
    disks.pass(1);
    assert_eq!((disks.phy_info(0)[1], disks.phy_info(1)[1]), (2, 2));
    assert!(disks.chip.borrow().link_ops.is_empty());

    disks.connect(0, LinkRate::Gen2, false, &SIGNATURE);
    disks.connect(1, LinkRate::Gen2, true, &identify_frame(0x10));
    disks.connect(2, LinkRate::Gen2, true, &identify_frame(0x20));
    let expected = [
        LinkOp::Install(8),
        LinkOp::Bind(0),
        LinkOp::Accept(0),
        LinkOp::Install(9),
        LinkOp::Bind(1),
        LinkOp::Accept(1),
        LinkOp::SasEvents(1),
        LinkOp::Install(10),
        LinkOp::Bind(2),
        LinkOp::Accept(2),
        LinkOp::SasEvents(2),
    ];
    assert_eq!(disks.chip.borrow().link_ops, expected);
}

#[test]
fn a_phy_names_the_disk_attached_directly_but_no_expander() {
    let mut disks = Disks::attached();
    disks.connect(2, LinkRate::Gen2, true, &identify_frame(0x20));
    let chip = disks.chip.borrow();
    assert_eq!(chip.phy_ports[..3], [1, 2, 4]);
    assert_eq!(chip.sata_itct, [8, 9, 0, 0, 0, 0, 0, 0]);
}

#[test]
fn every_lane_of_a_wide_port_is_accepted_after_it_has_joined() {
    let mut disks = Disks::with_limit(0);
    disks.chip.borrow_mut().links[..4].fill(Some(LinkRate::Gen2));
    disks.pass(1);
    assert!(disks.chip.borrow().link_ops.is_empty());
    let mut expected = vec![LinkOp::Install(8)];
    for phy in 0..4 {
        disks.connect(phy, LinkRate::Gen2, true, &identify_frame(0x20));
        expected.extend([LinkOp::Bind(phy), LinkOp::Accept(phy), LinkOp::SasEvents(phy)]);
        assert_eq!(disks.chip.borrow().link_ops, expected, "the lane {phy}");
    }
}

#[test]
fn a_link_whose_device_has_not_named_itself_is_watched_by_its_state() {
    let mut disks = Disks::with_limit(0);
    disks.chip.borrow_mut().links[0] = Some(LinkRate::Gen2);
    disks.pass(1);
    // The event is from the start of the link: the link itself is there.
    disks.chip.borrow_mut().lost[0] = true;
    disks.pass(1);
    assert_eq!((disks.phy_info(0)[1], disks.chip.borrow().starts.len()), (2, 8));
    // The hardware does not report a loss before the link is accepted.
    disks.chip.borrow_mut().links[0] = None;
    disks.pass(1);
    assert_eq!((disks.phy_info(0)[1], disks.chip.borrow().starts.len()), (1, 9));
}

#[test]
fn a_lost_link_ends_the_commands_of_its_disk() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().lost[0] = true;
    disks.chip.borrow_mut().links[0] = None;
    disks.pass(1);
    assert_eq!(disks.result(), (0x20, StatusCode::LinkDown, 0, 0));
    assert_eq!(disks.status(&identify_device()), StatusCode::LinkDown);
    // The PHY is started again after two seconds without a link.
    let starts = disks.chip.borrow().starts.len();
    disks.pass(1999);
    assert!(disks.chip.borrow().starts[starts..].iter().all(|(phy, _)| *phy != 0));
    disks.pass(1);
    assert!(disks.chip.borrow().starts[starts..].contains(&(0, 7)));
}

#[test]
fn a_failed_transfer_restarts_the_phy_with_the_code_of_the_hardware() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.event([1 << 1, 1 << 16, 0x1124, 0]);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x1000_1124));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
}

#[test]
fn an_error_before_the_last_event_is_the_result_of_the_command() {
    for (head, status, detail) in [
        (1 << 1, 0x1224, 0x1000_1224),
        ((2 << 1) | 0x800, 0x22, 0x2000_0022),
        (3 << 1, 0x0020_0200, 0x3020_0200),
        (5 << 1, 0x1352, 0x5000_1352),
    ] {
        let mut disks = Disks::attached();
        let starts = disks.chip.borrow().starts.len();
        disks.submit(&identify_device());
        disks.event([head, 1 << 16, status, 0]);
        // Only the first error says what has happened.
        disks.event([3 << 1, 1 << 16, 0x2, 0]);
        disks.answer(0, 1, 0x200, &[]);
        assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, detail), "{detail:#x}");
        // The sequencer has ended the command by itself, so the link stays.
        assert_eq!(disks.chip.borrow().starts.len(), starts, "{detail:#x}");
    }
}

#[test]
fn an_error_of_the_device_outweighs_the_one_before_it() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.event([3 << 1, 1 << 16, 0x2, 0]);
    disks.answer(0, 1, 0x100, &[0x34, 0, 0x51, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    assert_eq!(disks.result(), (0x20, StatusCode::DeviceError, 512, 0x0000_0451));
}

#[test]
fn a_code_of_the_other_kind_of_devices_does_not_end_a_command() {
    let (ata_tags, sas_tags) = (1 << 16, 2 << 16);
    let attached = || {
        let mut disks = Disks::attached();
        disks.submit(&identify_device());
        disks.submit(&inquiry(1));
        disks
    };
    let mut disks = attached();
    disks.event([1 << 1, ata_tags, 0x21, 0]);
    disks.event([(5 << 1) | (1 << 8), sas_tags, 0x55, 0]);
    disks.answer(0, 1, 0x200, &[]);
    assert_eq!(disks.result(), (0x20, StatusCode::Ok, 512, 0));
    disks.answer(1, 2, 1, &[]);
    assert_eq!(disks.result(), (1, StatusCode::Ok, 96, 0));

    let mut disks = attached();
    disks.event([5 << 1, ata_tags, 0x55, 0]);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x5000_0055));
    disks.event([(1 << 1) | (1 << 8), sas_tags, 0x21, 0]);
    assert_eq!(disks.result(), (1, StatusCode::DmaError, 0, 0x1000_0021));
}

#[test]
fn an_abort_of_the_sequencer_resets_the_transport_and_leaves_the_command() {
    // Bit 26 is about the PHY, bit 13 about the recovery.
    for status in [1 << 26, 1 << 13] {
        let mut disks = Disks::attached();
        disks.submit(&identify_device());
        disks.chip.borrow_mut().link_ops.clear();
        disks.event([3 << 1, (1 << 16) | 8, status, 0]);
        assert_eq!(disks.chip.borrow().link_ops, [LinkOp::ResetTransport(0)], "{status:#x}");
        disks.answer(0, 1, 0x200, &[]);
        assert_eq!(disks.result(), (0x20, StatusCode::Ok, 512, 0), "{status:#x}");
        assert!(disks.chip.borrow().recovery.is_empty(), "{status:#x}");
    }
}

#[test]
fn a_failed_read_of_the_log_ends_the_recovery_at_once() {
    let mut disks = recovering();
    disks.event([3 << 1, (3 << 16) | 8, 0x0020_0800, 0]);
    assert_eq!(disks.chip.borrow().recovery, [true, false]);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xd00, 0x0014_4041));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
}

#[test]
fn set_device_bits_with_an_error_reset_the_transport_before_the_queue_ends() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 0));
    disks.chip.borrow_mut().link_ops.clear();
    let mut send = |fis: [u8; 8]| {
        disks.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::sata(&fis));
        disks.event([3 << 1, 0xffff_ffff, 0x8800_0000, 0x47_8000]);
        disks.chip.borrow().link_ops.clone()
    };
    assert!(send([0xa1, 0, 0x50, 0, 8, 0, 0, 0]).is_empty());
    assert_eq!(send(DEVICE_BITS), [LinkOp::ResetTransport(0), LinkOp::Release { phy: 0, target: 8 }]);
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0, 0x0000_4041));
}

#[test]
fn a_fis_that_the_host_asks_for_comes_whole() {
    let mut disks = Disks::attached();
    let mut sqe = Sqe { aux_addr: ANSWER, ..ata(4, 0x40) };
    (sqe.cmd[0x16], sqe.cmd[0x18]) = (20, 1);
    disks.submit(&sqe);
    disks.answer(0, 1, 0x200, &SIGNATURE);
    assert_eq!(disks.result(), (0x40, StatusCode::Ok, 0, 0x0014_0150));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 20), SIGNATURE);
}

#[test]
fn a_disk_behind_an_expander_answers_with_a_whole_fis_or_its_command_fails() {
    const ABORTED: [u8; 20] = [0x34, 0, 0x51, 4, 1, 2, 3, 0x40, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0];
    let mut disks = setup_wide_port_expander();
    // The handle 12 is the first SATA disk behind the expander.
    let mut sqe = Sqe { target_id: 12, aux_addr: ANSWER, ..ata(4, 0x40) };
    (sqe.cmd[0x16], sqe.cmd[0x18]) = (20, 1);
    for (code, fis, status, detail, written) in [
        (0x200, &SIGNATURE[..], StatusCode::Ok, 0x0014_0150, SIGNATURE),
        (0x100, &ABORTED[..], StatusCode::DeviceError, 0x0014_0451, ABORTED),
        // A success without the FIS that the host has asked for.
        (0x200, &[][..], StatusCode::DmaError, 0x200, [0; 20]),
    ] {
        disks.rig.bus().write(ANSWER, &[0; 20]);
        disks.submit(&sqe);
        let iost = disks.last_sent().1[1] >> 16;
        disks.chip.borrow_mut().transfers.clear();
        disks.answer(2, iost, code, fis);
        assert_eq!(disks.result(), (0x40, status, 0, detail), "{code:#x} {fis:x?}");
        assert_eq!(disks.rig.bus().bytes(ANSWER, 20), written, "{code:#x} {fis:x?}");
        // The command has ended by itself: the port does not pause for it.
        let taken = [Transfers::Take((iost & 0x3fff) as u16)];
        assert_eq!(disks.chip.borrow().transfers, taken, "{code:#x} {fis:x?}");
    }
}

#[test]
fn pio_data_in_with_return_d2h_succeeds_without_a_trailing_fis() {
    let mut disks = setup_wide_port_expander();
    // Handle 12 is the first SATA disk behind the expander; IDENTIFY DEVICE is PIO Data-In with RETURN_D2H_ALWAYS.
    let mut sqe = Sqe { target_id: 12, aux_addr: ANSWER, ..identify_device() };
    (sqe.cmd[0x16], sqe.cmd[0x18]) = (20, 1);
    // Per SATA 3.x §11.7, PIO Data-In has no trailing Register D2H FIS on success: hardware sends IMQ 0x200 without
    // a frame. Firmware still sets IOST RETURN_FIS (bit 21) and completes with Ok and fis_len = 0.
    disks.chip.borrow_mut().transferred = 512;
    disks.submit(&sqe);
    let iost = disks.last_sent().1[1] >> 16;
    assert_ne!(disks.chip.borrow().commands[&((iost & 0x3fff) as u16)][0] & (1 << 21), 0);
    disks.answer(2, iost, 0x200, &[]);
    assert_eq!(disks.result(), (0x20, StatusCode::Ok, 0, 0));

    // If hardware or a bridge does attach a D2H FIS to PIO Data-In, it is still passed through to the host.
    disks.rig.bus().write(ANSWER, &[0; 20]);
    disks.chip.borrow_mut().transferred = 512;
    disks.submit(&sqe);
    let iost = disks.last_sent().1[1] >> 16;
    disks.answer(2, iost, 0x200, &SIGNATURE);
    assert_eq!(disks.result(), (0x20, StatusCode::Ok, 0, 0x0014_0150));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 20), SIGNATURE);
}

#[test]
fn set_device_bits_from_behind_an_expander_end_the_queue_of_their_disk() {
    let mut disks = setup_wide_port_expander();
    disks.submit(&Sqe { target_id: 12, ..read_queued(3, 0) });
    disks.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::expander(&DEVICE_BITS));
    disks.event([(3 << 1) | (2 << 8), 0xffff_000c, 0x8800_0000, 0x47_8000]);
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0, 0x0000_4041));
}

#[test]
fn a_phy_that_stops_late_loses_its_port_after_its_transport_is_reset() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().stop_result = Err(STUCK);
    disks.chip.borrow_mut().link_ops.clear();
    disks.event([1 << 1, 1 << 16, 0x1124, 0]);
    disks.pass(1);
    // The transfers still run: nothing may be taken from under them.
    assert!(disks.chip.borrow().link_ops.is_empty() && disks.chip.borrow().transfers.is_empty());

    disks.chip.borrow_mut().stop_result = Ok(());
    disks.pass(1);
    assert_eq!(disks.chip.borrow().link_ops, [LinkOp::ResetTransport(0), LinkOp::Unbind(0)]);
    assert_eq!(disks.chip.borrow().transfers, [Transfers::Take(1)]);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x1000_1124));
}

#[test]
fn an_error_of_a_queue_ends_the_connections_of_its_disk_on_every_lane() {
    let mut disks = setup_wide_port_expander();
    // The handle 12 is the first SATA disk behind the expander.
    disks.submit(&Sqe { target_id: 12, ..read_queued(3, 0) });
    let tags = disks.last_sent().1[1];
    disks.chip.borrow_mut().link_ops.clear();
    disks.chip.borrow_mut().frames.insert(0x47_8060, RxSlot::expander(&DEVICE_BITS));
    disks.event([2 << 8, tags, 0x8000_0100, 0x47_8060]);
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0x1000, 0x0014_4041));
    let expected = [0, 1, 2, 3].map(|phy| LinkOp::Release { phy, target: 12 });
    assert_eq!(disks.chip.borrow().link_ops, expected);
}

#[test]
fn a_command_with_a_wrong_field_is_not_sent() {
    type Case = (Sqe, fn(&mut Sqe), StatusCode);
    let cases: [Case; 19] = [
        (phy_info(), |sqe| sqe.data_len = 511, StatusCode::InvalidParam),
        (phy_info(), |sqe| sqe.sgl_addr = 0xffff_ff00, StatusCode::InvalidParam),
        (phy_control(8, 1), |_| {}, StatusCode::InvalidParam),
        (phy_control(0, 4), |_| {}, StatusCode::InvalidParam),
        (phy_control(0, 1), |sqe| sqe.cmd[1] = 8, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.flags = 0, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.flags = 3, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.data_len = 0x10_0001, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.flags |= SqeFlags::NCQ, StatusCode::InvalidParam),
        // A command without data that has some.
        (identify_device(), |sqe| sqe.cmd[0x14] = 4, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.target_id = 1, StatusCode::InvalidParam),
        (identify_device(), |sqe| sqe.target_id = 3, StatusCode::LinkDown),
        (identify_device(), |sqe| sqe.target_id = 77, StatusCode::LinkDown),
        // The tag in the FIS is another one.
        (read_queued(1, 0), |sqe| sqe.cmd[12] = 2 << 3, StatusCode::InvalidParam),
        // An empty list.
        (read_queued(1, 0), |sqe| sqe.flags |= SqeFlags::SGL_INDIRECT, StatusCode::InvalidParam),
        (inquiry(1), |sqe| sqe.target_id = 0, StatusCode::InvalidParam),
        (inquiry(1), |sqe| sqe.aux_addr = u64::MAX, StatusCode::InvalidParam),
        (abort_task(1), |sqe| sqe.data_len = 1, StatusCode::InvalidParam),
        (report_general(1), |_| {}, StatusCode::InvalidParam),
    ];
    let mut disks = Disks::attached();
    for (number, (mut sqe, change, status)) in cases.into_iter().enumerate() {
        change(&mut sqe);
        assert_eq!(disks.status(&sqe), status, "case {number}");
    }
    assert!(disks.chip.borrow().sent.is_empty());
}

#[test]
fn a_tag_of_ncq_is_used_by_one_command_at_a_time() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(4, 0));
    assert_eq!(disks.status(&read_queued(4, 0)), StatusCode::InvalidParam);
}

#[test]
fn a_frame_that_finds_no_slot_leaves_nothing_behind() {
    let mut disks = Disks::attached();
    disks.chip.borrow_mut().send_result = Err(SasHwError::NoSlot);
    assert_eq!(disks.status(&read_queued(4, 0)), StatusCode::Busy);
    disks.chip.borrow_mut().send_result = Ok(());
    disks.submit(&read_queued(4, 0));
    disks.answer(0, 2, 0x200, &[]);
    assert_eq!(disks.result().1, StatusCode::Ok);
}

#[test]
fn a_reset_drops_the_commands_and_waits_for_their_transfers() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().stop_result = Err(STUCK);
    let quiesces = disks.rig.bus().quiesces;
    disks.rig.soft_reset();
    assert_eq!(disks.rig.engine.state(), FwState::Fault(0x13));
    // The DMA engine is not reset under the transfers of the disk.
    assert_eq!((disks.rig.bus().doorbell, disks.rig.bus().quiesces), (0x04, quiesces));

    disks.chip.borrow_mut().stop_result = Ok(());
    disks.rig.engine.poll();
    assert_eq!(disks.rig.bus().states(), (Some(READY), READY, 0));
    disks.rig.configure();
    disks.answer(0, 1, 0x200, &[]);
    // The first completion after the reset is the one of the next command.
    assert_eq!(disks.rig.execute(&nop(7)), Cqe { tag: 7, sq_head: 1, status: 0x0001, residual: 0, detail: 0 });
}

#[test]
fn a_reset_drops_ncq_error_phys_and_preserves_clean_idle_disks() {
    let mut disks = Disks::attached();
    // PHY 0: the host leaves without a look at the log of an NCQ error -> must be reset.
    // PHY 1: clean idle SAS disk -> preserved across DB_SOFT_RESET with its ITCT intact.
    disks.submit(&read_queued(3, 0));
    disks.answer(0, 1, 0x100, &DEVICE_BITS);
    assert_eq!(disks.result().1, StatusCode::DeviceError);
    let starts = disks.chip.borrow().starts.len();
    {
        let mut chip = disks.chip.borrow_mut();
        chip.frames.insert(0x47_8000, RxSlot::sata(&DEVICE_BITS));
        chip.events.push_back([3 << 1, 0xffff_ffff, 0x8000_0040, 0x47_8000]);
        chip.slots.insert(SLOT, StuckSlot { space: 2, iost: IostTag::from_raw(1) });
        chip.events.push_back([6 << 1, SLOT, 1, 0]);
        chip.reset_ops.clear();
    }
    disks.rig.soft_reset();
    {
        let chip = disks.chip.borrow();
        assert!(chip.events.is_empty() && chip.frames.is_empty());
        // PHY 1's ITCT (handle 9) is preserved; PHY 0 (handle 8) was detached and restarted.
        assert_eq!(chip.devices.keys().copied().collect::<Vec<_>>(), [9]);
        assert_eq!((&chip.starts[starts..], &chip.freed[..]), (&[(0, 7)][..], &[(SLOT, 2)][..]));
        // Strict 2-phase ordering: Stop(0) -> DrainEvent(s) -> Start(0).
        assert_eq!(chip.reset_ops, [ResetOp::Stop(0), ResetOp::DrainEvent, ResetOp::DrainEvent, ResetOp::Start(0)]);
    }

    disks.rig.configure();
    // PHY 0 is down (reset), PHY 1 is immediately Attached with its handle 9.
    assert_eq!(disks.phy_info(0)[1], 1);
    assert_eq!(disks.phy_info(1)[..8], [1, 2, 9, 2, 3, 0, 9, 0]);
    disks.attach_sata();
    let mut read_log = identify_device();
    (read_log.cmd[2], read_log.cmd[4]) = (0x2f, 0x10);
    disks.submit(&read_log);
    assert_eq!(disks.last_sent().1[0], 0xb002_0200, "the error of the last host is over");
}

#[test]
fn a_reset_restarts_busy_bdma_up_and_disabled_present_phys_after_draining_imq() {
    let mut disks = Disks::attached();
    // PHY 0: idle SATA -> preserved.
    // PHY 1: attached SAS with BDMA in flight -> must stop and restart.
    disks.chip.borrow_mut().bdma_busy[1] = true;
    // PHY 2: Up (no IDENTIFY yet) -> must stop and restart.
    disks.chip.borrow_mut().links[2] = Some(LinkRate::Gen2);
    disks.pass(1);
    // PHY 3: Disabled -> must be re-enabled with DEFAULT_RATES (7).
    assert_eq!(disks.status_after_poll(&phy_control(3, 3)), StatusCode::Ok);
    // Queue a stale event to verify drain happens strictly between stops and starts.
    disks.chip.borrow_mut().events.push_back([0, 0, 1, 0]);
    disks.chip.borrow_mut().reset_ops.clear();
    let starts = disks.chip.borrow().starts.len();

    disks.rig.soft_reset();
    let chip = disks.chip.borrow();
    // PHY 0 ITCT (handle 8) preserved; PHY 1 ITCT (handle 9) detached.
    assert_eq!(chip.devices.keys().copied().collect::<Vec<_>>(), [8]);
    assert_eq!(chip.starts[starts..], [(1, 7), (2, 7), (3, 7)]);
    assert_eq!(
        chip.reset_ops,
        [
            ResetOp::Stop(1),
            ResetOp::Stop(2),
            ResetOp::DrainEvent,
            ResetOp::Start(1),
            ResetOp::Start(2),
            ResetOp::Start(3),
        ]
    );
}

#[test]
fn a_reset_asks_again_for_a_first_frame_that_it_drops() {
    let mut disks = Disks::with_limit(0);
    disks.chip.borrow_mut().links[0] = Some(LinkRate::Gen2);
    disks.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::sata(&SIGNATURE));
    disks.chip.borrow_mut().events.push_back([3 << 1, 0xffff_ffff, 0x8000_0040, 0x47_8000]);
    disks.rig.soft_reset();
    assert_eq!(disks.chip.borrow().starts[8..], [(0, 7)]);
}

#[test]
fn the_time_for_a_link_after_a_reset_starts_with_the_reset() {
    let mut disks = Disks::attached();
    // Active command forces PHY 0 to stop and restart on soft reset.
    disks.submit(&identify_device());
    let starts = |disks: &Disks| disks.chip.borrow().starts.iter().filter(|(phy, _)| *phy == 0).count();
    // No round of the engine has seen this time before the reset.
    disks.rig.bus().now_ms += 5000;
    disks.rig.soft_reset();
    assert_eq!(starts(&disks), 2);
    disks.rig.configure();
    disks.pass(1999);
    assert_eq!(starts(&disks), 2);
    disks.pass(1);
    assert_eq!(starts(&disks), 3);
}

#[test]
fn the_host_is_told_of_every_change_of_a_phy() {
    let mut disks = Disks::with_limit(0);
    disks.submit(&async_event(1));
    disks.attach_sata();
    assert_eq!(disks.result(), (1, StatusCode::Ok, 0, 0x0001_0001));

    disks.submit(&async_event(2));
    disks.chip.borrow_mut().links[3] = Some(LinkRate::Gen2);
    disks.pass(1);
    assert_eq!(disks.result(), (2, StatusCode::Ok, 0, 0x0001_0008));

    disks.submit(&async_event(3));
    disks.chip.borrow_mut().links[0] = None;
    disks.chip.borrow_mut().lost[0] = true;
    disks.pass(1);
    assert_eq!(disks.result(), (3, StatusCode::Ok, 0, 0x0001_0001));

    disks.submit(&async_event(4));
    assert_eq!(disks.status_after_poll(&phy_control(1, 3)), StatusCode::Ok);
    assert_eq!(disks.result(), (4, StatusCode::Ok, 0, 0x0001_0002));
}

#[test]
fn a_new_try_for_a_link_is_no_event() {
    let mut disks = Disks::with_limit(0);
    disks.submit(&async_event(1));
    disks.pass(1);
    disks.rig.bus().take_log();
    disks.pass(2000);
    assert_eq!(disks.chip.borrow().starts.len(), 16);
    assert_eq!(disks.rig.bus().log, [Event::Table(TableWord::Heartbeat, 1)]);
}

#[test]
fn a_phy_that_does_not_stop_keeps_its_commands() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().stop_result = Err(STUCK);
    disks.submit(&phy_control(0, 1));
    disks.pass(1);
    assert_eq!(disks.result(), (0x11, StatusCode::Timeout, 0, 0));
    assert_eq!(disks.status(&identify_device()), StatusCode::Busy);
    disks.chip.borrow_mut().stop_result = Ok(());
    disks.pass(1);
    assert_eq!(disks.result(), (0x20, StatusCode::Aborted, 0, 0));
    // Only the command itself has waited; the later looks do not hold the controller up.
    assert_eq!(disks.chip.borrow().stops, 1);
}

#[test]
fn a_board_without_microcode_has_no_disks_and_still_works() {
    // What the start finds in the payload when nobody has filled the place.
    assert_eq!(WcsImage::parse(&[0; WCS_SIZE], Some(AsicRevision::RevC)), Err(WcsError::Empty));
    let mut rig = Disks::waiting(2).rig;
    // MSIX, ECHO_DMA, LOG_RING, LOAD_WCS and FLASH_OPS.
    assert_eq!(rig.bus().table_word(0x18), 0x386);
    for sqe in [phy_info(), phy_control(0, 1), identify_device(), inquiry(1), abort_task(1), report_general(0)] {
        assert_eq!(rig.execute(&sqe).code(), Some(StatusCode::Unsupported), "{:#x}", sqe.opcode);
    }
    rig.bus().write(SOURCE, b"123456789");
    assert_eq!(rig.execute(&echo(9)).residual, 0xcbf4_3926);
}

#[test]
fn the_microcode_of_the_host_brings_the_disks_up() {
    let mut disks = Disks::waiting(2);
    disks.rig.bus().take_log();
    disks.submit(&load_wcs());
    let crc = crc32(&microcode());
    assert_eq!(disks.result(), (4, StatusCode::Ok, crc, 0));
    // The host sees the capabilities before the completion.
    let expected = [
        Event::Table(TableWord::CapabilitiesLo, 0x13fe),
        Event::Table(TableWord::CapabilitiesHi, 0),
        Event::Write(cq_addr(0), 16),
        Event::Irq(0),
    ];
    assert_eq!(disks.rig.bus().take_log(), expected);
    assert_eq!((disks.rig.bus().table_word(0x18), disks.rig.bus().table_word(0x1c)), (0x13fe, 0));
    assert_eq!(disks.chip.borrow().loaded, [crc]);
    assert_eq!(disks.chip.borrow().starts.len(), 8);

    disks.attach_sata();
    assert_eq!(disks.phy_info(0)[..4], [0, 2, 0x0a, 1]);
}

#[test]
fn microcode_that_comes_late_leaves_the_phys_their_time_for_a_link() {
    let mut disks = Disks::waiting(2);
    disks.pass(5000);
    assert_eq!(disks.status(&load_wcs()), StatusCode::Ok);
    disks.pass(1);
    disks.pass(1999);
    assert_eq!(disks.chip.borrow().starts.len(), 8);
    disks.pass(1);
    assert_eq!(disks.chip.borrow().starts.len(), 16);
}

#[test]
fn the_microcode_is_loaded_once_and_outlives_a_reset() {
    let mut disks = Disks::waiting(2);
    assert_eq!(disks.status(&load_wcs()), StatusCode::Ok);
    disks.rig.soft_reset();
    disks.rig.configure();
    assert_eq!(disks.status(&load_wcs()), StatusCode::Busy);
    assert_eq!(disks.chip.borrow().loaded.len(), 1);
    assert_eq!(disks.status(&identify()), StatusCode::Ok);
    assert_eq!(disks.rig.bus().bytes(DESTINATION + 0x10, 8), [0xfe, 0x13, 0, 0, 0, 0, 0, 0]);
    assert_eq!(disks.status(&phy_info()), StatusCode::Ok);
}

#[test]
fn a_microcode_that_cannot_run_is_refused_with_the_reason() {
    type Case = (u32, fn(&mut Sqe), u32);
    let cases: [Case; 7] = [
        (0, |_| {}, 1),
        (2, |sqe| sqe.data_len = 2044, 2),
        (2, |sqe| sqe.data_len = 4096, 2),
        // The memory after the table is zeros.
        (2, |sqe| sqe.sgl_addr = SOURCE + 0x1000, 3),
        // A wrong field of the command itself has no reason.
        (2, |sqe| sqe.flags = 2, 0),
        (2, |sqe| sqe.aux_addr = SOURCE, 0),
        (2, |sqe| sqe.cmd[0] = 1, 0),
    ];
    for (index, (asic_rev, change, detail)) in cases.into_iter().enumerate() {
        let mut disks = Disks::waiting(asic_rev);
        let mut sqe = load_wcs();
        change(&mut sqe);
        disks.submit(&sqe);
        assert_eq!(disks.result(), (4, StatusCode::InvalidParam, 0, detail), "case {index}");
        assert!(disks.chip.borrow().loaded.is_empty(), "case {index}");
        assert_eq!(disks.rig.bus().table_word(0x18), 0x386, "case {index}");
    }
}

#[test]
fn a_failed_setup_leaves_the_controller_without_disks_until_the_next_try() {
    let mut disks = Disks::waiting(2);
    disks.chip.borrow_mut().set_up_result = Err(SasHwError::Timeout("a word of the microcode"));
    assert_eq!(disks.status(&load_wcs()), StatusCode::DeviceError);
    assert_eq!(disks.status(&phy_info()), StatusCode::Unsupported);
    assert_eq!(disks.rig.bus().table_word(0x18), 0x386);

    disks.chip.borrow_mut().set_up_result = Ok(());
    assert_eq!(disks.status(&load_wcs()), StatusCode::Ok);
    assert_eq!(disks.status(&phy_info()), StatusCode::Ok);
}

#[test]
fn a_controller_that_cannot_carry_the_stack_takes_no_microcode() {
    let transport: Transport = DeferredTransport::Missing;
    let mut rig = Rig::with_transport(identity(0x103c, 0x3241), transport);
    rig.configure();
    assert_eq!(rig.bus().table_word(0x18), 0x286);
    assert_eq!(rig.execute(&load_wcs()).code(), Some(StatusCode::Unsupported));
}

#[test]
fn a_broadcast_event_completes_async_event_with_broadcast_flag() {
    let mut disks = Disks::with_limit(0);
    disks.connect(2, LinkRate::Gen3, true, &identify_frame(0x20));
    // Wait out 150 ms initial debounce and finish initial discovery pass (0 PHYs).
    disks.pass(150);
    let mut rg_resp = [0_u8; 16];
    rg_resp[0] = 0x41;
    disks.smp_answer(2, 8, 1, &rg_resp);
    // Drain initial attach event.
    assert_eq!(disks.status(&async_event(1)), StatusCode::Ok);

    disks.submit(&async_event(2));
    disks.chip.borrow_mut().broadcast[2] = true;
    disks.pass(1);
    // Debounced for 250 ms before discovery runs.
    disks.pass(250);
    // Answer the debounced discovery REPORT GENERAL on IOST 2.
    disks.smp_answer(2, 8, 2, &rg_resp);
    // EVENT_BROADCAST (0x02 << 16) with PHY 2 (bit 2 = 0x0004).
    assert_eq!(disks.result(), (2, StatusCode::Ok, 0, 0x0002_0004));
}

#[test]
fn device_reset_and_srst_deassert_abort_other_commands_and_clear_ncq_state() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(1, 0));
    disks.submit(&read_queued(2, 0));
    disks.submit(&ata(8, 0x50)); // StpProtocol::DeviceReset
    disks.chip.borrow_mut().transfers.clear();
    disks.answer(0, 3, 0x200, &[]);
    // Other active commands are aborted BEFORE the reset command completes, and ITCT+0x10 is cleared after Pause/Resume.
    assert_eq!(disks.result(), (0x101, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x102, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x50, StatusCode::Ok, 0, 0));
    assert_eq!(
        disks.chip.borrow().transfers,
        [
            Transfers::Take(3),
            Transfers::Pause(0),
            Transfers::Take(1),
            Transfers::Take(2),
            Transfers::Resume(0),
            Transfers::SetRecovery(false),
        ]
    );

    // Trigger NCQ error (host recovery path -> ncq_error_pending = true), then issue both steps of SRST.
    disks.submit(&read_queued(3, 0));
    disks.answer(0, 4, 0x100, &DEVICE_BITS);
    assert_eq!(disks.result().1, StatusCode::DeviceError);

    // Slot word 0 of both must have bit 0x800 set because ncq_error_pending is true.
    disks.submit(&ata(1, 0x52)); // StpProtocol::SrstAssert
    assert_eq!(disks.last_sent().1[0], 0xb08a_0a00);
    disks.answer(0, 5, 0x200, &[]);
    assert_eq!(disks.result(), (0x52, StatusCode::Ok, 0, 0));
    disks.submit(&ata(2, 0x51)); // StpProtocol::SrstDeassert
    assert_eq!(disks.last_sent().1[0], 0xb00a_0a00);
    disks.chip.borrow_mut().transfers.clear();
    disks.answer(0, 6, 0x200, &[]);
    assert_eq!(disks.result(), (0x51, StatusCode::Ok, 0, 0));
    assert_eq!(
        disks.chip.borrow().transfers,
        [Transfers::Take(6), Transfers::Pause(0), Transfers::Resume(0), Transfers::SetRecovery(false)]
    );

    // ncq_error_pending was cleared, so a subsequent READ LOG EXT does not carry NCQ_RECOVERY.
    let mut read_log = identify_device();
    (read_log.cmd[2], read_log.cmd[4]) = (0x2f, 0x10);
    disks.submit(&read_log);
    assert_eq!(disks.last_sent().1[0], 0xb002_0200);
}

#[test]
fn phy_control_while_stopping_preserves_failed_command_outcome() {
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().stop_result = Err(STUCK);
    // Transfer error tries to stop PHY 0 with failed = Some((tag, DmaError)), which times out.
    disks.event([1 << 1, 1 << 16, 0x1124, 0]);
    // Host disables PHY 0 while still stopping.
    disks.submit(&phy_control(0, 3));
    disks.pass(0);
    assert_eq!(disks.result(), (0x11, StatusCode::Timeout, 0, 0));

    // Once transfers end, command 0x20 must still complete with DmaError (NOT Aborted), and PHY 0 stays Disabled.
    disks.chip.borrow_mut().stop_result = Ok(());
    disks.pass(1);
    assert_eq!(disks.result(), (0x20, StatusCode::DmaError, 0, 0x1000_1124));
    assert_eq!(disks.phy_info(0)[1], 0);
}

#[test]
fn unsolicited_set_device_bits_with_df_bit_fails_ncq_queue() {
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 0));
    disks.submit(&read_queued(5, 0));
    // Status 0x60 has DF (0x20) without ERR (0x01).
    disks.set_device_bits([0xa1, 0, 0x60, 0, 0, 0, 0, 0]);
    assert_eq!(disks.result(), (0x105, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x103, StatusCode::DeviceError, 0, 0x0000_0060));
}

#[test]
fn short_read_log_transfer_gives_up_recovery() {
    let mut disks = recovering();
    // Only 256 of 512 bytes transferred -> residual != 0 -> must give up recovery and restart PHY.
    disks.chip.borrow_mut().transferred = 256;
    disks.answer(0, 3, 0x200, &[]);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xd00, 0x0014_4041));
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));
}

#[test]
fn read_log_timeout_and_launch_failure_pass_fis_to_named_command() {
    // Case 1: ReadLog times out after 5000 ms.
    let mut disks = recovering();
    disks.pass(5000);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0xd00, 0x0014_4041));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 4), [0x34, 0, 0x41, 0x40]);

    // Case 2: ReadLog fails to launch (NoSlot).
    let mut disks = Disks::attached();
    disks.submit(&read_queued(3, 2));
    disks.submit(&read_queued(5, 2));
    disks.chip.borrow_mut().send_result = Err(SasHwError::NoSlot);
    disks.answer(0, 2, 0x100, &DEVICE_BITS);
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x105, StatusCode::DeviceError, 0x1000, 0x0014_4041));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 4), [0x34, 0, 0x41, 0x40]);
}

#[test]
fn phy_control_preserves_rates_on_clear_disable_or_rejected_reset_and_hard_resets_up_phy() {
    let mut disks = Disks::attached();
    // ClearCounters (0x20) with rate_mask = 1 must not change rates.
    let mut clear = phy_control(0, 0x20);
    clear.cmd[1] = 1;
    assert_eq!(disks.status(&clear), StatusCode::Ok);
    // Disable with rate_mask = 1 must not change rates.
    let mut disable = phy_control(0, 3);
    disable.cmd[1] = 1;
    assert_eq!(disks.status_after_poll(&disable), StatusCode::Ok);
    // Rejected LinkReset on Disabled PHY with rate_mask = 1 must not change rates.
    let mut link_reset = phy_control(0, 1);
    link_reset.cmd[1] = 1;
    assert_eq!(disks.status(&link_reset), StatusCode::LinkDown);
    // Re-enable with rate_mask = 0 uses original DEFAULT_RATES (7).
    assert_eq!(disks.status(&phy_control(0, 0x12)), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().starts.last(), Some(&(0, 7)));

    // HardReset on a PHY in PhyState::Up (no IDENTIFY yet) sends HARD_RESET primitive.
    disks.chip.borrow_mut().links[2] = Some(LinkRate::Gen2);
    disks.pass(1);
    assert_eq!(disks.status_after_poll(&phy_control(2, 2)), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().hard_resets, [2]);
    // PHY 0 has lost its port when it was disabled above.
    assert!(disks.chip.borrow().link_ops.contains(&LinkOp::Unbind(0)));
}

fn identify_frame_with_addr(first: u8, sas_addr: u64) -> [u8; 28] {
    let mut frame = [0; 28];
    frame[0] = first;
    if first == 0x10 {
        frame[3] = 0x08;
    }
    frame[0x0c..0x14].copy_from_slice(&sas_addr.to_be_bytes());
    frame
}

fn report_general_resp(num_phys: u8, configuring: bool) -> [u8; 16] {
    let mut resp = [0_u8; 16];
    resp[0] = 0x41;
    resp[9] = num_phys;
    resp[10] = if configuring { 0x02 } else { 0x00 };
    resp
}

fn discover_resp(dev_type: u8, rate: LinkRate, target_ports: u8, sas_addr: u64) -> [u8; 56] {
    let mut resp = [0_u8; 56];
    (resp[0], resp[1], resp[2]) = (0x41, 0x10, 0x00);
    resp[12] = (dev_type & 0x07) << 4;
    resp[13] = rate as u8;
    resp[15] = target_ports;
    resp[24..32].copy_from_slice(&sas_addr.to_be_bytes());
    resp
}

fn target_list_sqe(data_len: u32) -> Sqe {
    Sqe { opcode: 0x0012, flags: 2, tag: 0x12, data_len, sgl_addr: DESTINATION, ..Sqe::zeroed() }
}

fn target_reset_sqe(target_id: u16, action: TargetResetAction, tag: u32) -> Sqe {
    let cmd = TargetResetCmd { action: action as u8, reserved: [0; 31] }.to_bytes();
    Sqe { opcode: 0x0013, flags: 0, tag, target_id, cmd, ..Sqe::zeroed() }
}

fn read_target_list(disks: &mut Disks, data_len: u32) -> (TargetListHeader, Vec<TargetEntry>, u32, u32) {
    disks.submit(&target_list_sqe(data_len));
    let (_, status, residual, detail) = disks.result();
    assert_eq!(status, StatusCode::Ok);
    let hdr_bytes: [u8; TargetListHeader::SIZE] =
        disks.rig.bus().bytes(DESTINATION, TargetListHeader::SIZE).try_into().unwrap();
    let hdr = TargetListHeader::from_bytes(&hdr_bytes);
    let mut entries = Vec::with_capacity(usize::from(hdr.count));
    for i in 0..usize::from(hdr.count) {
        let off = DESTINATION + (TargetListHeader::SIZE + i * TargetEntry::SIZE) as u64;
        let raw: [u8; TargetEntry::SIZE] = disks.rig.bus().bytes(off, TargetEntry::SIZE).try_into().unwrap();
        entries.push(TargetEntry::from_bytes(&raw));
    }
    (hdr, entries, residual, detail)
}

/// Answers the most recent internal discovery SMP frame sent by the firmware on `reply_phy`.
fn answer_last_discovery_smp(disks: &mut Disks, reply_phy: u32, response: &[u8]) -> (u8, u16, u8, u8) {
    let (port, words) = disks.last_sent();
    let itct = words[1] & 0xffff;
    let iost = words[1] >> 16;
    let func = ((words[2] >> 16) & 0xff) as u8;
    let phy_id = ((words[5] >> 8) & 0xff) as u8;
    disks.smp_answer(reply_phy, itct, iost, response);
    (port, itct as u16, func, phy_id)
}

/// Builds a 4-PHY wide port (`PHYs 0..4`) to a 12-LFF root expander (`0x5001_4380_1000_0000`) with 3 SAS drives,
/// 2 SATA drives, and 1 cascaded expander (`0x5001_4380_2000_0000`) hosting 1 more SAS drive.
fn setup_wide_port_expander() -> Disks {
    let mut disks = Disks::with_limit(0);
    let id_frame = identify_frame_with_addr(0x20, 0x5001_4380_1000_0000);
    for phy in 0..4 {
        disks.connect(phy, LinkRate::Gen2, true, &id_frame);
    }
    // Wait out 150 ms initial debounce so all 4 wide-port lanes have joined before REPORT GENERAL fires.
    disks.pass(150);
    answer_wide_port_pass(&mut disks, None);
    disks
}

/// Answers a whole discovery pass, whose first `REPORT GENERAL` is sent already, with all the devices of
/// [`setup_wide_port_expander`]. The `DISCOVER` of the PHY `failed` of the root expander ends in a transfer error.
fn answer_wide_port_pass(disks: &mut Disks, failed: Option<usize>) {
    const ROOT_EXP: u64 = 0x5001_4380_1000_0000;
    const SUB_EXP: u64 = 0x5001_4380_2000_0000;
    let (port, itct, func, _) = answer_last_discovery_smp(disks, 1, &report_general_resp(6, false));
    assert_eq!((port, itct, func), (0, 8, 0x00));

    let root_phys = [
        discover_resp(1, LinkRate::Gen3, 0x08, 0x5000_c500_0000_0001), // SAS 1
        discover_resp(1, LinkRate::Gen2, 0x08, 0x5000_c500_0000_0002), // SAS 2
        discover_resp(1, LinkRate::Gen1, 0x08, 0x5000_c500_0000_0003), // SAS 3
        discover_resp(1, LinkRate::Gen2, 0x05, 0x5001_4380_1000_0004), // SATA 1
        discover_resp(1, LinkRate::Gen1, 0x01, 0x5001_4380_1000_0005), // SATA 2
        discover_resp(2, LinkRate::Gen2, 0x02, SUB_EXP),               // Cascaded expander
    ];
    for (exp_phy, resp) in root_phys.iter().enumerate() {
        if failed == Some(exp_phy) {
            let tags = disks.last_sent().1[1];
            disks.event([1 << 1, tags, 0x1124, 0]);
            continue;
        }
        let (p, h, f, queried_phy) = answer_last_discovery_smp(disks, (exp_phy as u32) % 4, resp);
        assert_eq!((p, h, f, queried_phy), (0, 8, 0x10, exp_phy as u8));
    }

    // BFS now queries the cascaded expander (handle 14).
    let (p, sub_h, f, _) = answer_last_discovery_smp(disks, 2, &report_general_resp(2, false));
    assert_eq!((p, f), (0, 0x00));
    // Sub-expander PHY 0 points back to root expander (must be ignored, anti-loop).
    let (_, _, f0, phy0) = answer_last_discovery_smp(disks, 3, &discover_resp(2, LinkRate::Gen2, 0x02, ROOT_EXP));
    assert_eq!((f0, phy0), (0x10, 0));
    // Sub-expander PHY 1 has SAS drive 4.
    let (_, h1, f1, phy1) =
        answer_last_discovery_smp(disks, 0, &discover_resp(1, LinkRate::Gen2, 0x08, 0x5000_c500_0000_0004));
    assert_eq!((h1, f1, phy1), (sub_h, 0x10, 1));
}

#[test]
fn wide_port_12lff_expander_discovery_target_list_and_io() {
    const ROOT_EXP: u64 = 0x5001_4380_1000_0000;
    const SUB_EXP: u64 = 0x5001_4380_2000_0000;

    // First verify DISCOVERY_IN_PROGRESS is advertised while discovery is still running.
    let mut partial = Disks::with_limit(0);
    partial.connect(0, LinkRate::Gen2, true, &identify_frame_with_addr(0x20, ROOT_EXP));
    let (hdr, entries, _, _) = read_target_list(&mut partial, 4096);
    assert_eq!(hdr.flags, TargetListHeader::DISCOVERY_IN_PROGRESS);
    assert_eq!((hdr.count, hdr.total_targets, entries.len()), (1, 1, 1));

    // Full 4-PHY wide port + 12-LFF expander + cascaded expander scenario.
    let mut disks = setup_wide_port_expander();
    {
        let chip = disks.chip.borrow();
        // All 4 PHYs bound to port 0 (`1 << 0`), and `P+0x3064` untouched for remote SATA drives!
        assert_eq!(chip.phy_ports[..4], [1, 1, 1, 1]);
        assert_eq!(chip.sata_itct, [0; 8]);
    }
    for phy in 0..4 {
        let info = disks.phy_info(phy);
        assert_eq!((info[3], info[6], info[7], info[0x34], info[0x35]), (3, 8, 0, 0, 0x0f), "phy {phy}");
    }

    let (hdr, entries, residual, detail) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr.flags, 0);
    assert_eq!((hdr.count, hdr.total_targets), (8, 8));
    assert_eq!(TargetListDetail::from_raw(detail), TargetListDetail { count: 8, total_targets: 8 });
    assert_eq!(residual, 4096 - (16 + 8 * 32));

    // Verify truncation when host buffer holds only 2 entries.
    let (thdr, tentries, tresidual, tdetail) = read_target_list(&mut disks, (16 + 2 * 32 + 5) as u32);
    assert_eq!((thdr.count, thdr.total_targets, tentries.len(), tresidual), (2, 8, 2, 5));
    assert_eq!(TargetListDetail::from_raw(tdetail), TargetListDetail { count: 2, total_targets: 8 });

    // Check root expander, SAS drives, SATA STP drives, cascaded expander, and cascaded SAS drive.
    let find = |addr: u64| entries.iter().find(|e| e.sas_addr == addr).cloned().unwrap();
    let root = find(ROOT_EXP);
    assert_eq!(
        (root.itct_handle, root.protocol, root.port_id, root.parent_phy_mask, root.flags, root.parent_handle),
        (8, PhyProtocol::SasExpander as u8, 0, 0x0f, TargetEntry::DIRECT_ATTACH, NO_HANDLE)
    );
    let sas1 = find(0x5000_c500_0000_0001);
    assert_eq!(
        (sas1.protocol, sas1.link_rate, sas1.expander_phy_id, sas1.flags, sas1.parent_handle, sas1.parent_sas_addr),
        (PhyProtocol::SasSsp as u8, LinkRate::Gen2 as u8, 0, TargetEntry::BEHIND_EXPANDER, 8, ROOT_EXP)
    );
    let sata1 = find(0x5001_4380_1000_0004);
    assert_eq!(
        (sata1.protocol, sata1.link_rate, sata1.expander_phy_id, sata1.flags, sata1.parent_handle),
        (PhyProtocol::Sata as u8, LinkRate::Gen2 as u8, 3, TargetEntry::BEHIND_EXPANDER | TargetEntry::NCQ_CAPABLE, 8)
    );
    // Remote SATA STP ITCT has bit 29 set, SAS bit CLEAR, and non-zero attached SAS address in words 2..4!
    let sata1_itct = disks.chip.borrow().devices[&sata1.itct_handle];
    assert_eq!(sata1_itct[..4], [0xa900_ffff, 0x0000_0014, 0x1000_0004, 0x5001_4380]);
    let sub = find(SUB_EXP);
    let sas4 = find(0x5000_c500_0000_0004);
    assert_eq!((sas4.parent_handle, sas4.parent_sas_addr, sas4.expander_phy_id), (sub.itct_handle, SUB_EXP, 1));

    // SSP_EXEC to SAS 1 sent on port 0, completion arrives on PHY 3 of the 4-PHY wide port.
    disks.chip.borrow_mut().transferred = 96;
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x101) });
    let (sent_port, words) = disks.last_sent();
    let iost_ssp = words[1] >> 16;
    assert_eq!((sent_port, (words[1] & 0xffff) as u16), (0, sas1.itct_handle));
    disks.answer(3, iost_ssp, 1, &[]);
    assert_eq!(disks.result(), (0x101, StatusCode::Ok, 0, 0));

    // STP_EXEC (NCQ) to SATA 1 behind expander, completion arrives on PHY 2.
    disks.chip.borrow_mut().transferred = 0x1000;
    disks.submit(&Sqe { target_id: sata1.itct_handle, ..read_queued(4, 0) });
    let (sent_port, words) = disks.last_sent();
    let iost_stp = words[1] >> 16;
    assert_eq!((sent_port, (words[1] & 0xffff) as u16), (0, sata1.itct_handle));
    disks.answer(2, iost_stp, 0x200, &[]);
    assert_eq!(disks.result(), (0x104, StatusCode::Ok, 0, 0));

    // SMP_EXEC to cascaded expander, completion arrives on PHY 1 with hdr+0x2c prepended.
    disks.rig.bus().write(SOURCE, &[0x40, 0x00, 0x11, 0x00]);
    disks.submit(&report_general(sub.itct_handle));
    let (sent_port, words) = disks.last_sent();
    let iost_smp = words[1] >> 16;
    assert_eq!((sent_port, (words[1] & 0xffff) as u16), (0, sub.itct_handle));
    disks.smp_answer(1, u32::from(sub.itct_handle), iost_smp, &[0x41, 0x00, 0x00, 0x02, 0xde, 0xad, 0xbe, 0xef]);
    assert_eq!(disks.result(), (0x23, StatusCode::Ok, 56, 0));
    assert_eq!(disks.rig.bus().bytes(ANSWER, 8), [0x41, 0x00, 0x00, 0x02, 0xde, 0xad, 0xbe, 0xef]);

    // Dropping 1 lane (PHY 0) of the 4-lane wide port keeps port 0 and all 8 targets alive!
    disks.chip.borrow_mut().lost[0] = true;
    disks.chip.borrow_mut().links[0] = None;
    disks.pass(1);
    assert_eq!(disks.chip.borrow().phy_ports[..4], [0, 1, 1, 1]);
    assert_eq!(disks.phy_info(1)[0x35], 0x0e);
    let (hdr_degraded, _, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr_degraded.total_targets, 8);

    // Launch an in-flight command on SAS 1, then drop the remaining 3 lanes -> last lane tears down port & targets.
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x109) });
    for phy in 1..4 {
        disks.chip.borrow_mut().lost[phy] = true;
        disks.chip.borrow_mut().links[phy] = None;
    }
    disks.pass(1);
    assert_eq!(disks.result(), (0x109, StatusCode::LinkDown, 0, 0));
    assert!(disks.chip.borrow().devices.is_empty());
    let (hdr_empty, _, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr_empty.total_targets, 0);
}

#[test]
fn target_reset_aborts_only_target_drive_via_smp_phy_control() {
    let mut disks = setup_wide_port_expander();
    // Drain initial attach/discovery AENs.
    assert_eq!(disks.status(&async_event(1)), StatusCode::Ok);
    let (hdr_before, entries, _, _) = read_target_list(&mut disks, 4096);
    let sas1 = entries.iter().find(|e| e.sas_addr == 0x5000_c500_0000_0001).cloned().unwrap();
    let sata1 = entries.iter().find(|e| e.sas_addr == 0x5001_4380_1000_0004).cloned().unwrap();

    // Put an NCQ error pending on SATA 1, then start commands on BOTH SAS 1 (sibling) and SATA 1 (target).
    disks.submit(&Sqe { target_id: sata1.itct_handle, ..read_queued(1, 0) });
    let err_iost = disks.last_sent().1[1] >> 16;
    disks.answer(0, err_iost, 0x100, &DEVICE_BITS);
    assert_eq!(disks.result().1, StatusCode::DeviceError);

    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x201) });
    let sibling_iost = disks.last_sent().1[1] >> 16;
    disks.submit(&Sqe { target_id: sata1.itct_handle, ..read_queued(2, 0) });
    disks.submit(&Sqe { target_id: sata1.itct_handle, ..read_queued(3, 0) });
    disks.chip.borrow_mut().transfers.clear();

    // Issue TARGET_RESET (HardReset) on SATA 1 (expander PHY 3, parent handle 8).
    disks.submit(&target_reset_sqe(sata1.itct_handle, TargetResetAction::HardReset, 0x99));
    disks.pass(0);
    // Aborted SATA 1 commands complete immediately, while TARGET_RESET waits for SMP PHY CONTROL!
    assert_eq!(disks.result(), (0x102, StatusCode::Aborted, 0, 0));
    assert_eq!(disks.result(), (0x103, StatusCode::Aborted, 0, 0));
    assert!(disks.chip.borrow().transfers.contains(&Transfers::Pause(0)));
    assert!(disks.chip.borrow().transfers.contains(&Transfers::Resume(0)));
    assert!(disks.chip.borrow().transfers.contains(&Transfers::SetRecovery(false)));

    // Verify exact 40-byte SMP PHY CONTROL slot sent to parent expander (handle 8) on port 0.
    let (sent_port, words) = disks.last_sent();
    let smp_iost = words[1] >> 16;
    assert_eq!(sent_port, 0);
    assert_eq!(words[0], 0xb000_0040);
    assert_eq!(words[1] & 0xffff, 8);
    // req[0..4] = [0x40, 0x91, 0x00, 0x09], body_len = 36 (0x24).
    assert_eq!((words[2], words[3]), (0x0091_0024, 0x09));
    // req[9] = exp_phy (3), req[10] = phy_op (2 = HardReset) -> payload offsets 5 and 6 -> word 5 bits [15:8] and [23:16].
    assert_eq!(words[5], (2 << 16) | (3 << 8));

    // Complete SMP PHY CONTROL -> TARGET_RESET finishes Ok, after a command that came in the meantime, and the host is
    // told of the change at once.
    disks.submit(&Sqe { target_id: sata1.itct_handle, ..read_queued(4, 0) });
    disks.submit(&async_event(0x400));
    disks.smp_answer(2, 8, smp_iost, &[0x41, 0x91, 0x00, 0x00]);
    assert_eq!(disks.result(), (0x104, StatusCode::LinkDown, 0, 0));
    assert_eq!(disks.result(), (0x99, StatusCode::Ok, 0, 0));
    assert_eq!(disks.result(), (0x400, StatusCode::Ok, 0, 0x0002_000f));

    // The old handle is gone from the list and takes no commands, and a rescan is pending.
    let (hdr_reset, entries_reset, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr_reset.flags, hdr_reset.total_targets), (TargetListHeader::DISCOVERY_IN_PROGRESS, 7));
    assert_eq!(hdr_reset.generation, hdr_before.generation + 1);
    let siblings: Vec<_> = entries.iter().filter(|e| e.sas_addr != sata1.sas_addr).cloned().collect();
    assert_eq!(entries_reset, siblings);
    assert!(!disks.chip.borrow().devices.contains_key(&sata1.itct_handle));
    assert_eq!(disks.status(&Sqe { target_id: sata1.itct_handle, ..read_queued(5, 0) }), StatusCode::LinkDown);

    // Sibling SAS 1 command was completely untouched and completes Ok!
    disks.chip.borrow_mut().transferred = 96;
    disks.answer(1, sibling_iost, 1, &[]);
    assert_eq!(disks.result(), (0x201, StatusCode::Ok, 0, 0));

    // The rescan starts 250 ms after the answer of the expander, 1 ms of which has passed, without any BROADCAST.
    let sent_before = disks.chip.borrow().sent.len();
    disks.pass(248);
    assert_eq!(disks.chip.borrow().sent.len(), sent_before, "still debouncing");
    disks.pass(1);
    assert_eq!(disks.chip.borrow().sent.len(), sent_before + 1, "rescan started after 250 ms");
    answer_wide_port_pass(&mut disks, None);

    // SATA 1 is back with a new handle, the others kept theirs, and I/O works again.
    let (hdr_after, entries_after, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr_after.flags, hdr_after.total_targets), (0, 8));
    let kept: Vec<_> = entries_after.iter().filter(|e| e.sas_addr != sata1.sas_addr).cloned().collect();
    assert_eq!(kept, siblings);
    let sata1_new = entries_after.iter().find(|e| e.sas_addr == sata1.sas_addr).cloned().unwrap();
    assert_ne!(sata1_new.itct_handle, sata1.itct_handle);
    disks.chip.borrow_mut().transferred = 0x1000;
    disks.submit(&Sqe { target_id: sata1_new.itct_handle, ..read_queued(6, 0) });
    let new_iost = disks.last_sent().1[1] >> 16;
    disks.answer(2, new_iost, 0x200, &[]);
    assert_eq!(disks.result(), (0x106, StatusCode::Ok, 0, 0));

    // Direct-attach TARGET_RESET on PHY 4 SATA delegates to PHY reset.
    disks.connect(4, LinkRate::Gen3, false, &SIGNATURE);
    let starts_before = disks.chip.borrow().starts.len();
    assert_eq!(disks.status_after_poll(&target_reset_sqe(4, TargetResetAction::LinkReset, 0x9a)), StatusCode::Ok);
    assert_eq!(disks.chip.borrow().starts[starts_before..], [(4, 7)]);

    // Validation: invalid action / non-zero reserved / unknown handle.
    assert_eq!(
        disks.status(&Sqe { opcode: 0x0013, tag: 0x9b, target_id: 8, ..Sqe::zeroed() }),
        StatusCode::InvalidParam
    );
    assert_eq!(disks.status(&target_reset_sqe(200, TargetResetAction::LinkReset, 0x9c)), StatusCode::LinkDown);
}

#[test]
fn a_link_reset_behind_an_expander_is_a_hard_reset_for_a_sata_disk_only() {
    // The first SAS disk has the handle 9 and the expander PHY 0, the first SATA disk the handle 12 and the PHY 3.
    for (handle, exp_phy, phy_op) in [(9, 0, 1), (12, 3, 2)] {
        let mut disks = setup_wide_port_expander();
        disks.submit(&target_reset_sqe(handle, TargetResetAction::LinkReset, 0x99));
        let (_, words) = disks.last_sent();
        assert_eq!((words[2], words[5]), (0x0091_0024, (phy_op << 16) | (exp_phy << 8)), "the handle {handle}");
    }
}

#[test]
fn a_refused_target_reset_or_one_of_an_expander_keeps_the_handle() {
    let mut disks = setup_wide_port_expander();
    let (_, entries, _, _) = read_target_list(&mut disks, 4096);
    let find = |addr: u64| entries.iter().find(|e| e.sas_addr == addr).unwrap().itct_handle;
    // A refused reset of SATA 1 changes nothing. An accepted one of the cascaded expander only starts a rescan: SAS 4
    // behind it refers to its handle.
    let cases = [
        (find(0x5001_4380_1000_0004), 0x10, (StatusCode::DeviceError, 0x10), 0),
        (find(0x5001_4380_2000_0000), 0x00, (StatusCode::Ok, 0), TargetListHeader::DISCOVERY_IN_PROGRESS),
    ];
    for (handle, function_result, (status, detail), flags) in cases {
        disks.submit(&target_reset_sqe(handle, TargetResetAction::HardReset, 0x99));
        let smp_iost = disks.last_sent().1[1] >> 16;
        disks.smp_answer(0, 8, smp_iost, &[0x41, 0x91, function_result, 0x00]);
        assert_eq!(disks.result(), (0x99, status, 0, detail), "the handle {handle}");
        let (hdr, entries_after, _, _) = read_target_list(&mut disks, 4096);
        assert_eq!(hdr.flags, flags, "the handle {handle}");
        assert_eq!(entries_after, entries, "the handle {handle}");
    }
}

#[test]
fn failed_discover_during_broadcast_rescan_does_not_sweep_live_targets() {
    let mut disks = setup_wide_port_expander();
    let (_, entries_before, _, _) = read_target_list(&mut disks, 4096);
    let sas1 = entries_before.iter().find(|e| e.sas_addr == 0x5000_c500_0000_0001).cloned().unwrap();
    // This command is on its way during the whole pass.
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x301) });
    let sas1_iost = disks.last_sent().1[1] >> 16;

    disks.chip.borrow_mut().broadcast[0] = true;
    disks.pass(1);
    disks.pass(250);
    // The DISCOVER of the live SAS 1 fails; all others succeed.
    answer_wide_port_pass(&mut disks, Some(0));
    assert_eq!(count_lines(&disks, "EXP P0: DISC p=0 err"), 1);
    assert_eq!(count_lines(&disks, "EXP P0: done targets=7 aborted=1"), 1);

    let (hdr, entries_after, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr.flags, 0);
    assert_eq!(entries_after, entries_before);
    disks.chip.borrow_mut().transferred = 96;
    disks.answer(3, sas1_iost, 1, &[]);
    assert_eq!(disks.result(), (0x301, StatusCode::Ok, 0, 0));
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x302) });
    let iost = disks.last_sent().1[1] >> 16;
    disks.answer(0, iost, 1, &[]);
    assert_eq!(disks.result(), (0x302, StatusCode::Ok, 0, 0));
}

#[test]
fn broadcast_hot_add_hot_remove_preserves_untouched_handles_and_io() {
    let mut disks = setup_wide_port_expander();
    // Drain initial attach/discovery AENs.
    assert_eq!(disks.status(&async_event(1)), StatusCode::Ok);

    let (hdr_before, entries_before, _, _) = read_target_list(&mut disks, 4096);
    let sas1 = entries_before.iter().find(|e| e.sas_addr == 0x5000_c500_0000_0001).cloned().unwrap();
    let sas2 = entries_before.iter().find(|e| e.sas_addr == 0x5000_c500_0000_0002).cloned().unwrap();
    let sata1 = entries_before.iter().find(|e| e.sas_addr == 0x5001_4380_1000_0004).cloned().unwrap();

    // Start in-flight commands on SAS 1 (kept) and SAS 2 (will be hot-removed).
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x301) });
    let sas1_iost = disks.last_sent().1[1] >> 16;
    disks.submit(&Sqe { target_id: sas2.itct_handle, ..inquiry(0x302) });

    // Arm AEN and fire two bursty BROADCASTs 100 ms apart -> coalesced by 250 ms debounce.
    disks.submit(&async_event(0x400));
    let sent_before = disks.chip.borrow().sent.len();
    disks.chip.borrow_mut().broadcast[0] = true;
    disks.pass(1);
    disks.pass(100);
    assert_eq!(disks.chip.borrow().sent.len(), sent_before, "still debouncing");
    disks.chip.borrow_mut().broadcast[2] = true;
    disks.pass(1);
    disks.pass(249);
    assert_eq!(disks.chip.borrow().sent.len(), sent_before, "debounce timer was reset by second broadcast");
    disks.pass(1);
    assert_eq!(disks.chip.borrow().sent.len(), sent_before + 1, "discovery started after 250 ms");

    // Expander replies with CONFIGURING = 1 -> retries after 200 ms.
    let (_, _, func, _) = answer_last_discovery_smp(&mut disks, 0, &report_general_resp(5, true));
    assert_eq!(func, 0x00);
    let sent_after_cfg = disks.chip.borrow().sent.len();
    disks.pass(199);
    assert_eq!(disks.chip.borrow().sent.len(), sent_after_cfg);
    disks.pass(1);
    assert_eq!(disks.chip.borrow().sent.len(), sent_after_cfg + 1);

    // Second REPORT GENERAL succeeds with 5 PHYs: SAS 1 kept, SAS 2 gone (empty PHY 1), SATA 1 kept, NEW SAS 9 added.
    answer_last_discovery_smp(&mut disks, 1, &report_general_resp(5, false));
    const NEW_SAS: u64 = 0x5000_c500_0000_0009;
    let updated_phys = [
        discover_resp(1, LinkRate::Gen3, 0x08, 0x5000_c500_0000_0001), // SAS 1 kept
        [0_u8; 56],                                                    // PHY 1 empty (SAS 2 removed!)
        discover_resp(1, LinkRate::Gen1, 0x08, 0x5000_c500_0000_0003), // SAS 3 kept
        discover_resp(1, LinkRate::Gen2, 0x05, 0x5001_4380_1000_0004), // SATA 1 kept
        discover_resp(1, LinkRate::Gen2, 0x08, NEW_SAS),               // Hot-added SAS 9
    ];
    for (i, resp) in updated_phys.iter().enumerate() {
        answer_last_discovery_smp(&mut disks, (i as u32) % 4, resp);
    }

    // Removed SAS 2's in-flight command completes with LinkDown, followed by EVENT_BROADCAST AEN!
    assert_eq!(disks.result(), (0x302, StatusCode::LinkDown, 0, 0));
    assert_eq!(disks.result(), (0x400, StatusCode::Ok, 0, 0x0002_000f));

    // Verify kept drives preserved EXACT handles, removed drives gone, new drive present, generation incremented.
    let (hdr_after, entries_after, _, _) = read_target_list(&mut disks, 4096);
    assert!(hdr_after.generation > hdr_before.generation);
    assert_eq!(entries_after.iter().find(|e| e.sas_addr == sas1.sas_addr).unwrap().itct_handle, sas1.itct_handle);
    assert_eq!(entries_after.iter().find(|e| e.sas_addr == sata1.sas_addr).unwrap().itct_handle, sata1.itct_handle);
    assert!(entries_after.iter().all(|e| e.sas_addr != sas2.sas_addr));
    assert!(entries_after.iter().any(|e| e.sas_addr == NEW_SAS));
    assert!(!disks.chip.borrow().devices.contains_key(&sas2.itct_handle));

    // Kept SAS 1's in-flight command was completely uninterrupted and completes Ok!
    disks.chip.borrow_mut().transferred = 96;
    disks.answer(3, sas1_iost, 1, &[]);
    assert_eq!(disks.result(), (0x301, StatusCode::Ok, 0, 0));
}

#[test]
fn soft_reset_preserves_wide_port_expander_and_remote_targets() {
    let mut disks = setup_wide_port_expander();
    let (hdr_before, entries_before, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr_before.total_targets, 8);
    let devices_before: Vec<u16> = disks.chip.borrow().devices.keys().copied().collect();
    disks.chip.borrow_mut().reset_ops.clear();

    disks.rig.soft_reset();
    // Clean idle wide port: NO PHYs stopped, ALL 8 ITCT entries preserved intact!
    assert!(disks.chip.borrow().reset_ops.is_empty());
    assert_eq!(disks.chip.borrow().devices.keys().copied().collect::<Vec<_>>(), devices_before);

    // Reconfigure (Option ROM -> Linux handoff): TARGET_LIST immediately sees all 8 targets, I/O works at once!
    disks.rig.configure();
    let (hdr_after, entries_after, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr_after.count, hdr_after.total_targets, hdr_after.flags), (8, 8, 0));
    assert_eq!(entries_after, entries_before);

    let sas1 = entries_after.iter().find(|e| e.sas_addr == 0x5000_c500_0000_0001).cloned().unwrap();
    disks.chip.borrow_mut().transferred = 96;
    disks.submit(&Sqe { target_id: sas1.itct_handle, ..inquiry(0x501) });
    let iost = disks.last_sent().1[1] >> 16;
    disks.answer(0, iost, 1, &[]);
    assert_eq!(disks.result(), (0x501, StatusCode::Ok, 0, 0));
}

#[test]
fn event_signal_restarts_oob_without_full_phy_reset() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    let starts_before = disks.chip.borrow().starts.len();
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(100);
    // Signal triggers lightweight restart_oob, NOT a full start_phy.
    assert_eq!(disks.chip.borrow().oob_restarts, [(2, 7)]);
    assert_eq!(disks.chip.borrow().starts.len(), starts_before);
    // A second signal before the 2s retry window does not re-trigger restart_oob.
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(100);
    assert_eq!(disks.chip.borrow().oob_restarts.len(), 1);
    // After LINK_RETRY_MS (2000 ms) from the OOB restart, full start_phy runs.
    disks.pass(1899);
    assert!(disks.chip.borrow().starts[starts_before..].iter().all(|(phy, _)| *phy != 2));
    disks.pass(1);
    assert!(disks.chip.borrow().starts[starts_before..].contains(&(2, 7)));
}

#[test]
fn the_host_sees_how_far_a_receiver_is() {
    let mut disks = Disks::with_limit(0);
    // The flags have the bits `PRESENT`, `ENABLED` and one of the adaptation.
    for (state, flags) in [
        (DfeState::Idle, 0x03),
        (DfeState::Armed6g, 0x0b),
        (DfeState::CtlePhase, 0x0b),
        (DfeState::SatRecovery, 0x0b),
        (DfeState::NormalSettle, 0x0b),
        (DfeState::Done, 0x13),
    ] {
        let status = DfeStatus { state, ctle_gain: 0x26, pi_offset: -1, dlev: 17, h1: 9, h2: -3 };
        disks.chip.borrow_mut().receivers[2] = status;
        let entry = disks.phy_info(2);
        assert_eq!(entry[4], flags, "{state:?}");
        assert_eq!(entry[0x36..0x3c], [state as u8, 0x26, 0xff, 17, 9, 0xfd], "{state:?}");
    }
    // The receiver of a PHY that is switched off keeps its last values, which say nothing any more.
    assert_eq!(disks.status_after_poll(&phy_control(2, 3)), StatusCode::Ok);
    let entry = disks.phy_info(2);
    assert_eq!((entry[4], &entry[0x36..0x3c]), (0x01, &[0, 0, 0, 0xff, 0, 0][..]));
}

#[test]
fn a_receiver_that_adapts_gets_its_steps_and_twice_the_time_for_a_link() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    let (polls, starts) = (disks.chip.borrow().receiver_polls, disks.chip.borrow().starts.len());
    disks.chip.borrow_mut().receivers[2].state = DfeState::CtlePhase;
    let started = |disks: &Disks| disks.chip.borrow().starts[starts..].iter().any(|(phy, _)| *phy == 2);
    disks.pass(2000);
    assert_eq!(disks.chip.borrow().receiver_polls, polls + 1);
    // The other PHYs have started again.
    assert_eq!((started(&disks), disks.chip.borrow().starts.len()), (false, starts + 7));
    disks.pass(1999);
    assert!(!started(&disks));
    disks.pass(1);
    assert!(started(&disks));
}

#[test]
fn a_receiver_is_calibrated_between_the_stop_and_the_start_of_its_phy() {
    let mut disks = Disks::attached();
    let starts = disks.chip.borrow().starts.len();
    disks.chip.borrow_mut().lost[0] = true;
    disks.pass(1);
    assert_eq!(disks.chip.borrow().recalibrations, [(0, starts)]);
    assert_eq!(disks.chip.borrow().starts[starts..], [(0, 7)]);
    // The next start of a PHY that has no link does not need it.
    disks.pass(2000);
    assert_eq!(disks.chip.borrow().recalibrations.len(), 1);
}

/// Returns a controller whose PHY 2 may use the rates of the mask and has no device.
fn with_rates(rate_mask: u8) -> Disks {
    let mut disks = Disks::with_limit(0);
    let mut enable = phy_control(2, 0x12);
    enable.cmd[1] = rate_mask;
    assert_eq!(disks.status_after_poll(&enable), StatusCode::Ok);
    assert_eq!(last_rates(&disks), rate_mask);
    // The time for a link starts with the first look at the clock.
    disks.pass(1);
    disks
}

/// Returns the rates of the last start of the PHY 2.
fn last_rates(disks: &Disks) -> u8 {
    disks.chip.borrow().starts.iter().rev().find(|(phy, _)| *phy == 2).unwrap().1
}

/// Lets the PHY 2 try 6 Gbit/s for the whole time for a link, and returns the rates of the start after it.
fn fail_6g(disks: &mut Disks) -> u8 {
    disks.chip.borrow_mut().tries_6g[2] = true;
    disks.pass(2000);
    last_rates(disks)
}

#[test]
fn a_phy_leaves_6g_out_after_three_failed_tries_in_a_row() {
    let mut disks = with_rates(7);
    assert_eq!([fail_6g(&mut disks), fail_6g(&mut disks)], [7, 7]);
    assert_eq!(count_lines(&disks, "PHY 2: 6G off, 3 failed tries"), 0);
    assert_eq!(fail_6g(&mut disks), 3);
    assert_eq!(count_lines(&disks, "PHY 2: 6G off, 3 failed tries"), 1);
    // A device that answers keeps the lower rates, for the restart of the OOB as well.
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(1);
    assert_eq!(disks.chip.borrow().oob_restarts, [(2, 3)]);
    disks.pass(2000);
    assert_eq!(last_rates(&disks), 3);
    // A whole time without a signal: nothing is connected.
    disks.pass(2000);
    assert_eq!(last_rates(&disks), 7);
}

#[test]
fn a_link_at_6g_that_goes_before_its_device_is_known_is_a_failed_try() {
    let mut disks = with_rates(7);
    let rates = [(); 3].map(|()| {
        disks.chip.borrow_mut().links[2] = Some(LinkRate::Gen3);
        disks.pass(1);
        disks.chip.borrow_mut().links[2] = None;
        disks.pass(1);
        last_rates(&disks)
    });
    assert_eq!(rates, [7, 7, 3]);
}

#[test]
fn a_removed_disk_or_the_host_gives_6g_back_to_a_phy() {
    let mut disks = with_rates(7);
    assert_eq!([(); 3].map(|()| fail_6g(&mut disks)), [7, 7, 3]);
    disks.connect(2, LinkRate::Gen2, true, &identify_frame(0x10));
    disks.chip.borrow_mut().lost[2] = true;
    disks.pass(1);
    assert_eq!(last_rates(&disks), 7);
    for action in [1, 2, 0x12] {
        assert_eq!([(); 3].map(|()| fail_6g(&mut disks)), [7, 7, 3]);
        assert_eq!(disks.status_after_poll(&phy_control(2, action)), StatusCode::Ok);
        // `Enable` does not start a PHY that runs already, so the next restart tells the rates of all three.
        disks.chip.borrow_mut().signal[2] = true;
        disks.pass(1);
        assert_eq!(disks.chip.borrow().oob_restarts.last(), Some(&(2, 7)), "action {action:#x}");
    }
}

#[test]
fn a_restart_after_an_error_does_not_bring_6g_back() {
    let mut disks = with_rates(7);
    assert_eq!([(); 3].map(|()| fail_6g(&mut disks)), [7, 7, 3]);
    disks.connect(2, LinkRate::Gen2, true, &identify_frame(0x10));
    let starts = disks.chip.borrow().starts.len();
    disks.event([(4 << 1) | (2 << 8), 0, 7, 0]);
    assert_eq!(disks.chip.borrow().starts[starts..], [(2, 3)]);
}

#[test]
fn a_phy_that_may_use_only_6g_keeps_it() {
    let mut disks = with_rates(4);
    assert_eq!([(); 4].map(|()| fail_6g(&mut disks)), [4; 4]);
    assert_eq!(count_lines(&disks, "PHY 2: 6G off, 3 failed tries"), 0);
}

#[test]
fn the_links_and_the_receivers_do_not_wait_for_the_next_millisecond() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    let polls = disks.chip.borrow().receiver_polls;
    disks.chip.borrow_mut().tries_6g[2] = true;
    disks.pass(0);
    assert!(!disks.chip.borrow().tries_6g[2], "the event was not taken");
    disks.chip.borrow_mut().links[3] = Some(LinkRate::Gen3);
    disks.pass(0);
    disks.pass(0);
    assert_eq!(disks.chip.borrow().receiver_polls, polls + 3);
    assert_eq!(count_lines(&disks, "PHY 3: up 6G"), 1);
}

#[test]
fn a_signal_does_not_break_off_a_negotiation_that_has_come_to_6g() {
    // The signal comes in one reading with the step of the negotiation.
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    disks.chip.borrow_mut().signal[2] = true;
    disks.chip.borrow_mut().tries_6g[2] = true;
    disks.pass(0);
    assert!(disks.chip.borrow().oob_restarts.is_empty());

    // It comes after the receiver has adapted.
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    disks.chip.borrow_mut().tries_6g[2] = true;
    disks.pass(0);
    disks.chip.borrow_mut().receivers[2].state = DfeState::Done;
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(0);
    assert!(disks.chip.borrow().oob_restarts.is_empty());
}

#[test]
fn the_host_waits_for_6g_and_for_the_first_try_at_a_lower_rate() {
    const WAITS: u8 = 0x0b;
    const IDLE: u8 = 0x03;
    let mut disks = with_rates(7);
    assert_eq!(disks.phy_info(2)[4], IDLE, "nothing is connected");
    for rates in [7, 7, 3] {
        disks.chip.borrow_mut().tries_6g[2] = true;
        disks.pass(1);
        assert_eq!(disks.phy_info(2)[4], WAITS);
        disks.pass(1999);
        assert_eq!((last_rates(&disks), disks.phy_info(2)[4]), (rates, WAITS));
    }
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(1);
    disks.pass(1999);
    assert_eq!(disks.phy_info(2)[4], WAITS, "the first try at 3 Gbit/s still runs");
    disks.pass(1);
    assert_eq!((last_rates(&disks), disks.phy_info(2)[4]), (3, IDLE));

    // A link at 3 Gbit/s that goes before its device is known is such a try as well.
    let mut disks = with_rates(7);
    assert_eq!([(); 3].map(|()| fail_6g(&mut disks)), [7, 7, 3]);
    disks.chip.borrow_mut().links[2] = Some(LinkRate::Gen2);
    disks.pass(1);
    disks.chip.borrow_mut().links[2] = None;
    disks.pass(1);
    assert_eq!((last_rates(&disks), disks.phy_info(2)[4]), (3, IDLE));

    // A device that never comes to 6 Gbit/s.
    let mut disks = with_rates(7);
    disks.chip.borrow_mut().signal[2] = true;
    disks.pass(1);
    assert_eq!(disks.phy_info(2)[4], IDLE);
    disks.pass(2000);
    assert_eq!(disks.phy_info(2)[4], IDLE);
}

/// Returns a controller whose PHY 0 has lost its disk while the receiver of the PHY 2 adapts, and the number of all
/// starts so far.
fn held() -> (Disks, usize) {
    let mut disks = Disks::attached();
    let starts = disks.chip.borrow().starts.len();
    disks.chip.borrow_mut().receivers[2].state = DfeState::CtlePhase;
    disks.chip.borrow_mut().lost[0] = true;
    disks.pass(1);
    assert!(disks.chip.borrow().recalibrations.is_empty());
    assert_eq!(disks.chip.borrow().starts.len(), starts);
    (disks, starts)
}

/// Lets the receiver of the PHY 2 finish, and checks that the PHY 0 was calibrated once and then started with these
/// rates, or not at all.
fn assert_released(mut disks: Disks, starts: usize, expected: &[(u8, u8)]) {
    assert!(disks.chip.borrow().recalibrations.is_empty());
    disks.chip.borrow_mut().receivers[2].state = DfeState::Done;
    disks.pass(0);
    disks.pass(0);
    assert_eq!(disks.chip.borrow().recalibrations, [(0, starts)]);
    assert_eq!(disks.chip.borrow().starts[starts..], *expected);
}

#[test]
fn a_calibration_waits_for_the_receivers_of_the_other_phys() {
    let (mut disks, starts) = held();
    // For the host the PHY is on and has no link yet.
    let entry = disks.phy_info(0);
    assert_eq!((entry[1], entry[4]), (1, 0x0b));
    assert_eq!(disks.status(&identify()), StatusCode::Ok);
    assert_eq!(disks.rig.bus().bytes(DESTINATION + 0x24, 1), [0xff]);
    assert_released(disks, starts, &[(0, 7)]);

    // But not for ever.
    let (mut disks, starts) = held();
    disks.pass(19);
    assert_eq!(disks.chip.borrow().starts.len(), starts);
    disks.pass(1);
    assert_eq!(disks.chip.borrow().recalibrations, [(0, starts)]);
    assert_eq!(disks.chip.borrow().starts[starts..], [(0, 7)]);
}

#[test]
fn the_host_controls_a_phy_that_waits_for_its_calibration() {
    let with_mask = |action: u8, rate_mask: u8| {
        let mut sqe = phy_control(0, action);
        sqe.cmd[1] = rate_mask;
        sqe
    };
    let (mut disks, starts) = held();
    assert_eq!(disks.status(&with_mask(0x12, 1)), StatusCode::Ok);
    assert_released(disks, starts, &[(0, 1)]);

    for action in [1, 2] {
        let (mut disks, starts) = held();
        assert_eq!(disks.status_after_poll(&with_mask(action, 3)), StatusCode::Ok, "action {action}");
        assert!(disks.chip.borrow().hard_resets.is_empty());
        assert_released(disks, starts, &[(0, 3)]);
    }

    let (mut disks, starts) = held();
    assert_eq!(disks.status_after_poll(&phy_control(0, 3)), StatusCode::Ok);
    assert_eq!(disks.phy_info(0)[1], 0);
    assert_eq!(disks.status(&phy_control(0, 1)), StatusCode::LinkDown);
    assert_released(disks, starts, &[]);

    // The host changes its mind before the calibration.
    let (mut disks, starts) = held();
    assert_eq!(disks.status_after_poll(&phy_control(0, 3)), StatusCode::Ok);
    assert_eq!(disks.status(&phy_control(0, 0x12)), StatusCode::Ok);
    assert_released(disks, starts, &[(0, 7)]);
}

#[test]
fn a_reset_calibrates_a_receiver_that_waits_before_its_phy_starts() {
    let (mut disks, starts) = held();
    disks.rig.soft_reset();
    assert_eq!(disks.chip.borrow().recalibrations, [(0, starts)]);
    assert_eq!(disks.chip.borrow().starts[starts..], [(0, 7)]);

    // The reset itself stops the PHY.
    let mut disks = Disks::attached();
    disks.submit(&identify_device());
    disks.chip.borrow_mut().receivers[2].state = DfeState::CtlePhase;
    let starts = disks.chip.borrow().starts.len();
    disks.rig.soft_reset();
    assert_eq!(disks.chip.borrow().recalibrations, [(0, starts)]);
    assert_eq!(disks.chip.borrow().starts[starts..], [(0, 7)]);
}

#[test]
fn sas_disks_spin_up_two_at_a_time() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    disks.attach_sas_now(0);
    disks.attach_sas_now(1);
    assert_eq!(disks.chip.borrow().notifies, [0, 1]);
    disks.pass(1999);
    disks.attach_sas_now(2);
    disks.attach_sas_now(3);
    assert_eq!(disks.chip.borrow().notifies, [0, 1]);
    // The first two get it again, the others for the first time.
    disks.pass(1);
    assert_eq!(disks.chip.borrow().notifies[2..], [0, 1, 2, 3]);
    disks.pass(1999);
    assert_eq!(disks.chip.borrow().notifies.len(), 6);
    disks.pass(1);
    assert_eq!(disks.chip.borrow().notifies[6..], [0, 1, 2, 3]);
    for phy in 0..4 {
        assert_eq!(count_lines(&disks, &std::format!("PHY {phy}: SSU")), 1, "PHY {phy}");
    }
}

#[test]
fn a_spin_up_window_starts_with_its_first_disk() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    disks.attach_sas_now(0);
    // The repeats for the first disk are at 2000 and 4000 ms, and the window of the others is not theirs.
    disks.pass(2000);
    disks.pass(1999);
    for phy in 1..4 {
        disks.attach_sas_now(phy);
    }
    let has_started = |disks: &Disks, phy: u8| disks.chip.borrow().notifies.contains(&phy);
    assert_eq!([1, 2, 3].map(|phy| has_started(&disks, phy)), [true, true, false]);
    disks.pass(1);
    disks.pass(1998);
    assert!(!has_started(&disks, 3));
    disks.pass(1);
    assert!(has_started(&disks, 3));
}

#[test]
fn a_lost_disk_gets_no_notify_and_a_new_one_starts_anew() {
    let mut disks = Disks::with_limit(0);
    disks.pass(1);
    for phy in 0..3 {
        disks.attach_sas_now(phy);
    }
    // The first disk has started, the third one still waits.
    disks.chip.borrow_mut().lost[0] = true;
    disks.chip.borrow_mut().lost[2] = true;
    disks.pass(1);
    disks.chip.borrow_mut().notifies.clear();
    disks.pass(1999);
    assert_eq!(disks.chip.borrow().notifies, [1]);
    disks.attach_sas_now(0);
    assert_eq!(disks.chip.borrow().notifies, [1, 0]);
    assert_eq!(count_lines(&disks, "PHY 0: SSU"), 2);
}

#[test]
fn only_sas_disks_attached_directly_get_notify() {
    let mut disks = Disks::with_limit(0);
    disks.attach_sata();
    disks.connect(2, LinkRate::Gen2, true, &identify_frame(0x20));
    disks.pass(2000);
    assert!(disks.chip.borrow().notifies.is_empty());
}

#[test]
fn a_reset_that_keeps_a_port_keeps_the_spin_up_of_every_lane() {
    let mut disks = Disks::with_limit(0);
    // Both lanes lead to one port of a disk.
    disks.connect(0, LinkRate::Gen3, true, &identify_frame(0x10));
    disks.connect(1, LinkRate::Gen3, true, &identify_frame(0x10));
    assert_eq!(disks.chip.borrow().notifies, [0, 1]);
    disks.rig.soft_reset();
    disks.pass(2000);
    assert_eq!(disks.chip.borrow().notifies, [0, 1, 0, 1]);
    assert_eq!(count_lines(&disks, "PHY 0: SSU"), 1);
}

/// Lets INQUIRY to the disk on the PHY 1 end with CHECK CONDITION and this sense data.
fn fail_with_sense(disks: &mut Disks, sense: &[u8]) {
    let mut frame = vec![0; 0x18];
    (frame[0x0a], frame[0x0b], frame[0x13]) = (2, 2, sense.len() as u8);
    frame.extend_from_slice(sense);
    disks.submit(&inquiry(1));
    let iost = disks.last_sent().1[1] >> 16;
    disks.answer(1, iost, 2, &frame);
    assert_eq!(disks.result().1, StatusCode::DeviceError);
}

#[test]
fn an_error_that_repeats_goes_to_the_log_once_in_32_times() {
    let mut fixed = [0; 20];
    (fixed[0], fixed[2], fixed[12], fixed[13]) = (0x70, 2, 0x04, 0x11);
    let mut disks = Disks::attached();
    disks.chip.borrow_mut().lines.clear();
    let mut expected = vec!["IO err h=9 sc=6/0x21402 sk=02/04/11"];
    fail_with_sense(&mut disks, &fixed);
    assert_eq!(disks.chip.borrow().lines, expected);
    for _ in 0..40 {
        fail_with_sense(&mut disks, &fixed);
    }
    expected.push("IO err h=9 sc=6/0x21402 sk=02/04/11 x32");
    assert_eq!(disks.chip.borrow().lines, expected);

    // Another error is news, here in the descriptor format.
    let descriptor = [0x72, 2, 0x04, 0x02, 0, 0, 0, 0];
    fail_with_sense(&mut disks, &descriptor);
    fail_with_sense(&mut disks, &descriptor);
    expected.push("IO err h=9 sc=6/0x20802 sk=02/04/02");
    assert_eq!(disks.chip.borrow().lines, expected);

    // So is the same one after a success.
    disks.submit(&inquiry(1));
    let iost = disks.last_sent().1[1] >> 16;
    disks.answer(1, iost, 1, &[]);
    assert_eq!(disks.result().1, StatusCode::Ok);
    fail_with_sense(&mut disks, &descriptor);
    expected.push("IO err h=9 sc=6/0x20802 sk=02/04/02");
    assert_eq!(disks.chip.borrow().lines, expected);
}

#[test]
fn expander_attach_debounces_discovery_and_logs_diagnostics() {
    const ROOT_EXP: u64 = 0x5001_4380_1000_0000;
    let mut disks = Disks::with_limit(0);
    // Rejected IDENTIFY (initiator-only end device) is logged with length and first 4 bytes.
    let mut bad_id = [0_u8; 28];
    bad_id[..4].copy_from_slice(&[0x10, 0x00, 0x0e, 0x00]);
    disks.connect(5, LinkRate::Gen2, true, &bad_id);
    assert!(disks.chip.borrow().lines.iter().any(|l| l == "PHY 5: ID rej len=28 b=10000e00"));

    // Attach 4 wide-port expander lanes spaced 10 ms apart; REPORT GENERAL must not fire until 150 ms after lane 0.
    let id_frame = identify_frame_with_addr(0x20, ROOT_EXP);
    disks.connect(0, LinkRate::Gen2, true, &id_frame);
    let (hdr, _, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!(hdr.flags, TargetListHeader::DISCOVERY_IN_PROGRESS);
    for phy in 1..4 {
        disks.pass(10);
        disks.connect(phy, LinkRate::Gen2, true, &id_frame);
    }
    assert!(disks.chip.borrow().sent.is_empty(), "still debouncing before 150 ms");
    // Total elapsed since PHY 0 attach: 3 * (10 + 1) = 33 ms; 116 ms more = 149 ms -> still debouncing.
    disks.pass(116);
    assert!(disks.chip.borrow().sent.is_empty(), "still debouncing at 149 ms");
    disks.pass(1);
    assert_eq!(disks.chip.borrow().sent.len(), 1, "REPORT GENERAL fires at 150 ms");
    assert!(disks.chip.borrow().lines.iter().any(|l| l == "PHY 0: attached EXP P0 h=8 5001438010000000"));
    assert!(disks.chip.borrow().lines.iter().any(|l| l == "EXP P0: start wwn=3000000080110001"));
}

#[test]
fn root_report_general_retries_three_times_and_soft_reset_recovers_aborted_discovery() {
    const ROOT_EXP: u64 = 0x5001_4380_1000_0000;
    const SAS_DRIVE: u64 = 0x5000_c500_0000_0077;

    // Case 1: Root REPORT GENERAL fails 3 times (300 ms retry delay) and succeeds on the 4th attempt (retry #3).
    let mut disks = Disks::with_limit(0);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame_with_addr(0x20, ROOT_EXP));
    disks.pass(150);
    for retry in 1..=3_u32 {
        let (_, words) = disks.last_sent();
        let iost = words[1] >> 16;
        // Simulate TransferError on REPORT GENERAL.
        disks.event([1 << 1, (iost << 16) | 8, 0x1124, 0]);
        let sent_after_fail = disks.chip.borrow().sent.len();
        disks.pass(299);
        assert_eq!(disks.chip.borrow().sent.len(), sent_after_fail, "retry {retry} waits 300 ms");
        disks.pass(1);
        assert_eq!(disks.chip.borrow().sent.len(), sent_after_fail + 1, "retry {retry} fires at 300 ms");
    }
    // 4th attempt succeeds with 1 PHY returning an exact 52-byte SAS-1.1 DISCOVER response!
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(1, false));
    let mut disc52 = [0_u8; 52];
    disc52[..32].copy_from_slice(&discover_resp(1, LinkRate::Gen2, 0x08, SAS_DRIVE)[..32]);
    answer_last_discovery_smp(&mut disks, 0, &disc52);
    let (hdr, entries, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr.flags, hdr.total_targets), (0, 2));
    assert!(entries.iter().any(|e| e.sas_addr == SAS_DRIVE));
    assert!(disks.chip.borrow().lines.iter().any(|l| l == "EXP P0: done targets=1 aborted=0"));

    // Case 2: All 4 attempts fail -> pass aborted with 0 remote targets -> DB_SOFT_RESET restarts discovery cleanly!
    let mut disks2 = Disks::with_limit(0);
    disks2.connect(0, LinkRate::Gen2, true, &identify_frame_with_addr(0x20, ROOT_EXP));
    disks2.pass(150);
    for attempt in 0..4 {
        let (_, words) = disks2.last_sent();
        let iost = words[1] >> 16;
        disks2.event([1 << 1, (iost << 16) | 8, 0x1124, 0]);
        if attempt < 3 {
            disks2.pass(300);
        }
    }
    let (hdr_aborted, _, _, _) = read_target_list(&mut disks2, 4096);
    assert_eq!((hdr_aborted.flags, hdr_aborted.total_targets), (0, 1));
    assert!(disks2.chip.borrow().lines.iter().any(|l| l == "EXP P0: done targets=0 aborted=1"));

    // Soft reset preserves the clean idle expander port and restarts discovery cleanly!
    let sent_before_reset = disks2.chip.borrow().sent.len();
    disks2.rig.soft_reset();
    disks2.rig.configure();
    let (hdr_restarting, _, _, _) = read_target_list(&mut disks2, 4096);
    assert_eq!(hdr_restarting.flags, TargetListHeader::DISCOVERY_IN_PROGRESS);
    disks2.pass(1);
    assert_eq!(disks2.chip.borrow().sent.len(), sent_before_reset + 1);
    answer_last_discovery_smp(&mut disks2, 0, &report_general_resp(1, false));
    answer_last_discovery_smp(&mut disks2, 0, &disc52);
    let (hdr_recovered, entries_recovered, _, _) = read_target_list(&mut disks2, 4096);
    assert_eq!((hdr_recovered.flags, hdr_recovered.total_targets), (0, 2));
    assert!(entries_recovered.iter().any(|e| e.sas_addr == SAS_DRIVE));
}

#[test]
fn non_terminal_opcode0_events_are_ignored_until_final_ssp_completion() {
    const ROOT_EXP: u64 = 0x5001_4380_1000_0000;
    const SAS_DRIVE: u64 = 0x5000_c500_0000_0099;

    let mut disks = Disks::with_limit(500);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame_with_addr(0x20, ROOT_EXP));
    disks.pass(150);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(1, false));
    answer_last_discovery_smp(&mut disks, 0, &discover_resp(1, LinkRate::Gen2, 0x08, SAS_DRIVE));

    // Issue SSP TEST UNIT READY to remote SAS target h=9.
    let mut tur = Sqe::zeroed();
    tur.opcode = 0x0021; // SSP_EXEC
    tur.tag = 0x301;
    tur.target_id = 9;
    let mut cmd = SspExecCmd::zeroed();
    cmd.cdb_len = 6;
    tur.cmd = cmd.to_bytes();
    disks.submit(&tur);

    let (_, sent) = disks.last_sent();
    let tags = sent[1];

    // 1. Hardware emits non-terminal opcode-0 status 0x8000 (observed on live DL180 G6 12-LFF).
    //    Must NOT complete or abort the IOST and must NOT log an IMQ error.
    let log_before = disks.rig.bus().log.len();
    disks.event([0, tags, 0x0000_8000, 0]);
    assert_eq!(disks.rig.bus().log.len(), log_before, "non-terminal 0x8000 must leave IOST active");
    assert!(!disks.chip.borrow().lines.iter().any(|l| l.contains("IMQ: Unknown")));

    // 2. Final completion arrives with opcode-0 status 0x0001_0001 (`aap2.mem` `0x803496a0` GOOD).
    disks.event([0, tags, 0x0001_0001, 0]);
    assert_eq!(disks.result(), (0x301, StatusCode::Ok, 0, 0));

    // 3. If a second SSP command receives non-terminal events and never receives a final completion, only the first
    //    one is logged at once, and the timeout logs their number with the status and the frame of the last one.
    tur.tag = 0x302;
    disks.submit(&tur);
    let (_, sent2) = disks.last_sent();
    let log_before2 = disks.rig.bus().log.len();
    disks.chip.borrow_mut().lines.clear();
    disks.event([0x100, sent2[1], 0x0000_8000, 0]);
    disks.chip.borrow_mut().frames.insert(0x47_8000, RxSlot::ssp(&[0; 28]));
    disks.event([0, sent2[1], 0x8000_8000, 0x47_8000]);
    assert_eq!(disks.rig.bus().log.len(), log_before2);
    disks.pass(500);
    assert_eq!(disks.result(), (0x302, StatusCode::Timeout, 0, 0));
    let ignored = std::format!("IMQ ign h=9 w=100/{:x}/8000/0 fl=0", sent2[1]);
    assert_eq!(disks.chip.borrow().lines, [ignored.as_str(), "IO tmo h=9 ign=0x80008000 n=2 fl=28"]);

    // 4. Opcode-0 bit 6 (`0x40`) is GOOD on SSP (`aap2.mem` `0x80349668`), after the connections have ended.
    tur.tag = 0x303;
    disks.submit(&tur);
    let (_, sent3) = disks.last_sent();
    disks.chip.borrow_mut().link_ops.clear();
    disks.event([0, sent3[1], 0x0000_0040, 0]);
    assert_eq!(disks.result(), (0x303, StatusCode::Ok, 0, 0));
    assert_eq!(disks.chip.borrow().link_ops.first(), Some(&LinkOp::Drain(0)));
}

/// Sends INQUIRY to the disk with the handle 9 and returns the tag word of its frame and the number of its entry.
fn send_inquiry(disks: &mut Disks, tag: u32) -> (u32, u16) {
    disks.submit(&Sqe { target_id: 9, ..inquiry(tag) });
    let tags = disks.last_sent().1[1];
    (tags, IostTag::from_raw((tags >> 16) as u16).index())
}

#[test]
fn only_the_first_timeout_after_a_reset_is_diagnosed_and_before_its_entry_is_taken_back() {
    let mut disks = Disks::with_limit(500);
    for phy in 0..2 {
        disks.connect(phy, LinkRate::Gen2, true, &identify_frame_with_addr(0x20, 0x5001_4380_1000_0000));
    }
    disks.pass(150);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(1, false));
    answer_last_discovery_smp(&mut disks, 0, &discover_resp(1, LinkRate::Gen2, 0x08, 0x5000_c500_0000_0001));

    let (tags, first) = send_inquiry(&mut disks, 1);
    let (_, second) = send_inquiry(&mut disks, 2);
    // The first command has last been seen on the second lane of the wide port.
    disks.event([1 << 8, tags, 0x8000, 0]);
    disks.chip.borrow_mut().transfers.clear();
    disks.pass(500);
    assert_eq!(disks.result(), (1, StatusCode::Timeout, 0, 0));
    assert_eq!(disks.result(), (2, StatusCode::Timeout, 0, 0));
    let ended = |iost| {
        let (pauses, resumes) = ([0, 1].map(Transfers::Pause), [0, 1].map(Transfers::Resume));
        [&pauses[..], &[Transfers::Take(iost)], &resumes[..]].concat()
    };
    let mut expected = vec![Transfers::Diagnose { port: 0, phy: Some(1), itct: 9, iost: first }];
    expected.extend([ended(first), ended(second)].concat());
    assert_eq!(disks.chip.borrow().transfers, expected);

    // The reset keeps the port and its disk. The command after it has no event, so its lane is the first one.
    disks.rig.soft_reset();
    disks.rig.configure_with(|table| table.cmd_timeout_ms = 500);
    let (_, third) = send_inquiry(&mut disks, 3);
    disks.chip.borrow_mut().transfers.clear();
    disks.pass(500);
    assert_eq!(disks.result(), (3, StatusCode::Timeout, 0, 0));
    let mut expected = vec![Transfers::Diagnose { port: 0, phy: Some(0), itct: 9, iost: third }];
    expected.extend(ended(third));
    assert_eq!(disks.chip.borrow().transfers, expected);
}

#[test]
fn a_query_of_the_discovery_whose_time_is_over_leaves_the_diagnosis_to_the_commands() {
    let is_diagnosis = |step: &&Transfers| matches!(step, Transfers::Diagnose { .. });
    let mut disks = Disks::with_limit(500);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame(0x20));
    disks.pass(150);
    disks.pass(3000);
    assert_eq!(count_lines(&disks, "EXP P0: SMP tmo"), 1);
    assert_eq!(disks.chip.borrow().transfers.iter().filter(is_diagnosis).count(), 0);

    disks.pass(300);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(1, false));
    answer_last_discovery_smp(&mut disks, 0, &discover_resp(1, LinkRate::Gen2, 0x08, 0x5000_c500_0000_0001));
    let (_, iost) = send_inquiry(&mut disks, 1);
    disks.pass(500);
    assert_eq!(disks.result(), (1, StatusCode::Timeout, 0, 0));
    let diagnosis = Transfers::Diagnose { port: 0, phy: Some(0), itct: 9, iost };
    assert_eq!(disks.chip.borrow().transfers.iter().filter(is_diagnosis).collect::<Vec<_>>(), [&diagnosis]);
}

#[test]
fn the_log_has_the_routing_and_the_virtual_phy_of_what_an_expander_reports() {
    let mut disks = Disks::with_limit(0);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame(0x20));
    disks.pass(150);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(4, false));
    let mut virtual_sas = discover_resp(1, LinkRate::Gen2, 0x08, 0x5000_c500_0000_0001);
    (virtual_sas[43], virtual_sas[44]) = (0x80, 0x01);
    let sata = discover_resp(1, LinkRate::Gen2, 0x01, 0x5000_c500_0000_0002);
    let mut expander = discover_resp(2, LinkRate::Gen2, 0x02, 0x5000_c500_0000_0003);
    expander[44] = 0x02;
    // A device without a target port, such as another controller.
    let mut initiator = discover_resp(1, LinkRate::Gen2, 0, 0x5000_c500_0000_0004);
    initiator[44] = 0xf2;
    for resp in [virtual_sas, sata, expander, initiator] {
        answer_last_discovery_smp(&mut disks, 0, &resp);
    }
    // The lines before are those of the link, the device and the start.
    let expected = [
        "EXP P0: +SAS p=0 h=9 rt=1 vp=1",
        "EXP P0: +SATA p=1 h=10 rt=0 vp=0",
        "EXP P0: +EXP p=2 h=11 rt=2 vp=0",
        "EXP P0: DISC p=3 rej dt=1 r=9 tp=0x00 rt=2",
    ];
    assert_eq!(disks.chip.borrow().lines[3..], expected);
}

/// Returns the DISCOVER response of a PHY that holds the spin-up of a SATA disk, which has no address yet.
fn spinup_hold_resp() -> [u8; 56] {
    let mut resp = discover_resp(1, LinkRate::Unknown, 0x01, 0);
    resp[13] = 5;
    resp
}

/// Returns how many lines of the log are this one.
fn count_lines(disks: &Disks, line: &str) -> usize {
    disks.chip.borrow().lines.iter().filter(|other| *other == line).count()
}

#[test]
fn a_held_sata_disk_is_asked_for_again_until_it_has_spun_up() {
    const SATA: u64 = 0x5001_4380_1000_0000;
    const SAS: u64 = 0x5000_c500_0000_0001;
    let mut disks = Disks::with_limit(0);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame(0x20));
    disks.pass(150);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(2, false));
    assert_eq!(answer_last_discovery_smp(&mut disks, 0, &spinup_hold_resp()).3, 0);
    assert_eq!(answer_last_discovery_smp(&mut disks, 0, &discover_resp(1, LinkRate::Gen2, 0x08, SAS)).3, 1);
    // The disk that is ready does not wait for the other one.
    let (hdr, entries, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr.flags, hdr.total_targets), (TargetListHeader::DISCOVERY_IN_PROGRESS, 2));
    assert!(entries.iter().any(|entry| entry.sas_addr == SAS));

    let sent = |disks: &Disks| disks.chip.borrow().sent.len();
    let before = sent(&disks);
    disks.pass(199);
    assert_eq!(sent(&disks), before);
    disks.pass(1);
    assert_eq!(sent(&disks), before + 1);
    // Only the held PHY is asked again. The second answer is lost, and the disk is still not forgotten.
    assert_eq!(answer_last_discovery_smp(&mut disks, 0, &spinup_hold_resp()).3, 0);
    disks.pass(200);
    let tags = disks.last_sent().1[1];
    disks.event([1 << 1, tags, 0x1124, 0]);
    disks.pass(200);
    assert_eq!(sent(&disks), before + 3);
    assert_eq!(answer_last_discovery_smp(&mut disks, 0, &discover_resp(1, LinkRate::Gen2, 0x01, SATA)).3, 0);

    let (hdr, entries, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr.flags, hdr.total_targets), (0, 3));
    let sata = entries.iter().find(|entry| entry.sas_addr == SATA).unwrap();
    assert_eq!((sata.protocol, sata.link_rate), (PhyProtocol::Sata as u8, LinkRate::Gen2 as u8));
    assert_eq!(count_lines(&disks, "EXP P0: DISC p=0 spinup hold"), 1);
    // The lost answer forbids the sweep, although the disk was found later.
    assert_eq!(count_lines(&disks, "EXP P0: done targets=2 aborted=1"), 1);
}

#[test]
fn a_sata_disk_that_stays_held_ends_the_discovery_after_30_retries() {
    let mut disks = Disks::with_limit(0);
    disks.connect(0, LinkRate::Gen2, true, &identify_frame(0x20));
    disks.pass(150);
    answer_last_discovery_smp(&mut disks, 0, &report_general_resp(1, false));
    answer_last_discovery_smp(&mut disks, 0, &spinup_hold_resp());
    for retry in 1..=30 {
        assert_eq!(count_lines(&disks, "EXP P0: done targets=0 aborted=0"), 0, "the retry {retry}");
        disks.pass(200);
        assert_eq!(answer_last_discovery_smp(&mut disks, 0, &spinup_hold_resp()).2, 0x10, "the retry {retry}");
    }
    let (hdr, _, _, _) = read_target_list(&mut disks, 4096);
    assert_eq!((hdr.flags, hdr.total_targets), (0, 1));
    let sent = disks.chip.borrow().sent.len();
    disks.pass(200);
    assert_eq!((sent, disks.chip.borrow().sent.len()), (32, 32));
    // The lines before are those of the link, the device and the start.
    let expected =
        ["EXP P0: DISC p=0 spinup hold", "EXP P0: DISC spinup hold tmo n=1", "EXP P0: done targets=0 aborted=0"];
    assert_eq!(disks.chip.borrow().lines[3..], expected);
}
