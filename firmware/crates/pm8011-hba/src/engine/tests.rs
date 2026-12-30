//! The engine against a host in memory: the tests play the driver of `docs/protocol.md`.

extern crate std;

use core::mem;
use std::boxed::Box;
use std::collections::VecDeque;
use std::string::String;
use std::vec;
use std::vec::Vec;

use pm8011_boot::line::LineBuf;
use pm8011_proto::cfg::{Capabilities, CfgTable, FwVersion, HOST_PAGE_SIZE, Notification, QueueDesc};
use pm8011_proto::crc32::crc32;
use pm8011_proto::queue::{CqCursor, Cqe, Direction, EchoParams, QueueDepth, RingState, Sqe, SqeFlags, StatusCode};
use pm8011_proto::regs::FwState;

use super::HbaEngine;
use crate::bus::{DmaEngine, DmaError, HOST_HALF_OFFSET, HOST_HALF_SIZE, HostBus, TableWord};
use crate::command::STAGING_SIZE;
use crate::flash_bank::BankedFlash;
use crate::flash_cfi::mock::MockNor;
use crate::identity::Identity;
use crate::transport::{Finished, PhyEvents, Request, StubTransport, Transport, TransportOutcome};

mod disks;
mod flash;

const READY: u32 = 0x504d_0002;
const RUNNING: u32 = 0x504d_0003;

const DEPTH: u16 = 16;
/// The DMA address where the memory of the host starts; the queue descriptors are there.
const MEMORY: u64 = 0x10_0000;
const MEMORY_SIZE: usize = 0x30_0000;
/// The DMA address of more memory of the host. Without its high half it is [`MEMORY`], where the bytes are others.
const HIGH_MEMORY: u64 = 0x7f_0010_0000;
const HIGH_MEMORY_SIZE: usize = 0x5_0000;
/// The buffers of the commands.
const SOURCE: u64 = 0x20_0000;
const DESTINATION: u64 = 0x30_0000;

const fn sq_addr(queue: u16) -> u64 {
    MEMORY + 0x1_0000 + 0x2_0000 * queue as u64
}

const fn cq_addr(queue: u16) -> u64 {
    sq_addr(queue) + 0x1_0000
}

/// What the host can see, in the order it happens.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Event {
    Publish,
    Table(TableWord, u32),
    Scratchpad(u32),
    Clear(u32),
    Write(u64, usize),
    Irq(u16),
}

/// An address and the error of every transfer that touches it.
type Fault = Option<(u64, DmaError)>;

/// The host and the registers between it and the engine.
struct MockHostBus {
    memory: Vec<u8>,
    high_memory: Vec<u8>,
    table: [u8; CfgTable::SIZE],
    doorbell: u32,
    words: VecDeque<u32>,
    log: Vec<Event>,
    read_lengths: Vec<usize>,
    /// The number of requests to the DMA engine, with those that failed.
    transfers: usize,
    read_fault: Fault,
    write_fault: Fault,
    irq_result: Result<(), DmaError>,
    quiesce_result: Result<(), DmaError>,
    /// How many times the DMA engine was asked to stop.
    quiesces: usize,
    /// The lines of the log.
    lines: Vec<String>,
    now_ms: u64,
    /// By how much the clock moves each time it is read.
    clock_step_ms: u64,
}

impl MockHostBus {
    fn new() -> Self {
        Self {
            memory: vec![0; MEMORY_SIZE],
            high_memory: vec![0; HIGH_MEMORY_SIZE],
            table: [0xee; CfgTable::SIZE],
            // The bits and the word are left from before the start.
            doorbell: 0x05,
            words: VecDeque::from([0x0000_0003]),
            log: Vec::new(),
            read_lengths: Vec::new(),
            transfers: 0,
            read_fault: None,
            write_fault: None,
            irq_result: Ok(()),
            quiesce_result: Ok(()),
            quiesces: 0,
            lines: Vec::new(),
            now_ms: 0,
            clock_step_ms: 0,
        }
    }

    /// Returns a range of the memory; one outside of it fails the test.
    fn bytes(&mut self, address: u64, length: usize) -> &mut [u8] {
        let (memory, start) = if address < HIGH_MEMORY {
            (&mut self.memory, address - MEMORY)
        } else {
            (&mut self.high_memory, address - HIGH_MEMORY)
        };
        &mut memory[start as usize..][..length]
    }

    fn write(&mut self, address: u64, data: &[u8]) {
        self.bytes(address, data.len()).copy_from_slice(data);
    }

    fn table_word(&self, offset: usize) -> u32 {
        let mut word = [0; 4];
        word.copy_from_slice(&self.table[offset..][..4]);
        u32::from_le_bytes(word)
    }

    fn take_log(&mut self) -> Vec<Event> {
        mem::take(&mut self.log)
    }

    /// Returns the values of the scratchpad and of the table: the state, the state again and the error.
    fn states(&self) -> (Option<u32>, u32, u32) {
        let scratchpad = self.log.iter().rev().find_map(|event| match event {
            Event::Scratchpad(value) => Some(*value),
            Event::Publish | Event::Table(..) | Event::Clear(_) | Event::Write(..) | Event::Irq(_) => None,
        });
        (scratchpad, self.table_word(0x30), self.table_word(0x34))
    }
}

fn check(fault: Fault, address: u64, length: usize) -> Result<(), DmaError> {
    match fault {
        Some((at, error)) if (address..address + length as u64).contains(&at) => Err(error),
        _ => Ok(()),
    }
}

impl DmaEngine for MockHostBus {
    fn dma_read_host(&mut self, host_addr: u64, dst: &mut [u8]) -> Result<(), DmaError> {
        self.transfers += 1;
        check(self.read_fault, host_addr, dst.len())?;
        self.read_lengths.push(dst.len());
        dst.copy_from_slice(self.bytes(host_addr, dst.len()));
        Ok(())
    }

    fn dma_write_host(&mut self, host_addr: u64, src: &[u8]) -> Result<(), DmaError> {
        self.transfers += 1;
        check(self.write_fault, host_addr, src.len())?;
        self.log.push(Event::Write(host_addr, src.len()));
        self.write(host_addr, src);
        Ok(())
    }

    fn quiesce(&mut self) -> Result<(), DmaError> {
        self.quiesces += 1;
        self.quiesce_result
    }
}

impl HostBus for MockHostBus {
    fn publish_table(&mut self, table: &CfgTable) {
        self.log.push(Event::Publish);
        self.table = table.to_bytes();
    }

    fn write_table_word(&mut self, word: TableWord, value: u32) {
        self.log.push(Event::Table(word, value));
        self.table[word.offset()..][..4].copy_from_slice(&value.to_le_bytes());
    }

    fn read_host_half(&mut self) -> [u8; HOST_HALF_SIZE] {
        let mut half = [0; HOST_HALF_SIZE];
        half.copy_from_slice(&self.table[HOST_HALF_OFFSET..]);
        half
    }

    fn write_scratchpad(&mut self, value: u32) {
        self.log.push(Event::Scratchpad(value));
    }

    fn read_doorbell(&mut self) -> u32 {
        self.doorbell
    }

    fn clear_doorbell(&mut self, bits: u32) {
        self.log.push(Event::Clear(bits));
        self.doorbell &= !bits;
    }

    fn pop_doorbell(&mut self) -> Option<u32> {
        self.words.pop_front()
    }

    fn raise_irq(&mut self, vector: u16) -> Result<(), DmaError> {
        self.transfers += 1;
        self.irq_result?;
        self.log.push(Event::Irq(vector));
        Ok(())
    }

    fn now_ms(&mut self) -> u64 {
        self.now_ms += self.clock_step_ms;
        self.now_ms
    }

    fn log_event(&mut self, line: &mut LineBuf) {
        self.lines.push(String::from(line.as_str()));
    }
}

fn identity(subsys_vendor: u16, subsys_device: u16) -> Identity {
    Identity {
        fw_version: FwVersion { major: 1, minor: 2, patch: 3 },
        fw_build: "test build",
        asic_rev: 2,
        ddr_size_mib: 256,
        subsys_vendor,
        subsys_device,
        phy_present_mask: 0xff,
        sas_wwn: 0x5000_0000_0000_0001,
        capabilities: Capabilities::MSIX
            .union(Capabilities::ECHO_DMA)
            .union(Capabilities::LOG_RING)
            .union(Capabilities::FLASH_OPS),
    }
}

/// The engine and the driver on the other side with its places in two queue pairs.
struct Rig<T = StubTransport> {
    engine: HbaEngine<'static, MockHostBus, T, MockNor>,
    sq: [RingState; 2],
    cq: [CqCursor; 2],
}

impl Rig {
    fn started_on(subsys_vendor: u16, subsys_device: u16) -> Self {
        Self::with_transport(identity(subsys_vendor, subsys_device), StubTransport)
    }

    /// Returns a P212 that is ready.
    fn started() -> Self {
        Self::started_on(0x103c, 0x3241)
    }

    /// Returns a P212 with two queue pairs that work.
    fn running() -> Self {
        let mut rig = Self::started();
        rig.configure();
        rig
    }
}

impl<T: Transport> Rig<T> {
    /// Returns a controller that is ready, with an erased flash.
    fn with_transport(identity: Identity, transport: T) -> Self {
        Self::with_flash(identity, transport, BankedFlash::new(MockNor::new(), None))
    }

    fn with_flash(identity: Identity, transport: T, flash: BankedFlash<MockNor>) -> Self {
        let staging = Box::leak(Box::new([0; STAGING_SIZE]));
        let mut engine = HbaEngine::new(MockHostBus::new(), transport, flash, identity, staging);
        engine.start();
        let depth = QueueDepth::new(DEPTH).unwrap();
        Self { engine, sq: [(); 2].map(|()| RingState::new(depth)), cq: [(); 2].map(|()| CqCursor::new(depth)) }
    }

    fn bus(&mut self) -> &mut MockHostBus {
        &mut self.engine.controller.bus
    }

    /// Prepares empty rings and commits a valid configuration.
    fn configure(&mut self) {
        self.configure_with(|_| {});
    }

    /// Prepares empty rings and commits a valid configuration with a change.
    fn configure_with(&mut self, change: impl FnOnce(&mut CfgTable)) {
        let depth = QueueDepth::new(DEPTH).unwrap();
        for queue in 0..2 {
            self.bus().bytes(cq_addr(queue), usize::from(DEPTH) * Cqe::SIZE).fill(0);
            self.write_desc(queue, |_| {});
            self.sq[usize::from(queue)] = RingState::new(depth);
            self.cq[usize::from(queue)] = CqCursor::new(depth);
        }
        self.commit(change);
    }

    /// Writes a valid descriptor of a queue pair with a change.
    fn write_desc(&mut self, queue: u16, change: impl FnOnce(&mut QueueDesc)) {
        let mut desc = QueueDesc {
            sq_dma_addr: sq_addr(queue),
            cq_dma_addr: cq_addr(queue),
            depth: DEPTH,
            msix_vector: queue,
            flags: QueueDesc::ENABLE | QueueDesc::IRQ_ENABLE,
            reserved: 0,
        };
        change(&mut desc);
        self.bus().write(MEMORY + 32 * u64::from(queue), &desc.to_bytes());
    }

    /// Fills the half of the host with a valid configuration and a change, rings the bell and lets the engine see it.
    fn commit(&mut self, change: impl FnOnce(&mut CfgTable)) {
        let bus = self.bus();
        let mut table = CfgTable {
            host_proto_major: 1,
            host_proto_minor: 0,
            host_features: Notification::FEAT_MSIX,
            num_queues: 2,
            queue_depth: DEPTH,
            queue_desc_addr: MEMORY,
            host_page_size: HOST_PAGE_SIZE,
            cmd_timeout_ms: 0,
            ..CfgTable::from_bytes(&bus.table)
        };
        change(&mut table);
        bus.table = table.to_bytes();
        bus.doorbell |= 0x01;
        self.engine.poll();
    }

    /// Asks for a reset and lets the engine see it.
    fn soft_reset(&mut self) {
        self.bus().doorbell |= 0x04;
        self.engine.poll();
    }

    /// Puts a command into a ring and returns the doorbell word for it.
    fn push(&mut self, queue: u16, sqe: &Sqe) -> u32 {
        let slot = self.sq[usize::from(queue)].push().unwrap();
        self.bus().write(sq_addr(queue) + 64 * u64::from(slot), &sqe.to_bytes());
        (u32::from(queue) << 16) | u32::from(self.sq[usize::from(queue)].tail())
    }

    /// Takes the next completion; one that is not there yet fails the test by its phase.
    fn completion(&mut self, queue: u16) -> Cqe {
        let cursor = &mut self.cq[usize::from(queue)];
        let (address, phase) = (cq_addr(queue) + 16 * u64::from(cursor.index()), cursor.phase());
        cursor.advance();
        let mut raw = [0; Cqe::SIZE];
        raw.copy_from_slice(self.bus().bytes(address, Cqe::SIZE));
        let cqe = Cqe::from_bytes(&raw);
        assert_eq!(cqe.phase(), phase, "no new completion in {address:#x}");
        self.sq[usize::from(queue)].set_head(cqe.sq_head).unwrap();
        cqe
    }

    /// Lets the engine take a command from a queue.
    fn submit_in(&mut self, queue: u16, sqe: &Sqe) {
        let word = self.push(queue, sqe);
        self.bus().words.push_back(word);
        self.engine.poll();
    }

    /// Executes a command in a queue.
    fn execute_in(&mut self, queue: u16, sqe: &Sqe) -> Cqe {
        self.submit_in(queue, sqe);
        self.completion(queue)
    }

    /// Executes a command in the queue 0.
    fn execute(&mut self, sqe: &Sqe) -> Cqe {
        self.execute_in(0, sqe)
    }
}

fn nop(tag: u32) -> Sqe {
    Sqe { opcode: 0x0001, tag, ..Sqe::zeroed() }
}

fn echo(length: u32) -> Sqe {
    Sqe {
        opcode: 0x0003,
        flags: SqeFlags::new(Direction::Bidirectional).raw(),
        tag: 0x0ec0,
        data_len: length,
        sgl_addr: SOURCE,
        aux_addr: DESTINATION,
        ..Sqe::zeroed()
    }
}

fn identify() -> Sqe {
    let flags = SqeFlags::new(Direction::FromDevice).raw();
    Sqe { opcode: 0x0002, flags, tag: 7, data_len: 256, sgl_addr: DESTINATION, ..Sqe::zeroed() }
}

/// Returns data whose pieces of 64 KiB differ from each other.
fn pattern(length: u32) -> Vec<u8> {
    (0..length).map(|index| (index % 251) as u8).collect()
}

#[test]
fn the_start_publishes_the_table_and_forgets_what_was_rung_before() {
    let mut rig = Rig::started();
    let bus = rig.bus();
    let expected = [
        Event::Scratchpad(0x504d_0001),
        Event::Publish,
        Event::Clear(0xffff_ffff),
        Event::Table(TableWord::LastError, 0),
        Event::Table(TableWord::ActiveState, READY),
        Event::Scratchpad(READY),
    ];
    assert_eq!(bus.log, expected);
    assert_eq!((bus.doorbell, bus.words.len()), (0, 0));

    #[rustfmt::skip]
    let head = [
        b'P', b'M', b'8', b'0', b'1', b'1', b'H', 0, // signature
        1, 0, 3, 0, 3, 0, 2, 1, // protocol 1.3, firmware 1.2.3
        2, 0, 0, 0, 0, 0, 0, 0, // revision of the chip
        0x86, 2, 0, 0, 0, 0, 0, 0, // MSIX, ECHO_DMA, LOG_RING and FLASH_OPS
        4, 0, 0, 1, 64, 0, 8, 0, // queues, depth, list, PHYs
        0, 0, 0x10, 0, 0, 0, 0, 0, // 1 MiB, heartbeat
        2, 0, 0x4d, 0x50, 0, 0, 0, 0, // state, error
        1, 0, 0, 0, 0, 0, 0, 0x50, // SAS address
        0x3c, 0x10, 0x41, 0x32, 1, 0, 0, 0, // subsystem, board
        0, 0x20, 0, 0, 0, 0x20, 0, 0, // the offset and the size of the log
    ];
    assert_eq!(bus.table[..head.len()], head);
    assert_eq!(bus.table[head.len()..], [0; 256 - 80]);
}

#[test]
fn a_firmware_without_a_log_names_no_place_of_it() {
    let identity = Identity { capabilities: Capabilities::MSIX, ..identity(0x103c, 0x3241) };
    let mut rig = Rig::with_transport(identity, StubTransport);
    assert_eq!((rig.bus().table_word(0x48), rig.bus().table_word(0x4c)), (0, 0));
}

#[test]
fn a_board_is_named_by_its_vendor_and_device() {
    for (vendor, device, subsystem, board) in [
        (0x103c, 0x3241, 0x3241_103c, 1),
        (0x103c, 0x3245, 0x3245_103c, 3),
        (0x103c, 0x9999, 0x9999_103c, 0),
        (0x1000, 0x3241, 0x3241_1000, 0),
    ] {
        let mut rig = Rig::started_on(vendor, device);
        let words = (rig.bus().table_word(0x40), rig.bus().table_word(0x44));
        assert_eq!(words, (subsystem, board), "{vendor:04x}:{device:04x}");
    }
}

#[test]
fn a_wrong_table_leaves_the_controller_ready_with_the_code_of_the_error() {
    type Case = (fn(&mut CfgTable), u32);
    let cases: [Case; 12] = [
        (|table| table.host_proto_major = 2, 1),
        (|table| table.host_proto_minor = 4, 1),
        (|table| table.host_features = 3, 2),
        (|table| table.host_features = 4, 2),
        (|table| table.num_queues = 0, 3),
        (|table| table.num_queues = 5, 3),
        (|table| table.queue_depth = 24, 4),
        (|table| table.queue_depth = 512, 4),
        (|table| table.host_page_size = 8192, 5),
        (|table| table.queue_desc_addr = 0, 6),
        (|table| table.queue_desc_addr = MEMORY + 8, 6),
        (|table| table.queue_desc_addr = 0x1_0000_0000, 6),
    ];
    let mut rig = Rig::started();
    for (index, (change, error)) in cases.into_iter().enumerate() {
        rig.commit(change);
        assert_eq!(rig.bus().states(), (Some(READY), READY, error), "case {index}");
        assert_eq!((rig.engine.state(), rig.bus().doorbell), (FwState::Ready, 0), "case {index}");
    }
    rig.configure();
    assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, 0));
}

#[test]
fn a_wrong_queue_descriptor_is_refused() {
    let cases: [fn(&mut QueueDesc); 8] = [
        |desc| desc.sq_dma_addr = 0,
        |desc| desc.cq_dma_addr += 32,
        // The ring would end above 4 GiB, which the controller has not promised to reach.
        |desc| desc.sq_dma_addr = 0xffff_ffc0,
        |desc| desc.cq_dma_addr = 0xffff_ffc0,
        |desc| desc.depth = 32,
        |desc| desc.msix_vector = 16,
        |desc| desc.flags |= 4,
        |desc| desc.reserved = 1,
    ];
    let mut rig = Rig::started();
    rig.write_desc(0, |_| {});
    for (index, change) in cases.into_iter().enumerate() {
        rig.write_desc(1, change);
        rig.commit(|_| {});
        assert_eq!(rig.bus().states(), (Some(READY), READY, 6), "case {index}");
    }
}

#[test]
fn rings_that_share_memory_are_refused() {
    const REFUSED: (u32, u32) = (READY, 6);
    type Case = (fn(&mut QueueDesc), (u32, u32));
    let cases: [Case; 6] = [
        // The last entry of the ring of the other queue, and the first one behind it.
        (|desc| desc.sq_dma_addr = sq_addr(0) + 0x3c0, REFUSED),
        (|desc| desc.sq_dma_addr = sq_addr(0) + 0x400, (RUNNING, 0)),
        (|desc| desc.cq_dma_addr = sq_addr(0), REFUSED),
        (|desc| desc.cq_dma_addr = cq_addr(0) + 0xc0, REFUSED),
        (|desc| desc.cq_dma_addr = desc.sq_dma_addr + 0x200, REFUSED),
        // The descriptors themselves.
        (|desc| desc.sq_dma_addr = MEMORY, REFUSED),
    ];
    for (index, (change, expected)) in cases.into_iter().enumerate() {
        let mut rig = Rig::started();
        rig.write_desc(0, |_| {});
        rig.write_desc(1, change);
        rig.commit(|_| {});
        let (_, state, error) = rig.bus().states();
        assert_eq!((state, error), expected, "case {index}");
    }
}

#[test]
fn a_disabled_queue_may_name_any_memory() {
    let mut rig = Rig::started();
    rig.write_desc(0, |_| {});
    rig.write_desc(1, |desc| (desc.flags, desc.sq_dma_addr) = (0, sq_addr(0)));
    rig.commit(|_| {});
    assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, 0));
}

/// Returns the identity of a P212 that reaches the memory above 4 GiB.
fn identity_of_64_bits() -> Identity {
    let identity = identity(0x103c, 0x3241);
    Identity { capabilities: identity.capabilities.union(Capabilities::DMA_64BIT), ..identity }
}

#[test]
fn rings_and_buffers_above_4_gib_are_reached() {
    const SQ: u64 = HIGH_MEMORY + 0x1_0000;
    const CQ: u64 = HIGH_MEMORY + 0x2_0000;
    const FROM: u64 = HIGH_MEMORY + 0x3_0000;
    const TO: u64 = HIGH_MEMORY + 0x4_0000;
    let mut rig = Rig::with_transport(identity_of_64_bits(), StubTransport);
    rig.write_desc(0, |desc| (desc.sq_dma_addr, desc.cq_dma_addr) = (SQ, CQ));
    let descriptor = rig.bus().bytes(MEMORY, QueueDesc::SIZE).to_vec();
    rig.bus().bytes(MEMORY, QueueDesc::SIZE).fill(0);
    rig.bus().write(HIGH_MEMORY, &descriptor);
    rig.commit(|table| (table.queue_desc_addr, table.num_queues) = (HIGH_MEMORY, 1));
    assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, 0));

    rig.bus().write(FROM, b"123456789");
    rig.bus().write(SQ, &Sqe { sgl_addr: FROM, aux_addr: TO, ..echo(9) }.to_bytes());
    rig.bus().words.push_back(1);
    rig.engine.poll();
    let mut raw = [0; Cqe::SIZE];
    raw.copy_from_slice(rig.bus().bytes(CQ, Cqe::SIZE));
    let expected = Cqe { tag: 0x0ec0, sq_head: 1, status: 0x0001, residual: 0xcbf4_3926, detail: 0 };
    assert_eq!(Cqe::from_bytes(&raw), expected);
    assert_eq!(rig.bus().bytes(TO, 10), b"123456789\0");
}

#[test]
fn a_ring_in_the_window_of_the_interrupts_is_refused() {
    let mut rig = Rig::with_transport(identity_of_64_bits(), StubTransport);
    rig.write_desc(0, |desc| desc.cq_dma_addr = 0x1c0_0000_0000);
    rig.commit(|table| table.num_queues = 1);
    assert_eq!(rig.bus().states(), (Some(READY), READY, 6));
}

#[test]
fn a_configuration_without_an_enabled_queue_is_refused() {
    let mut rig = Rig::started();
    rig.write_desc(0, |desc| desc.flags = 0);
    rig.write_desc(1, |desc| desc.flags = 0);
    rig.commit(|_| {});
    assert_eq!(rig.bus().states(), (Some(READY), READY, 6));
    assert_eq!(rig.bus().lines, ["CFG ERR 6"]);
}

#[test]
fn queue_descriptors_that_cannot_be_read_have_their_own_error() {
    let mut rig = Rig::started();
    rig.bus().read_fault = Some((MEMORY, DmaError::Timeout));
    rig.commit(|_| {});
    assert_eq!(rig.bus().states(), (Some(READY), READY, 7));
}

#[test]
fn the_host_cannot_raise_the_limits_in_the_shared_table() {
    let mut rig = Rig::started();
    rig.commit(|table| (table.max_queues, table.num_queues) = (16, 5));
    assert_eq!(rig.bus().states(), (Some(READY), READY, 3));
}

#[test]
fn a_commit_shows_the_state_before_it_clears_the_bit() {
    let mut rig = Rig::started();
    rig.bus().take_log();
    rig.configure();
    let expected = [
        Event::Table(TableWord::LastError, 0),
        Event::Table(TableWord::ActiveState, RUNNING),
        Event::Scratchpad(RUNNING),
        Event::Clear(0x01),
    ];
    assert_eq!(rig.bus().log, expected);
}

#[test]
fn a_command_completes_in_its_queue_with_the_vector_of_the_queue() {
    let mut rig = Rig::running();
    rig.bus().take_log();
    let expected = Cqe { tag: 0xaabb_ccdd, sq_head: 1, status: 0x0001, residual: 0, detail: 0 };
    assert_eq!(rig.execute_in(0, &nop(0xaabb_ccdd)), expected);
    assert_eq!(rig.execute_in(1, &nop(0xaabb_ccdd)), expected);
    let expected = [Event::Write(cq_addr(0), 16), Event::Irq(0), Event::Write(cq_addr(1), 16), Event::Irq(1)];
    assert_eq!(rig.bus().log, expected);
}

#[test]
fn a_host_that_polls_gets_no_interrupts() {
    let mut rig = Rig::started();
    rig.write_desc(0, |desc| desc.flags = QueueDesc::ENABLE);
    rig.commit(|table| (table.host_features, table.num_queues) = (Notification::FEAT_POLLING, 1));
    rig.bus().take_log();
    assert_eq!(rig.execute(&nop(1)).code(), Some(StatusCode::Ok));
    assert_eq!(rig.bus().log, [Event::Write(cq_addr(0), 16)]);
}

#[test]
fn a_disabled_queue_is_not_served() {
    let mut rig = Rig::started();
    rig.write_desc(0, |_| {});
    rig.write_desc(1, |desc| desc.flags = 0);
    rig.commit(|_| {});
    rig.bus().take_log();
    let word = rig.push(1, &nop(1));
    rig.bus().words.push_back(word);
    rig.engine.poll();
    assert!(rig.bus().log.is_empty());
    assert_eq!(rig.execute(&nop(2)).tag, 2);
}

#[test]
fn identify_writes_the_data_of_the_board() {
    let mut rig = Rig::running();
    rig.bus().bytes(DESTINATION, 257).fill(0xee);
    let cqe = rig.execute(&identify());
    assert_eq!(cqe, Cqe { tag: 7, sq_head: 1, status: 0x0001, residual: 0, detail: 0 });

    #[rustfmt::skip]
    let head = [
        1, 0, 3, 0, 3, 0, 2, 1, // protocol, firmware
        2, 0, 0, 0, 0, 1, 0, 0, // revision, 256 MiB
        0x86, 2, 0, 0, 0, 0, 0, 0, // capabilities
        1, 0, 0, 0, 0, 0, 0, 0x50, // SAS address
        0xff, 0, 0, 0, 0, 0, 0, 0, // PHYs present, enabled
        0x3c, 0x10, 0x3a, 0x32, 0x3c, 0x10, 0x41, 0x32, // PCI IDs
        1, 0, 8, 0, // board, PHYs of the chip
    ];
    let mut expected = [0; 257];
    expected[..head.len()].copy_from_slice(&head);
    expected[0x40..0x44].copy_from_slice(b"P212");
    expected[0x60..0x6a].copy_from_slice(b"test build");
    // The byte after the data stays as it was.
    expected[256] = 0xee;
    assert_eq!(rig.bus().bytes(DESTINATION, 257), expected);
}

#[test]
fn echo_returns_the_data_and_the_published_check_value() {
    let mut rig = Rig::running();
    rig.bus().write(SOURCE, b"123456789");
    let cqe = rig.execute(&echo(9));
    assert_eq!(cqe, Cqe { tag: 0x0ec0, sq_head: 1, status: 0x0001, residual: 0xcbf4_3926, detail: 0 });
    assert_eq!(rig.bus().bytes(DESTINATION, 10), b"123456789\0");
}

#[test]
fn echo_continues_from_the_seed() {
    let mut rig = Rig::running();
    rig.bus().write(SOURCE, b"56789");
    let cmd = EchoParams { seed: crc32(b"1234"), ..EchoParams::zeroed() }.to_bytes();
    assert_eq!(rig.execute(&Sqe { cmd, ..echo(5) }).residual, 0xcbf4_3926);
}

#[test]
fn echo_moves_long_data_in_pieces() {
    let cases: [(u32, Vec<usize>); 3] =
        [(64, vec![64]), (102_400, vec![65_536, 36_864]), (0x10_0000, vec![65_536; 16])];
    for (length, pieces) in cases {
        let mut rig = Rig::running();
        let data = pattern(length);
        rig.bus().write(SOURCE, &data);
        rig.bus().read_lengths.clear();
        let cqe = rig.execute(&echo(length));
        assert_eq!((cqe.code(), cqe.residual), (Some(StatusCode::Ok), crc32(&data)), "{length}");
        assert!(rig.bus().bytes(DESTINATION, data.len()) == data, "the data of {length} bytes differs");
        // The first read is the command itself.
        assert_eq!(rig.bus().read_lengths[1..], pieces);
    }
}

#[test]
fn a_command_with_a_wrong_field_is_refused_and_moves_no_data() {
    type Case = (Sqe, fn(&mut Sqe));
    let cases: [Case; 13] = [
        (nop(1), |sqe| sqe.data_len = 1),
        (nop(1), |sqe| sqe.cmd[31] = 1),
        (nop(1), |sqe| sqe.flags = 1 << 4),
        (identify(), |sqe| sqe.data_len = 255),
        (identify(), |sqe| sqe.flags = 1),
        (identify(), |sqe| sqe.sgl_addr = 0xffff_ff80),
        (echo(64), |sqe| sqe.data_len = 0),
        (echo(64), |sqe| sqe.data_len = 0x10_0001),
        (echo(64), |sqe| sqe.aux_addr = SOURCE + 63),
        (echo(64), |sqe| sqe.sgl_addr = 0x1_0000_0000),
        (echo(64), |sqe| sqe.flags |= SqeFlags::SGL_INDIRECT),
        (echo(64), |sqe| sqe.target_id = 1),
        (echo(64), |sqe| sqe.cmd[4] = 1),
    ];
    let mut rig = Rig::running();
    for (index, (mut sqe, change)) in cases.into_iter().enumerate() {
        change(&mut sqe);
        rig.bus().take_log();
        let cqe = rig.execute(&sqe);
        let result = (cqe.code(), cqe.residual, cqe.detail);
        assert_eq!(result, (Some(StatusCode::InvalidParam), 0, 0), "case {index}");
        assert_eq!(rig.bus().log.len(), 2, "case {index}: more than the completion and its interrupt");
    }
    assert_eq!(rig.execute(&nop(1)).code(), Some(StatusCode::Ok));
}

#[test]
fn a_failed_transfer_of_data_fails_only_its_command() {
    let mut rig = Rig::running();
    let result = |cqe: Cqe| (cqe.code(), cqe.residual, cqe.detail);

    rig.bus().read_fault = Some((SOURCE + 70_000, DmaError::Engine(0x155)));
    assert_eq!(result(rig.execute(&echo(102_400))), (Some(StatusCode::DmaError), 0, 0x155));
    rig.bus().read_fault = None;
    rig.bus().write_fault = Some((DESTINATION, DmaError::Timeout));
    assert_eq!(result(rig.execute(&echo(64))), (Some(StatusCode::DmaError), 0, 0x8000_0000));
    assert_eq!(result(rig.execute(&identify())), (Some(StatusCode::DmaError), 0, 0x8000_0000));
    rig.bus().write_fault = None;
    assert_eq!(rig.execute(&echo(64)).code(), Some(StatusCode::Ok));
    assert_eq!(rig.engine.state(), FwState::Running);
}

#[test]
fn a_command_stops_when_the_time_of_the_configuration_is_over() {
    for (limit, status) in [(100, StatusCode::Timeout), (0, StatusCode::Ok), (1000, StatusCode::Ok)] {
        let mut rig = Rig::started();
        rig.write_desc(0, |_| {});
        rig.commit(|table| (table.cmd_timeout_ms, table.num_queues) = (limit, 1));
        // Each of the three pieces takes 60 ms.
        rig.bus().clock_step_ms = 60;
        assert_eq!(rig.execute(&echo(0x3_0000)).code(), Some(status), "limit {limit}");
    }
}

#[test]
fn the_rings_wrap_and_the_phase_flips_with_each_lap() {
    let mut rig = Rig::running();
    let phases = [1, 0, 1];
    for tag in 0..40 {
        let cqe = rig.execute(&nop(tag));
        let expected = (tag, ((tag + 1) % 16) as u16, phases[tag as usize / 16]);
        assert_eq!((cqe.tag, cqe.sq_head, cqe.status), expected);
    }
}

#[test]
fn one_doorbell_word_covers_a_full_ring() {
    let mut rig = Rig::running();
    let words: Vec<u32> = (0..15).map(|tag| rig.push(0, &nop(tag))).collect();
    // The host may ring once for many commands.
    rig.bus().words.push_back(words[14]);
    for _ in 0..15 {
        rig.engine.poll();
    }
    let tags: Vec<u32> = (0..15).map(|_| rig.completion(0).tag).collect();
    assert_eq!(tags, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14]);
}

#[test]
fn a_command_the_firmware_does_not_have_is_told_from_an_unknown_one() {
    let mut rig = Rig::running();
    let cqe = rig.execute(&Sqe { opcode: 0x0099, ..nop(5) });
    assert_eq!(cqe, Cqe { tag: 5, sq_head: 1, status: 0x0003, residual: 0, detail: 0 });
    // The commands to the disks, from PHY_INFO to SMP_EXEC.
    for opcode in [0x0010, 0x0011, 0x0020, 0x0021, 0x0022, 0x0023] {
        let cqe = rig.execute(&Sqe { opcode, ..nop(6) });
        let result = (cqe.code(), cqe.residual, cqe.detail);
        assert_eq!(result, (Some(StatusCode::Unsupported), 0, 0), "{opcode:#06x}");
    }
}

/// A transport without disks whose PHYs change or broadcast when the test says so.
struct EventTransport {
    phy_change: u16,
    broadcast: u16,
}

impl Transport for EventTransport {
    fn capabilities(&self) -> Capabilities {
        Capabilities::AEN
    }

    fn enabled_phys(&self) -> u32 {
        0
    }

    fn submit(&mut self, _request: &Request<'_>, _dma: &mut impl DmaEngine) -> Option<TransportOutcome> {
        Some(TransportOutcome::from_status(StatusCode::Unsupported))
    }

    fn poll(&mut self, _now_ms: u64, _dma: &mut impl DmaEngine) -> Option<Finished> {
        None
    }

    fn take_phy_events(&mut self) -> PhyEvents {
        PhyEvents { phy_change_mask: mem::take(&mut self.phy_change), broadcast_mask: mem::take(&mut self.broadcast) }
    }

    fn reset(&mut self, _now_ms: u64) -> Result<(), DmaError> {
        Ok(())
    }
}

/// Returns a controller with two queue pairs that work and an empty log.
fn with_events() -> Rig<EventTransport> {
    let mut rig = Rig::with_transport(identity(0x103c, 0x3241), EventTransport { phy_change: 0, broadcast: 0 });
    rig.configure();
    rig.bus().take_log();
    rig
}

impl Rig<EventTransport> {
    /// Lets the PHYs change and the engine see it.
    fn change_phys(&mut self, phys: u16) {
        self.engine.controller.transport.phy_change = phys;
        self.engine.poll();
    }

    /// Lets the PHYs report a broadcast and the engine see it.
    fn broadcast_phys(&mut self, phys: u16) {
        self.engine.controller.transport.broadcast = phys;
        self.engine.poll();
    }
}

fn async_event(tag: u32) -> Sqe {
    Sqe { opcode: 0x0005, tag, ..Sqe::zeroed() }
}

#[test]
fn an_event_completes_the_command_that_waits_for_it() {
    let mut rig = with_events();
    rig.submit_in(0, &async_event(1));
    rig.engine.poll();
    assert!(rig.bus().log.is_empty());
    rig.change_phys(0x0081);
    assert_eq!(rig.bus().log, [Event::Write(cq_addr(0), 16), Event::Irq(0)]);
    let expected = Cqe { tag: 1, sq_head: 1, status: 0x0001, residual: 0, detail: 0x0001_0081 };
    assert_eq!(rig.completion(0), expected);

    // The event is told once.
    rig.bus().take_log();
    rig.submit_in(0, &async_event(2));
    assert!(rig.bus().log.is_empty());
    // Other commands go past the one that waits.
    assert_eq!(rig.execute(&nop(3)).tag, 3);
    rig.change_phys(0x0002);
    assert_eq!((rig.completion(0).tag, rig.bus().table_word(0x34)), (2, 0));
}

#[test]
fn events_without_a_command_add_up_for_the_next_one() {
    let mut rig = with_events();
    rig.change_phys(0x0001);
    rig.change_phys(0x0004);
    assert!(rig.bus().log.is_empty());
    let cqe = rig.execute(&async_event(1));
    assert_eq!((cqe.tag, cqe.code(), cqe.detail), (1, Some(StatusCode::Ok), 0x0001_0005));

    // Broadcast alone sets EVENT_BROADCAST (bit 17); combined sets both flags.
    rig.broadcast_phys(0x0008);
    let cqe = rig.execute(&async_event(2));
    assert_eq!((cqe.tag, cqe.code(), cqe.detail), (2, Some(StatusCode::Ok), 0x0002_0008));

    rig.change_phys(0x0001);
    rig.broadcast_phys(0x0004);
    let cqe = rig.execute(&async_event(3));
    assert_eq!((cqe.tag, cqe.code(), cqe.detail), (3, Some(StatusCode::Ok), 0x0003_0005));
}

#[test]
fn a_second_command_that_would_wait_is_busy() {
    let mut rig = with_events();
    rig.submit_in(0, &async_event(1));
    let cqe = rig.execute(&async_event(2));
    assert_eq!((cqe.tag, cqe.code(), cqe.detail), (2, Some(StatusCode::Busy), 0));
    rig.change_phys(0x0001);
    let cqe = rig.completion(0);
    assert_eq!((cqe.tag, cqe.detail), (1, 0x0001_0001));
}

#[test]
fn an_async_event_waits_only_in_the_queue_0_and_without_data() {
    let mut rig = with_events();
    assert_eq!(rig.execute_in(1, &async_event(1)).code(), Some(StatusCode::InvalidParam));
    let wrong = Sqe { target_id: 1, ..async_event(2) };
    assert_eq!(rig.execute(&wrong).code(), Some(StatusCode::InvalidParam));
}

#[test]
fn an_async_event_waits_longer_than_the_time_of_the_configuration() {
    let mut rig = with_events();
    rig.soft_reset();
    rig.write_desc(0, |_| {});
    rig.sq[0] = RingState::new(QueueDepth::new(DEPTH).unwrap());
    rig.commit(|table| (table.cmd_timeout_ms, table.num_queues) = (100, 1));
    rig.bus().take_log();
    rig.submit_in(0, &async_event(1));
    rig.bus().now_ms = 60_000;
    rig.engine.poll();
    assert_eq!(rig.bus().log, [Event::Table(TableWord::Heartbeat, 1)]);
}

#[test]
fn a_soft_reset_forgets_the_events_and_the_command_that_waits() {
    let mut rig = with_events();
    rig.submit_in(0, &async_event(1));
    rig.engine.controller.transport.phy_change = 0x0001;
    rig.engine.controller.transport.broadcast = 0x0004;
    rig.soft_reset();
    rig.configure();
    rig.bus().take_log();
    rig.change_phys(0x0002);
    assert!(rig.bus().log.is_empty());
    let cqe = rig.execute(&async_event(2));
    assert_eq!((cqe.tag, cqe.detail), (2, 0x0001_0002));
}

#[test]
fn a_commit_in_another_state_is_logged_and_changes_nothing() {
    let mut rig = Rig::running();
    rig.commit(|table| table.num_queues = 0);
    assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, 0));
    assert_eq!(rig.bus().doorbell, 0);
    assert_eq!(rig.bus().lines, ["CFG ignored, state 0x504d0003"]);
}

#[test]
fn a_doorbell_word_out_of_range_changes_nothing() {
    let mut rig = Rig::running();
    rig.bus().take_log();
    // A queue above the protocol, one that is not configured, a tail equal to the depth.
    rig.bus().words.extend([0x0010_0001, 0x0003_0001, 0x0000_0010]);
    rig.engine.poll();
    assert!(rig.bus().log.is_empty());
    assert_eq!(rig.execute(&nop(9)).tag, 9);
}

#[test]
fn a_soft_reset_drops_the_queues_and_a_new_handshake_starts_from_slot_0() {
    let mut rig = Rig::running();
    rig.execute(&nop(1));
    let word = rig.push(0, &nop(2));
    rig.bus().words.push_back(word);
    rig.bus().take_log();
    rig.soft_reset();
    let expected = [
        Event::Table(TableWord::LastError, 0),
        Event::Table(TableWord::ActiveState, READY),
        Event::Scratchpad(READY),
        Event::Clear(0x05),
    ];
    assert_eq!(rig.bus().log, expected);
    assert_eq!((rig.bus().doorbell, rig.bus().words.len()), (0, 0));

    rig.configure();
    assert_eq!(rig.execute(&nop(3)), Cqe { tag: 3, sq_head: 1, status: 0x0001, residual: 0, detail: 0 });
}

#[test]
fn a_commit_together_with_a_reset_is_forgotten() {
    let mut rig = Rig::running();
    rig.bus().doorbell = 0x04;
    rig.commit(|_| {});
    assert_eq!((rig.engine.state(), rig.bus().doorbell), (FwState::Ready, 0));
    rig.engine.poll();
    assert_eq!(rig.engine.state(), FwState::Ready);
}

#[test]
fn a_commit_to_running_queues_is_ignored() {
    let mut rig = Rig::running();
    rig.execute(&nop(1));
    rig.commit(|table| table.num_queues = 0);
    assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, 0));
    assert_eq!(rig.bus().doorbell, 0);
    // The ring goes on from its place.
    assert_eq!(rig.execute(&nop(2)).sq_head, 2);
}

#[test]
fn a_queue_that_cannot_be_served_is_a_fault_until_a_reset() {
    type Case = (fn(&mut MockHostBus), u32);
    let cases: [Case; 3] = [
        (|bus| bus.read_fault = Some((sq_addr(0), DmaError::Timeout)), 0x10),
        (|bus| bus.write_fault = Some((cq_addr(0), DmaError::Engine(1))), 0x11),
        (|bus| bus.irq_result = Err(DmaError::Timeout), 0x12),
    ];
    for (break_bus, code) in cases {
        let mut rig = Rig::running();
        break_bus(rig.bus());
        let quiesces = rig.bus().quiesces;
        let word = rig.push(0, &nop(1));
        rig.bus().words.push_back(word);
        rig.engine.poll();
        assert_eq!(rig.bus().states(), (Some(0x504d_e000 | code), 0x504d_e000 | code, code));
        assert_eq!(rig.bus().lines, [std::format!("FAULT {code:#x}")]);

        let bus = rig.bus();
        (bus.read_fault, bus.write_fault, bus.irq_result) = (None, None, Ok(()));
        rig.commit(|_| {});
        assert_eq!((rig.engine.state(), rig.bus().doorbell), (FwState::Fault(code as u8), 0), "a commit is no reset");
        // The disks share the DMA engine, so nobody touches it before the reset has stopped them.
        assert_eq!(rig.bus().quiesces, quiesces);

        rig.soft_reset();
        assert_eq!(rig.bus().quiesces, quiesces + 1);
        assert_eq!(rig.bus().states(), (Some(READY), READY, 0));
        rig.configure();
        assert_eq!(rig.execute(&nop(2)).tag, 2);
    }
}

#[test]
fn a_reset_is_not_confirmed_while_a_transfer_may_run() {
    let mut rig = Rig::running();
    rig.bus().quiesce_result = Err(DmaError::Timeout);
    rig.soft_reset();
    assert_eq!(rig.bus().states(), (Some(0x504d_e013), 0x504d_e013, 0x13));
    assert_eq!(rig.bus().doorbell, 0x04);

    rig.bus().quiesce_result = Ok(());
    rig.engine.poll();
    assert_eq!(rig.bus().states(), (Some(READY), READY, 0));
    assert_eq!(rig.bus().doorbell, 0);
}

#[test]
fn the_heartbeat_grows_twice_a_second_in_every_state() {
    let mut rig = Rig::started();
    for (now, beats) in [(499, 0), (500, 1), (999, 1), (1000, 2)] {
        rig.bus().now_ms = now;
        rig.engine.poll();
        assert_eq!(rig.bus().table_word(0x2c), beats, "{now} ms");
    }
    rig.configure();
    rig.bus().now_ms = 1500;
    rig.engine.poll();
    assert_eq!(rig.bus().table_word(0x2c), 3);
}
