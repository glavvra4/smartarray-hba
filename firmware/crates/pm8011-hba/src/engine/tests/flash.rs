//! The commands of the flash from the ring of the host to the chip, which is a mock here.

extern crate std;

use std::vec;

use pm8011_proto::cfg::CfgTable;
use pm8011_proto::flash::{FlashBank, FlashInfoData, FlashRwParams, FlashSwitchParams};
use pm8011_proto::queue::{Cqe, Direction, Sqe, SqeFlags, StatusCode};

use super::{DESTINATION, Event, READY, RUNNING, Rig, SOURCE, identity, pattern};
use crate::bus::{DmaError, TableWord};
use crate::flash_bank::BankedFlash;
use crate::flash_cfi::mock::{Breakdown, MockNor, Sectors};
use crate::transport::StubTransport;

/// Returns a P212 with two queue pairs that work and valid containers in both banks.
fn running(booted: Option<FlashBank>, selector: u8) -> Rig {
    running_with(booted, selector, |_| {})
}

/// The same with a chip that was changed before the start: the driver asks it only once what it is.
fn running_with(booted: Option<FlashBank>, selector: u8, change: fn(&mut MockNor)) -> Rig {
    let mut chip = MockNor::new();
    chip.put_image(FlashBank::First);
    chip.put_image(FlashBank::Second);
    chip.flash[0x40_0000] = selector;
    change(&mut chip);
    let mut rig = Rig::with_flash(identity(0x103c, 0x3241), StubTransport, BankedFlash::new(chip, booted));
    rig.configure();
    rig
}

fn chip(rig: &mut Rig) -> &mut MockNor {
    rig.engine.controller.flash.bus()
}

fn info() -> Sqe {
    let flags = SqeFlags::new(Direction::FromDevice).raw();
    Sqe { opcode: 0x0030, flags, tag: 0x30, data_len: 64, sgl_addr: DESTINATION, ..Sqe::zeroed() }
}

fn read(offset: u32, data_len: u32) -> Sqe {
    let flags = SqeFlags::new(Direction::FromDevice).raw();
    let cmd = FlashRwParams { offset, ..FlashRwParams::zeroed() }.to_bytes();
    Sqe { opcode: 0x0031, flags, tag: 0x31, data_len, sgl_addr: DESTINATION, cmd, ..Sqe::zeroed() }
}

fn write(offset: u32) -> Sqe {
    let flags = SqeFlags::new(Direction::ToDevice).raw();
    let cmd = FlashRwParams { offset, ..FlashRwParams::zeroed() }.to_bytes();
    Sqe { opcode: 0x0032, flags, tag: 0x32, data_len: 0x1_0000, sgl_addr: SOURCE, cmd, ..Sqe::zeroed() }
}

fn switch(target_bank: u8) -> Sqe {
    let cmd = FlashSwitchParams { target_bank, magic: *b"SWB", ..FlashSwitchParams::zeroed() }.to_bytes();
    Sqe { opcode: 0x0033, tag: 0x33, cmd, ..Sqe::zeroed() }
}

/// Returns the status and the detail of a completion.
fn result(cqe: &Cqe) -> (StatusCode, u32) {
    (cqe.code().unwrap(), cqe.detail)
}

fn info_data(rig: &mut Rig) -> FlashInfoData {
    assert_eq!(result(&rig.execute(&info())), (StatusCode::Ok, 0));
    let mut raw = [0; 64];
    raw.copy_from_slice(rig.bus().bytes(DESTINATION, 64));
    FlashInfoData::from_bytes(&raw)
}

#[test]
fn the_info_describes_the_chip_and_its_banks() {
    let mut rig = running(Some(FlashBank::First), 2);
    chip(&mut rig).flash[0x42_0000] ^= 1;
    let mut expected = FlashInfoData {
        manuf_id: 0x00c2,
        device_id: 0x22cb,
        total_size: 0x80_0000,
        sector_size: 0x1_0000,
        bank_size: 0x40_0000,
        active_bank: 2,
        booted_bank: 1,
        bank1_valid: 1,
        bank2_valid: 0,
        ..FlashInfoData::zeroed()
    };
    expected.bank1_header[..12].copy_from_slice(b"SANDMAN 1.00");
    expected.bank2_header[..12].copy_from_slice(b"SANDMAN 1.00");
    assert_eq!(info_data(&mut rig), expected);
}

#[test]
fn a_read_returns_any_range_of_the_flash() {
    let mut rig = running(None, 1);
    chip(&mut rig).flash[0x7f_0000..].copy_from_slice(&pattern(0x1_0000));
    for (offset, length) in [(0x7f_0000, 0x1_0000), (0x7f_ffff, 1), (0x7f_0003, 6)] {
        rig.bus().bytes(DESTINATION, 0x1_0001).fill(0xee);
        assert_eq!(result(&rig.execute(&read(offset, length))), (StatusCode::Ok, 0), "{offset:#x}");
        let expected = chip(&mut rig).flash[offset as usize..][..length as usize].to_vec();
        assert!(rig.bus().bytes(DESTINATION, expected.len()) == expected, "{offset:#x}");
        assert_eq!(rig.bus().bytes(DESTINATION + u64::from(length), 1), [0xee], "{offset:#x}");
    }
}

#[test]
fn a_write_replaces_a_sector_of_the_free_bank() {
    for (bank, offset) in [(FlashBank::First, 0x41_0000), (FlashBank::Second, 0x3f_0000)] {
        let mut rig = running(Some(bank), bank as u8);
        let data = pattern(0x1_0000);
        rig.bus().write(SOURCE, &data);
        assert_eq!(result(&rig.execute(&write(offset))), (StatusCode::Ok, 0), "{offset:#x}");
        assert!(chip(&mut rig).flash[offset as usize..][..0x1_0000] == data, "{offset:#x}");
        assert_eq!(chip(&mut rig).erased, [offset]);
    }
}

#[test]
fn a_write_to_a_protected_sector_does_not_reach_the_chip() {
    let (first, second) = (Some(FlashBank::First), Some(FlashBank::Second));
    for (booted, selector, offset, status) in [
        // The ILA, the selector and the bank that runs.
        (second, 2, 0x00_0000, StatusCode::InvalidParam),
        (first, 1, 0x40_0000, StatusCode::InvalidParam),
        (first, 1, 0x01_0000, StatusCode::InvalidParam),
        (second, 2, 0x41_0000, StatusCode::InvalidParam),
        // No sector.
        (first, 1, 0x41_8000, StatusCode::InvalidParam),
        (first, 1, 0x80_0000, StatusCode::InvalidParam),
        // The host has switched the bank, or the selector is broken.
        (first, 2, 0x01_0000, StatusCode::Busy),
        (first, 2, 0x41_0000, StatusCode::Busy),
        (first, 0xff, 0x41_0000, StatusCode::Busy),
    ] {
        let mut rig = running(booted, selector);
        assert_eq!(result(&rig.execute(&write(offset))), (status, 0), "{offset:#x} {selector}");
        assert_eq!((chip(&mut rig).erased.len(), chip(&mut rig).programmed), (0, 0), "{offset:#x} {selector}");
    }
}

#[test]
fn a_chip_that_is_not_known_is_only_read() {
    let changes: [fn(&mut MockNor); 4] = [
        // Other commands, 4 MiB, sectors of 128 KiB, and no table with an ID that is not known.
        |chip| chip.cfi.as_mut().unwrap().cmdset = 0x0102,
        |chip| set_regions(chip, 22, (64, 0x1_0000)),
        |chip| set_regions(chip, 23, (64, 0x2_0000)),
        |chip| (chip.cfi, chip.ids) = (None, (0x0001, 0x227e)),
    ];
    for (index, change) in changes.into_iter().enumerate() {
        let mut rig = running_with(None, 1, change);
        assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::Unsupported, 0), "case {index}");
        assert_eq!(result(&rig.execute(&switch(2))), (StatusCode::Unsupported, 0), "case {index}");
        assert!(chip(&mut rig).erased.is_empty(), "case {index}");
        assert_eq!(info_data(&mut rig).bank1_valid, 1, "case {index}");
    }
}

#[test]
fn the_info_of_any_chip_has_its_id_and_the_sizes_of_the_protocol() {
    let mut rig = running_with(None, 1, |chip| {
        chip.ids = (0x0001, 0x227e);
        set_regions(chip, 24, (256, 0x1_0000));
    });
    let info = info_data(&mut rig);
    assert_eq!((info.manuf_id, info.device_id), (0x0001, 0x227e));
    assert_eq!((info.total_size, info.sector_size), (0x80_0000, 0x1_0000));
}

/// Makes the CFI of a chip list one region.
fn set_regions(chip: &mut MockNor, size_shift: u8, region: Sectors) {
    let table = chip.cfi.as_mut().unwrap();
    (table.size_shift, table.regions) = (size_shift, vec![region]);
}

#[test]
fn a_failure_of_the_chip_reaches_the_host_with_its_place() {
    let cases = [(Breakdown::Hang, 0x0141_0002), (Breakdown::Report, 0x0241_0002), (Breakdown::Corrupt, 0x0341_0002)];
    for (breakdown, detail) in cases {
        let mut rig = running(None, 1);
        rig.bus().write(SOURCE, &pattern(0x1_0000));
        chip(&mut rig).breakdown = Some((0x41_0002, breakdown));
        assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::DeviceError, detail), "{breakdown:?}");
        // The next try works.
        chip(&mut rig).breakdown = None;
        assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::Ok, 0), "{breakdown:?}");
    }
}

#[test]
fn data_that_was_not_read_from_the_host_is_not_written() {
    let mut rig = running(None, 1);
    rig.bus().read_fault = Some((SOURCE, DmaError::Engine(0x155)));
    assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::DmaError, 0x155));
    assert!(chip(&mut rig).erased.is_empty());
}

#[test]
fn a_switch_rewrites_only_the_selector_and_locks_the_banks() {
    let mut rig = running(Some(FlashBank::First), 1);
    let before = chip(&mut rig).flash.clone();
    assert_eq!(result(&rig.execute(&switch(2))), (StatusCode::Ok, 0));
    let mut expected = vec![0xff_u8; 0x1_0000];
    (expected[0], expected[0xffff]) = (2, 0xfc);
    let after = &chip(&mut rig).flash;
    assert!(after[0x40_0000..0x41_0000] == expected, "the selector differs");
    assert!(after[..0x40_0000] == before[..0x40_0000] && after[0x41_0000..] == before[0x41_0000..]);

    let info = info_data(&mut rig);
    assert_eq!((info.active_bank, info.booted_bank), (2, 1));
    assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::Busy, 0));
    // The way back is open.
    assert_eq!(result(&rig.execute(&switch(1))), (StatusCode::Ok, 0));
    assert_eq!(info_data(&mut rig).active_bank, 1);
}

#[test]
fn a_bank_without_a_valid_image_is_not_selected() {
    let mut rig = running(None, 1);
    chip(&mut rig).flash[0x50_0000] ^= 1;
    assert_eq!(result(&rig.execute(&switch(2))), (StatusCode::InvalidParam, 0));
    assert!(chip(&mut rig).erased.is_empty());
}

/// The state of a firmware whose DMA engine does not stop.
const QUIESCE_FAULT: u32 = 0x504d_e013;
const EMERGENCY_MAGIC: u32 = 0x504d_5357;

/// Returns a P212 that has started from the bank 2 and whose DMA engine hangs. The reset stays pending.
fn with_broken_dma(change: fn(&mut MockNor)) -> Rig {
    let mut rig = running_with(Some(FlashBank::Second), 2, change);
    rig.bus().quiesce_result = Err(DmaError::Timeout);
    rig.soft_reset();
    assert_eq!(rig.bus().states(), (Some(QUIESCE_FAULT), QUIESCE_FAULT, 0x13));
    rig
}

/// Writes a request for an emergency switch, rings the bell and lets the engine see it.
fn emergency_switch(rig: &mut Rig, emergency_magic: u32, emergency_bank: u32) {
    let bus = rig.bus();
    let table = CfgTable { emergency_magic, emergency_bank, ..CfgTable::from_bytes(&bus.table) };
    bus.table = table.to_bytes();
    bus.doorbell |= 0x08;
    rig.engine.poll();
}

#[test]
fn an_emergency_switch_after_a_fault_of_the_dma_makes_no_transfer() {
    let mut rig = with_broken_dma(|_| {});
    let transfers = rig.bus().transfers;
    emergency_switch(&mut rig, EMERGENCY_MAGIC, 1);
    assert_eq!(rig.bus().states(), (Some(QUIESCE_FAULT), QUIESCE_FAULT, 0));
    // The reset is still pending, and its next failure does not hide the result.
    assert_eq!(rig.bus().doorbell, 0x04);
    rig.engine.poll();
    assert_eq!(rig.bus().states(), (Some(QUIESCE_FAULT), QUIESCE_FAULT, 0));

    assert_eq!(rig.bus().transfers, transfers);
    assert_eq!((chip(&mut rig).flash[0x40_0000], chip(&mut rig).erased.as_slice()), (1, &[0x40_0000][..]));
}

#[test]
fn an_emergency_switch_stops_the_queues_first() {
    let mut rig = running(Some(FlashBank::Second), 2);
    rig.bus().take_log();
    emergency_switch(&mut rig, EMERGENCY_MAGIC, 1);
    let expected = [
        Event::Table(TableWord::LastError, 0),
        Event::Table(TableWord::ActiveState, READY),
        Event::Scratchpad(READY),
        Event::Table(TableWord::LastError, 0),
        Event::Clear(0x08),
    ];
    assert_eq!(rig.bus().log, expected);
    assert_eq!(chip(&mut rig).flash[0x40_0000], 1);
}

#[test]
fn an_emergency_switch_whose_reset_fails_selects_the_bank_and_leaves_the_fault() {
    let mut rig = running(Some(FlashBank::Second), 2);
    rig.bus().quiesce_result = Err(DmaError::Timeout);
    emergency_switch(&mut rig, EMERGENCY_MAGIC, 1);
    assert_eq!(rig.bus().states(), (Some(QUIESCE_FAULT), QUIESCE_FAULT, 0x13));
    assert_eq!((rig.bus().doorbell, chip(&mut rig).flash[0x40_0000]), (0, 1));
}

#[test]
fn the_heart_beats_while_the_chip_is_busy() {
    let mut rig = running(None, 1);
    chip(&mut rig).breakdown = Some((0x41_0000, Breakdown::Hang));
    rig.bus().take_log();
    rig.bus().clock_step_ms = 1;
    // The driver looks 50000 times at an erase that hangs, and the clock moves by 1 ms with each look.
    assert_eq!(result(&rig.execute(&write(0x41_0000))), (StatusCode::DeviceError, 0x0141_0000));
    let is_beat = |event: &&Event| matches!(event, Event::Table(TableWord::Heartbeat, _));
    assert_eq!(rig.bus().log.iter().filter(is_beat).count(), 100);
}

#[test]
fn a_wrong_emergency_request_changes_nothing() {
    for (magic, bank, code) in [(0, 1, 0x20), (EMERGENCY_MAGIC, 3, 0x21)] {
        let mut rig = running(Some(FlashBank::Second), 2);
        emergency_switch(&mut rig, magic, bank);
        assert_eq!(rig.bus().states(), (Some(RUNNING), RUNNING, code), "{code:#x}");
        assert_eq!(rig.bus().doorbell, 0, "{code:#x}");
        assert!(chip(&mut rig).erased.is_empty(), "{code:#x}");
        // The queues go on.
        assert_eq!(info_data(&mut rig).active_bank, 2, "{code:#x}");
    }
}

#[test]
fn an_emergency_switch_that_fails_leaves_its_code() {
    type Case = (fn(&mut MockNor), u32, usize);
    let cases: [Case; 6] = [
        (|chip| chip.flash[0x2_0000] ^= 1, 0x22, 0),
        (|chip| (chip.cfi, chip.ids) = (None, (0x0001, 0x227e)), 0x23, 0),
        (|chip| set_regions(chip, 23, (64, 0x2_0000)), 0x23, 0),
        (|chip| chip.breakdown = Some((0x40_fffe, Breakdown::Hang)), 0x24, 1),
        (|chip| chip.breakdown = Some((0x40_fffe, Breakdown::Report)), 0x25, 1),
        (|chip| chip.breakdown = Some((0x40_fffe, Breakdown::Corrupt)), 0x26, 1),
    ];
    for (break_chip, code, erased) in cases {
        let mut rig = with_broken_dma(break_chip);
        emergency_switch(&mut rig, EMERGENCY_MAGIC, 1);
        assert_eq!(rig.bus().states(), (Some(QUIESCE_FAULT), QUIESCE_FAULT, code));
        assert_eq!((rig.bus().doorbell, chip(&mut rig).erased.len()), (0x04, erased), "{code:#x}");
    }
}

#[test]
fn a_command_of_the_flash_with_a_wrong_field_is_refused() {
    type Case = (Sqe, fn(&mut Sqe));
    let cases: [Case; 16] = [
        (info(), |sqe| sqe.data_len = 63),
        (info(), |sqe| sqe.cmd[0] = 1),
        (info(), |sqe| sqe.aux_addr = SOURCE),
        (read(0, 64), |sqe| sqe.data_len = 0),
        (read(0, 64), |sqe| sqe.data_len = 0x1_0001),
        (read(0x7f_ffff, 1), |sqe| sqe.data_len = 2),
        (read(0xffff_ffff, 1), |_| {}),
        (read(0, 64), |sqe| sqe.cmd[4] = 1),
        (read(0, 64), |sqe| sqe.sgl_addr = 0x1_0000_0000),
        (write(0x41_0000), |sqe| sqe.data_len = 0x8000),
        (write(0x41_0000), |sqe| sqe.cmd[31] = 1),
        (write(0x41_0000), |sqe| sqe.flags |= SqeFlags::SGL_INDIRECT),
        (switch(2), |sqe| sqe.cmd[0] = 3),
        (switch(2), |sqe| sqe.cmd[3] = b'X'),
        (switch(2), |sqe| sqe.cmd[4] = 1),
        (switch(2), |sqe| sqe.data_len = 1),
    ];
    let mut rig = running(None, 1);
    for (index, (mut sqe, change)) in cases.into_iter().enumerate() {
        change(&mut sqe);
        assert_eq!(result(&rig.execute(&sqe)), (StatusCode::InvalidParam, 0), "case {index}");
    }
    assert!(chip(&mut rig).erased.is_empty());
}
