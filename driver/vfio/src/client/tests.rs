use std::time::Duration;

use pm8011_proto::flash::FlashBank;
use pm8011_proto::queue::Opcode;
use pm8011_proto::regs::FwState;
use pm8011_proto::sas::{PhyAction, TargetResetAction};

use super::{
    AtaIdentity, CardBackend, Client, ClientError, EchoReport, PhyId, ScsiIdentity, Session, TargetHandle, TargetId,
    TargetList, printable, switch_bank_checked,
};
use crate::bmic::EmbeddedPolicy;
use crate::transport::mock::{Fault, MockDevice};

fn probe_error(device: &MockDevice) -> ClientError {
    Client::probe(device.clone()).unwrap_err()
}

fn session(device: &MockDevice) -> Session<MockDevice> {
    Client::probe(device.clone()).unwrap().init_polled_queue().unwrap()
}

fn phy(number: u8) -> PhyId {
    PhyId::new(number).unwrap()
}

fn target(number: u16) -> TargetId {
    TargetId::new(number).unwrap()
}

fn handle(number: u16) -> TargetHandle {
    TargetHandle::new(number).unwrap()
}

#[test]
fn the_probe_recognizes_the_firmware_and_only_reads() {
    let device = MockDevice::new();
    let mut client = Client::probe(device.clone()).unwrap();
    assert_eq!((client.table().fw_version, client.table().board_id), (0x0102_0003, 1));
    assert_eq!(client.state(), Some(FwState::Ready));
    drop(client);
    assert!(device.card().writes.is_empty());
    assert!(!device.card().is_dma_enabled);
}

#[test]
fn a_stock_card_is_refused_without_a_write() {
    let device = MockDevice::stock();
    // The stock table lies where the one of this firmware may not.
    for offset in [0x1000, 0x4c10] {
        device.card_mut().ctmem = offset;
        assert!(matches!(probe_error(&device), ClientError::StockFirmware));
    }
    assert!(device.card().writes.is_empty());
    assert!(!device.card().is_dma_enabled);
}

#[test]
fn a_foreign_table_is_refused_without_a_write() {
    let device = MockDevice::new();
    device.card_mut().table.signature = *b"PM8011X\0";
    assert!(matches!(probe_error(&device), ClientError::ForeignSignature(raw) if raw == *b"PM8011X\0"));

    let device = MockDevice::new();
    device.card_mut().table.proto_major = 2;
    assert!(matches!(probe_error(&device), ClientError::ProtoMajor(2)));
    assert!(device.card().writes.is_empty());
}

#[test]
fn a_table_outside_of_its_place_is_not_a_table() {
    for (ctcfg, ctmem) in [
        (0x14, 0x1000),
        (0xffff_ffff, 0xffff_ffff),
        (0x10, 0x1002),
        (0x10, 0x1100),
        (0x10, 0x000f_ff04),
        (0x10, 0xffff_fffc),
    ] {
        let device = MockDevice::new();
        device.card_mut().ctcfg = ctcfg;
        device.card_mut().ctmem = ctmem;
        let error = probe_error(&device);
        assert!(matches!(error, ClientError::NoTable { scratchpad: 0x504d_0002, .. }), "{ctcfg:#x}, {ctmem:#x}");
        assert!(device.card().writes.is_empty());
    }

    let device = MockDevice::new();
    device.card_mut().bar_len = 0x200;
    assert!(matches!(probe_error(&device), ClientError::NoTable { .. }));
}

#[test]
fn the_probe_waits_for_the_boot_up_to_30_seconds() {
    let device = MockDevice::new();
    device.card_mut().scratchpad = 0x504d_0001;
    device.card_mut().boot_pauses = 20;
    assert_eq!(Client::probe(device.clone()).unwrap().state(), Some(FwState::Ready));
    assert_eq!(device.card().paused, Duration::from_secs(2));

    let device = MockDevice::new();
    device.card_mut().scratchpad = 0x504d_0001;
    assert!(matches!(probe_error(&device), ClientError::StillBooting));
    assert_eq!(device.card().paused, Duration::from_secs(30));
}

#[test]
fn a_queue_starts_with_the_choice_of_the_host_and_stops_with_the_session() {
    let device = MockDevice::new();
    let session = session(&device);
    {
        let card = device.card();
        assert_eq!(card.scratchpad, 0x504d_0003);
        assert_eq!((card.table.host_proto_major, card.table.host_features), (1, 2));
        assert_eq!((card.table.num_queues, card.table.queue_depth), (1, 16));
        assert_eq!((card.table.host_page_size, card.table.cmd_timeout_ms), (4096, 30_000));
        // The interrupts are masked first, the commit is last, and a card that is ready needs no reset.
        assert_eq!((card.writes.first(), card.writes.last()), (Some(&(0x34, 5)), Some(&(0x20, 1))));
        assert!(!card.writes.contains(&(0x20, 4)));
    }
    drop(session);
    assert_eq!(device.card().scratchpad, 0x504d_0002);
    assert_eq!(device.card().writes.last(), Some(&(0x20, 4)));
}

#[test]
fn the_minor_version_of_the_host_is_not_above_that_of_the_firmware() {
    for (device, minor) in [(MockDevice::new(), 0), (MockDevice::autonomous(1), 1)] {
        let _session = session(&device);
        assert_eq!(device.card().table.host_proto_minor, minor);
    }
}

#[test]
fn a_card_that_is_running_or_has_failed_is_reset_first() {
    for scratchpad in [0x504d_0003, 0x504d_e001] {
        let device = MockDevice::new();
        device.card_mut().scratchpad = scratchpad;
        session(&device).nop().unwrap();
        assert_eq!(device.card().writes[..2], [(0x34, 5), (0x20, 4)]);
    }
}

#[test]
fn a_failure_of_the_start_is_reported() {
    let start = |device: &MockDevice| Client::probe(device.clone()).unwrap().init_polled_queue().unwrap_err();

    let device = MockDevice::with_fault(Fault::RefuseConfig);
    assert!(matches!(start(&device), ClientError::ConfigRefused(3)));

    let device = MockDevice::with_fault(Fault::StuckDoorbell);
    assert!(matches!(start(&device), ClientError::DoorbellTimeout(1)));
    assert_eq!(device.card().paused, Duration::from_secs(15));

    let device = MockDevice::new();
    device.card_mut().table.max_queue_depth = 8;
    assert!(matches!(start(&device), ClientError::QueueLimits));
    assert!(device.card().writes.is_empty());
}

#[test]
fn the_rings_go_round_more_than_once() {
    let device = MockDevice::new();
    let mut session = session(&device);
    for _ in 0..40 {
        session.nop().unwrap();
    }
    let tags: Vec<u32> = device.card().commands.iter().map(|sqe| sqe.tag).collect();
    assert_eq!(tags, (1..=40).collect::<Vec<u32>>());
}

#[test]
fn a_command_without_an_answer_ends_after_15_seconds() {
    let device = MockDevice::with_fault(Fault::Silent);
    let mut session = session(&device);
    assert!(matches!(session.nop(), Err(ClientError::CommandTimeout(_))));
    assert_eq!(device.card().paused, Duration::from_secs(35));
}

#[test]
fn a_completion_of_another_command_is_refused() {
    let mut session = session(&MockDevice::with_fault(Fault::WrongTag));
    assert!(matches!(session.nop(), Err(ClientError::BadCompletion { tag: 2, sq_head: 1, status: 1 })));
}

#[test]
fn the_controller_identifies_itself() {
    let data = session(&MockDevice::new()).identify().unwrap();
    assert_eq!((data.fw_version, data.ddr_size_mib, data.phy_enabled_mask), (0x0102_0003, 256, 0x0f));
    assert_eq!(&data.model[..16], b"Smart Array P212");
}

#[test]
fn an_echo_returns_the_data_and_its_crc() {
    let device = MockDevice::new();
    let mut session = session(&device);
    for len in [3, 4096, 0x2_0000] {
        assert_eq!(session.echo_dma(len).unwrap().len, len);
    }
    // The pattern begins with a zero byte, whose CRC-32 is known.
    assert_eq!(session.echo_dma(1).unwrap(), EchoReport { len: 1, crc: 0xd202_ef8d });
    assert!(matches!(session.echo_dma(0x2_0001), Err(ClientError::TooLong { len: 0x2_0001, limit: 0x2_0000 })));
}

#[test]
fn a_damaged_echo_tells_the_direction() {
    let mut session_read = session(&MockDevice::with_fault(Fault::EchoRead));
    assert!(matches!(session_read.echo_dma(512), Err(ClientError::EchoCrc { .. })));

    // The byte 300 of the pattern is 300 * 31 + 1 = 0x55 in its low 8 bits, and the target had its complement.
    let mut session_write = session(&MockDevice::with_fault(Fault::EchoWrite));
    let error = session_write.echo_dma(512).unwrap_err();
    assert!(matches!(error, ClientError::EchoData { offset: 300, expected: 0x55, actual: 0xaa }), "{error}");
}

#[test]
fn the_phys_show_their_disks() {
    let table = session(&MockDevice::new()).phy_info().unwrap();
    let [sata, sas, empty, ..] = &table.entries;
    assert_eq!((sata.link_state, sata.protocol, sata.invalid_dword_count), (2, 1, 3));
    assert_eq!((sas.protocol, sas.attached_sas_addr), (2, 0x5000_c500_1234_5678));
    assert_eq!((empty.phy_id, empty.link_state, empty.protocol), (2, 1, 0));
}

#[test]
fn a_reset_goes_to_its_phy() {
    let device = MockDevice::new();
    session(&device).phy_control(phy(5), PhyAction::HardReset, 0).unwrap();
    let card = device.card();
    let sqe = &card.commands[0];
    assert_eq!((sqe.opcode, sqe.target_id, sqe.cmd[0]), (0x11, 5, 2));
}

#[test]
fn a_sata_disk_identifies_itself() {
    let expected = AtaIdentity {
        model: "WDC WD40EFRX".to_owned(),
        serial: "WD-1234".to_owned(),
        firmware: "82.00A82".to_owned(),
        sectors: 7_814_037_168,
    };
    assert_eq!(session(&MockDevice::new()).sat_identify(target(0)).unwrap(), expected);
    assert_eq!(session(&MockDevice::new()).sat_identify(target(12)).unwrap(), expected);
}

#[test]
fn a_disk_without_lba48_has_the_sectors_of_lba28() {
    let mut raw = [0; 512];
    raw[120..124].copy_from_slice(&[0x78, 0x56, 0x34, 0x02]);
    raw[200] = 1;
    assert_eq!(AtaIdentity::parse(&raw).unwrap().sectors, 0x0234_5678);
}

#[test]
fn a_sas_disk_answers_to_inquiry() {
    let expected = ScsiIdentity {
        device_type: 0,
        vendor: "HP".to_owned(),
        product: "EG0300FARTT".to_owned(),
        revision: "HPD6".to_owned(),
    };
    assert_eq!(session(&MockDevice::new()).scsi_inquiry(target(1)).unwrap(), expected);
    assert_eq!(session(&MockDevice::new()).scsi_inquiry(target(11)).unwrap(), expected);
}

#[test]
fn an_error_of_a_disk_keeps_what_the_disk_has_said() {
    let mut session = session(&MockDevice::with_fault(Fault::DiskError));
    assert!(matches!(session.sat_identify(target(0)), Err(ClientError::Ata { status: 0x51, error: 0x04 })));
    let error = session.scsi_inquiry(target(1)).unwrap_err();
    assert!(matches!(&error, ClientError::Scsi { status: 2, sense } if *sense == [0x72, 0x05, 0x20, 0x00]), "{error}");
}

#[test]
fn a_phy_without_the_disk_and_damaged_data_are_errors() {
    let mut healthy = session(&MockDevice::new());
    for error in [healthy.sat_identify(target(2)).unwrap_err(), healthy.scsi_inquiry(target(0)).unwrap_err()] {
        assert!(error.to_string().contains("LinkDown"), "{error}");
    }
    let mut short = session(&MockDevice::with_fault(Fault::ShortData));
    assert!(matches!(short.sat_identify(target(0)), Err(ClientError::ShortData { missing: 4 })));
    assert!(matches!(short.scsi_inquiry(target(1)), Err(ClientError::ShortData { missing: 4 })));
    let mut damaged = session(&MockDevice::with_fault(Fault::IdentifyChecksum));
    assert!(matches!(damaged.sat_identify(target(0)), Err(ClientError::IdentifyChecksum)));
}

#[test]
fn a_command_without_its_capability_is_not_sent() {
    let device = MockDevice::new();
    device.card_mut().table.capabilities = 0;
    let mut session = session(&device);
    let errors = [
        session.echo_dma(16).unwrap_err(),
        session.phy_info().unwrap_err(),
        session.phy_control(phy(0), PhyAction::LinkReset, 0).unwrap_err(),
        session.target_list().unwrap_err(),
        session.target_reset(handle(8), TargetResetAction::LinkReset).unwrap_err(),
        session.sat_identify(target(0)).unwrap_err(),
        session.scsi_inquiry(target(1)).unwrap_err(),
    ];
    for error in errors {
        assert!(matches!(error, ClientError::Unsupported(_)), "{error}");
    }
    assert!(device.card().commands.is_empty());
}

#[test]
fn target_list_and_target_reset_work_when_expander_capability_is_present() {
    let device = MockDevice::with_expander();
    let mut sess = session(&device);
    let list = sess.target_list().unwrap();
    assert_eq!((list.header.generation, list.header.count, list.entries.len()), (3, 3, 3));
    assert_eq!(list.entries[0].itct_handle, 10);
    assert_eq!(list.entries[1].itct_handle, 11);
    assert_eq!(list.entries[2].itct_handle, 12);

    sess.target_reset(handle(11), TargetResetAction::HardReset).unwrap();
    let card = device.card();
    let reset_sqe = card.commands.last().unwrap();
    assert_eq!((reset_sqe.opcode, reset_sqe.target_id, reset_sqe.cmd[0]), (Opcode::TargetReset as u16, 11, 2));

    // A buffer above the limit of the firmware would be refused.
    let list_len = |device: &MockDevice| {
        session(device).target_list().unwrap();
        device.card().commands.last().unwrap().data_len
    };
    let limited = MockDevice::with_expander();
    limited.card_mut().table.max_transfer_bytes = 4096;
    assert_eq!((list_len(&MockDevice::with_expander()), list_len(&limited)), (7952, 4096));

    // Short target list buffer is refused cleanly.
    assert!(matches!(TargetList::parse(&[0; 15]), Err(ClientError::ShortData { missing: 1 })));
    let mut truncated = [0_u8; 20];
    truncated[0] = 1; // claims count=1 (needs 16 + 32 = 48 bytes)
    assert!(matches!(TargetList::parse(&truncated), Err(ClientError::ShortData { missing: 28 })));
}

#[test]
fn target_handle_and_target_id_enforce_their_ranges() {
    assert_eq!(TargetHandle::new(7), None);
    assert_eq!(TargetHandle::new(8).map(|h| h.raw()), Some(8));
    assert_eq!(TargetHandle::new(255).map(|h| h.raw()), Some(255));
    assert_eq!(TargetHandle::new(256), None);

    assert_eq!(TargetId::new(0).map(|t| (t.raw(), t.is_phy())), Some((0, true)));
    assert_eq!(TargetId::new(7).map(|t| (t.raw(), t.is_phy())), Some((7, true)));
    assert_eq!(TargetId::new(8).map(|t| (t.raw(), t.is_phy())), Some((8, false)));
    assert_eq!(TargetId::new(255).map(|t| (t.raw(), t.is_phy())), Some((255, false)));
    assert_eq!(TargetId::new(256), None);
}

/// Returns a card that runs from the bank 2, has the emergency switch and has stopped because its DMA does not end.
fn card_with_broken_dma() -> MockDevice {
    let device = MockDevice::autonomous(2);
    device.card_mut().table.capabilities |= 1 << 10;
    device.card_mut().scratchpad = 0x504d_e013;
    device.card_mut().table.last_error = 0x13;
    device
}

/// Selects the bank 1.
fn emergency_switch(device: &MockDevice, embedded: EmbeddedPolicy) -> Result<u32, ClientError> {
    Client::probe(device.clone()).unwrap().emergency_switch_bank(FlashBank::First, embedded)
}

#[test]
fn an_emergency_switch_after_a_fault_writes_its_request_and_takes_it_back() {
    let device = card_with_broken_dma();
    emergency_switch(&device, EmbeddedPolicy::Refuse).unwrap();
    let card = device.card();
    assert_eq!(card.writes, [(0x10f4, 1), (0x10f0, 0x504d_5357), (0x20, 0x08), (0x10f0, 0), (0x10f4, 0)]);
    assert_eq!((card.flash[0x40_0000], card.is_dma_enabled), (1, false));
}

#[test]
fn an_emergency_switch_of_an_embedded_controller_needs_the_permission() {
    for (subsys_device, expected_name) in [(0x3245_u16, "P410i"), (0x324a_u16, "P712m"), (0x324b_u16, "P711m")] {
        let device = card_with_broken_dma();
        device.card_mut().table.subsys_device = subsys_device;
        let error = emergency_switch(&device, EmbeddedPolicy::Refuse).unwrap_err();
        let is_named = matches!(&error, ClientError::EmbeddedController { board } if board.contains(expected_name));
        assert!(is_named, "{subsys_device:#06x}: {error}");
        assert!(device.card().writes.is_empty(), "{subsys_device:#06x}");

        emergency_switch(&device, EmbeddedPolicy::Allow).unwrap();
        assert_eq!(device.card().flash[0x40_0000], 1, "{subsys_device:#06x}");
    }
}

#[test]
fn an_emergency_switch_without_its_capability_writes_nothing() {
    let device = card_with_broken_dma();
    device.card_mut().table.capabilities &= !(1 << 10);
    let error = emergency_switch(&device, EmbeddedPolicy::Refuse).unwrap_err();
    assert!(matches!(error, ClientError::NoEmergencySwitch), "{error}");
    assert!(device.card().writes.is_empty());
}

#[test]
fn an_emergency_switch_that_fails_is_reported() {
    let device = card_with_broken_dma();
    device.card_mut().flash[0x1_0000] = 0;
    let error = emergency_switch(&device, EmbeddedPolicy::Refuse).unwrap_err();
    assert!(matches!(error, ClientError::EmergencySwitch(0x22)), "{error}");
    assert_eq!(device.card().flash[0x40_0000], 2);

    let device = card_with_broken_dma();
    device.card_mut().fault = Fault::StuckDoorbell;
    let error = emergency_switch(&device, EmbeddedPolicy::Refuse).unwrap_err();
    assert!(matches!(error, ClientError::DoorbellTimeout(0x08)), "{error}");
    assert_eq!(device.card().paused, Duration::from_secs(15));
    // The request does not stay for a later doorbell.
    assert_eq!(device.card().writes[3..], [(0x10f0, 0), (0x10f4, 0)]);
}

#[test]
fn either_protocol_of_the_disks_brings_the_commands_of_the_phys() {
    for capabilities in [1 << 3, 1 << 4] {
        let device = MockDevice::new();
        device.card_mut().table.capabilities = capabilities;
        assert!(session(&device).phy_info().is_ok(), "{capabilities:#x}");
    }
}

#[test]
fn a_phy_has_a_number_below_8() {
    assert_eq!(PhyId::new(7).map(|phy| phy.to_string()), Some("7".to_owned()));
    assert_eq!(PhyId::new(8), None);
}

#[test]
fn a_text_of_a_device_does_not_control_the_terminal() {
    assert_eq!(printable(b"  P212 \x1b[2J \0\0x"), "P212 ?[2J");
}

#[test]
fn switch_bank_guards_embedded_controllers_and_refuses_invalid_target_bank() {
    for (subsys_device, expected_name) in [(0x3245_u16, "P410i"), (0x324a_u16, "P712m"), (0x324b_u16, "P711m")] {
        let device = MockDevice::autonomous(2);
        device.card_mut().table.subsys_device = subsys_device;
        let mut sess = Client::probe(device.clone()).unwrap().with_pci_bdf("0000:02:00.0").init_polled_queue().unwrap();
        let error = switch_bank_checked(&mut sess, FlashBank::First, EmbeddedPolicy::Refuse).unwrap_err();
        assert!(
            matches!(&error, ClientError::EmbeddedController { board } if board.contains(expected_name) && board.contains("0000:02:00.0")),
            "{subsys_device:#06x}: {error}"
        );
        assert_eq!(device.card().flash[0x40_0000], 2);

        // Even with --allow-embedded, an invalid target bank is still refused before FLASH_SWITCH_BANK.
        device.card_mut().flash[0x1_0000] = 0;
        let error = switch_bank_checked(&mut sess, FlashBank::First, EmbeddedPolicy::Allow).unwrap_err();
        assert!(matches!(error, ClientError::EmptyBank(FlashBank::First)), "{error}");
        assert_eq!(device.card().flash[0x40_0000], 2);
    }
}
