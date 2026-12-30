use std::path::Path;
use std::{env, fs, process};

use pm8011_image::Error;

use super::mock::{MockBmicDevice, image};
use super::{
    Bank, BmicError, ControllerInquiry, EmbeddedPolicy, IlaPolicy, Opcode, PciIds, detect_active_bank, dump_flash_8mib,
    flash_inactive_bank, read_sg_pci_ids_in, verify_controller,
};

/// The reads before the first command that writes: one or two headers and the ILA in four parts.
const READS_FROM_FIRST: usize = 6;

/// Flashes the image with the ILA of the flash kept.
fn flash(device: &mut MockBmicDevice, image: &[u8]) -> Result<super::FlashReport, BmicError> {
    flash_inactive_bank(device, image, IlaPolicy::Keep)
}

/// Returns another valid image with the same boot block.
fn new_image() -> Vec<u8> {
    let mut image = image();
    // Both bytes are outside of every slot, and the 8-bit sum stays the same.
    image[0x30_0000] = 0xfe;
    image[0x30_0001] = 0x00;
    image
}

#[test]
fn the_running_bank_is_the_one_whose_selector_is_in_its_place() {
    let mut device = MockBmicDevice::new(Bank::First);
    assert_eq!(detect_active_bank(&mut device).unwrap(), Bank::First);
    let read = |param: [u8; 4]| [0x26, 0, param[0], param[1], param[2], param[3], 0xf6, 0, 16, 0];
    assert_eq!(device.commands, [(read([0; 4]), 16, 60), (read([0, 0x40, 0, 0]), 16, 60)]);

    // A second read would be past the flash.
    let mut device = MockBmicDevice::new(Bank::Second);
    assert_eq!(detect_active_bank(&mut device).unwrap(), Bank::Second);
    assert_eq!(device.commands, [(read([0; 4]), 16, 60)]);
}

#[test]
fn a_flash_without_a_selector_is_refused_with_both_headers() {
    // The value and a byte after it.
    for (selector, next) in [(3, 0xff), (1, 0), (0, 0), (0xff, 0)] {
        let mut device = MockBmicDevice::new(Bank::First);
        device.flash[0x40_0000] = selector;
        device.flash[0x40_000f] = next;
        let error = detect_active_bank(&mut device).unwrap_err();
        let BmicError::UnknownBank { at_start, at_second } = error else { panic!("{selector:#x}: {error}") };
        assert_eq!((&at_start[..], at_second[0], at_second[15]), (&device.flash[..16], selector, next));
    }
}

#[test]
fn a_selector_that_was_never_written_means_the_first_bank() {
    for selector in [0, 0xff] {
        let mut device = MockBmicDevice::new(Bank::First);
        device.flash[0x40_0000] = selector;
        let report = flash(&mut device, &new_image()).unwrap();
        assert_eq!((report.active_bank_before, report.active_bank_after), (Bank::First, Bank::Second), "{selector:#x}");
    }
}

#[test]
fn a_dump_has_the_flash_in_the_order_of_its_addresses() {
    for (bank, headers, first_param) in [(Bank::First, 2, [0, 0, 0, 0]), (Bank::Second, 1, [0xff, 0xc0, 0, 0])] {
        let mut device = MockBmicDevice::new(bank);
        let (running, dump) = dump_flash_8mib(&mut device).unwrap();
        assert_eq!(running, bank);
        assert!(dump == device.flash, "{bank}");

        let reads = &device.commands[headers..];
        assert_eq!(reads.len(), 512, "{bank}");
        let [p0, p1, p2, p3] = first_param;
        assert_eq!(reads[0], ([0x26, 0, p0, p1, p2, p3, 0xf6, 0x40, 0, 0], 0x4000, 60), "{bank}");
        assert!(device.writes().is_empty());
    }
}

#[test]
fn a_dump_does_not_need_the_restart_after_a_write() {
    let mut device = MockBmicDevice::new(Bank::First);
    flash(&mut device, &new_image()).unwrap();
    let (running, dump) = dump_flash_8mib(&mut device).unwrap();
    assert_eq!(running, Bank::First);
    assert!(dump[0x41_0000..0x79_0000] == new_image()[0x1_0000..0x39_0000]);
}

#[test]
fn the_image_goes_to_the_other_bank_which_becomes_selected() {
    let new = new_image();
    for (before, after) in [(Bank::First, Bank::Second), (Bank::Second, Bank::First)] {
        // It is not known when the firmware starts to read the new bank.
        for switches_at_once in [false, true] {
            let mut device = MockBmicDevice::new(before);
            device.switches_at_once = switches_at_once;
            let old = device.flash.clone();
            let report = flash(&mut device, &new).unwrap();
            assert_eq!((report.active_bank_before, report.active_bank_after), (before, after));
            assert_eq!(report.target_bank, after);
            assert_eq!(report.sha256, pm8011_image::sha256(&new));
            assert!(!device.is_paused);

            assert!(device.flash[..0x1_0000] == old[..0x1_0000], "the ILA is written");
            let written = after.written_range();
            assert!(device.flash[written.start as usize..written.end as usize] == new[0x1_0000..0x39_0000]);
            let kept = before.written_range();
            let kept = kept.start as usize..kept.end as usize;
            assert!(device.flash[kept.clone()] == old[kept]);
        }
    }
}

#[test]
fn the_commands_of_a_write_are_those_of_ccissflash() {
    let mut device = MockBmicDevice::new(Bank::First);
    flash(&mut device, &new_image()).unwrap();
    let commands = &device.commands[READS_FROM_FIRST..];
    let plain = |opcode| [0x27, 0, 0, 0, 0, 0, opcode, 0, 0, 0];
    assert_eq!(commands[0], (plain(0x98), 0, 60));
    assert_eq!(commands[1], (plain(0xd3), 0, 60));
    // Of 0x0100 chunks the numbers 1, 255 and 256.
    assert_eq!(commands[2], ([0x27, 0, 1, 0, 0, 1, 0xd2, 0x40, 0, 0], 0x4000, 60));
    assert_eq!(commands[256], ([0x27, 0, 1, 0, 0, 0xff, 0xd2, 0x40, 0, 0], 0x4000, 60));
    assert_eq!(commands[257], ([0x27, 0, 1, 1, 0, 0, 0xd2, 0x40, 0, 0], 0x4000, 180));
    assert_eq!(commands[258], (plain(0xf7), 0, 180));
    assert_eq!(commands[259], (plain(0x99), 0, 60));
    assert!(commands[260..].iter().all(|(cdb, ..)| cdb[6] == 0xf6));
}

#[test]
fn an_image_with_another_ila_is_refused_before_any_write() {
    let mut other = image();
    other[0xffff] ^= 1;
    for bank in [Bank::First, Bank::Second] {
        let mut device = MockBmicDevice::new(bank);
        let error = flash(&mut device, &other).unwrap_err();
        assert!(matches!(error, BmicError::IlaChanged { offset: 0xffff }), "{error}");
        assert!(device.writes().is_empty(), "{bank}");
    }

    let mut device = MockBmicDevice::new(Bank::First);
    flash_inactive_bank(&mut device, &other, IlaPolicy::AllowChange).unwrap();
    assert!(device.flash[..0x1_0000] == other[..0x1_0000]);
}

#[test]
fn a_damaged_image_gets_no_command_at_all() {
    let good = image();
    let with = |changes: &[(usize, u8)]| {
        let mut image = good.clone();
        for (offset, byte) in changes {
            image[*offset] = *byte;
        }
        image
    };
    let mut device = MockBmicDevice::new(Bank::First);
    let mut refused = |image: &[u8]| {
        let error = flash(&mut device, image).unwrap_err();
        assert!(device.commands.is_empty(), "{error}");
        let BmicError::Image(error) = error else { panic!("{error}") };
        error
    };
    assert_eq!(refused(&good[1..]), Error::ImageSize { actual: 0x3f_ffff });
    assert_eq!(refused(&with(&[(0x1_0000, 0)])), Error::BadSandman { offset: 0x1_0000 });
    assert_eq!(refused(&with(&[(0x30_0000, 0xfe)])), Error::ImageChecksum { actual: 0xff });
    // The change in the free part of the slot is balanced outside of the slots.
    let error = refused(&with(&[(0x29_f000, 0xfe), (0x30_0000, 0x00)]));
    assert!(matches!(error, Error::SlotChecksum { slot: "aap1.mem", .. }), "{error}");
}

#[test]
fn an_empty_buffer_status_from_free_buffer_does_not_stop_the_write() {
    // The controller has collected nothing yet, so it fails the command with the host status 1.
    let mut device = MockBmicDevice::new(Bank::First);
    let new = new_image();
    let report = flash(&mut device, &new).unwrap();
    let expected = [&[0x98, 0xd3][..], &[0xd2; 256], &[0xf7, 0x99]].concat();
    assert_eq!(device.writes(), expected);
    assert_eq!(report.active_bank_after, Bank::Second);
    assert!(device.flash[0x41_0000..0x79_0000] == new[0x1_0000..0x39_0000]);
}

#[test]
fn a_failed_write_starts_the_background_activity_again() {
    // The pause is the first command; then the free buffer, 256 chunks and the write. A status does not stop the write
    // at the free buffer, a failure of the kernel does.
    let at = |number| vec![READS_FROM_FIRST + number];
    let cases = [
        (1, Opcode::FreeBuffer, vec![], at(1)),
        (1 + 5, Opcode::CollectBuffer, at(1 + 5), vec![]),
        (1 + 256 + 1, Opcode::FlashFirmware, at(1 + 256 + 1), vec![]),
    ];
    for (number, failed, failing, io_failing) in cases {
        let mut device = MockBmicDevice::new(Bank::First);
        device.failing = failing;
        device.io_failing = io_failing;
        let old = device.flash.clone();
        let error = flash(&mut device, &new_image()).unwrap_err();
        assert!(matches!(error, BmicError::Command { opcode, .. } if opcode == failed), "{error}");
        let writes = device.writes();
        assert_eq!((writes.len(), writes.last()), (number + 2, Some(&0x99)), "{failed:?}");
        assert!(!device.is_paused && device.flash == old, "{failed:?}");
    }
}

#[test]
fn a_failed_pause_ends_the_write() {
    let mut device = MockBmicDevice::new(Bank::First);
    device.failing = vec![READS_FROM_FIRST];
    let error = flash(&mut device, &new_image()).unwrap_err();
    assert!(matches!(error, BmicError::Command { opcode: Opcode::PauseBackground, .. }), "{error}");
    assert_eq!(device.writes(), [0x98]);
}

#[test]
fn a_background_activity_that_stays_stopped_is_reported_with_the_first_failure() {
    // The fifth chunk fails, and so does the resumption right after it.
    let chunk = READS_FROM_FIRST + 6;
    let mut device = MockBmicDevice::new(Bank::First);
    device.failing = vec![chunk, chunk + 1];
    assert_eq!(
        flash(&mut device, &new_image()).unwrap_err().to_string(),
        "BMIC 0xd2 (CollectBuffer): SCSI status 0x02, host 0x0000, driver 0x0008, sense [70, 00, 05]; \
         controller background activity remains paused until restart: \
         BMIC 0x99 (ResumeBackground): SCSI status 0x02, host 0x0000, driver 0x0008, sense [70, 00, 05]"
    );

    let mut device = MockBmicDevice::new(Bank::First);
    device.failing = vec![READS_FROM_FIRST + 259];
    let error = flash(&mut device, &new_image()).unwrap_err();
    assert!(matches!(error, BmicError::NotResumed { cause: None, .. }), "{error}");
}

#[test]
fn a_bank_the_firmware_does_not_select_is_an_error() {
    let mut device = MockBmicDevice::new(Bank::First);
    device.selects = false;
    let error = flash(&mut device, &new_image()).unwrap_err();
    assert!(matches!(error, BmicError::NotSelected { target: Bank::Second, selected: Bank::First }), "{error}");
}

#[test]
fn a_second_write_waits_for_the_restart_of_the_controller() {
    let mut device = MockBmicDevice::new(Bank::First);
    flash(&mut device, &new_image()).unwrap();
    device.commands.clear();
    let error = flash(&mut device, &new_image()).unwrap_err();
    let expected = matches!(error, BmicError::RestartPending { running: Bank::First, selected: Bank::Second });
    assert!(expected, "{error}");
    assert!(device.writes().is_empty());
}

#[test]
fn inquiry_failure_blocks_flashing_instead_of_silently_bypassing_guards() {
    let mut device = MockBmicDevice::new(Bank::First);
    device.inquiry_fails = true;
    let err = verify_controller(&mut device, EmbeddedPolicy::Refuse).unwrap_err();
    assert!(matches!(err, BmicError::Inquiry(_)), "{err}");
    assert!(device.commands.is_empty());
}

#[test]
fn pci_ids_block_non_pm8011_and_embedded_subsystems_without_allow_embedded() {
    // Foreign PCI vendor/device is refused even if --allow-embedded is passed.
    let mut foreign = MockBmicDevice::new(Bank::First);
    foreign.pci_ids = Some(PciIds { vendor: 0x1000, device: 0x0072, subsys_vendor: 0x103c, subsys_device: 0x3241 });
    let err = verify_controller(&mut foreign, EmbeddedPolicy::Allow).unwrap_err();
    assert!(matches!(err, BmicError::WrongPciDevice { vendor: 0x1000, device: 0x0072 }), "{err}");

    // Sysfs lookup error is never silently skipped.
    let mut broken_sysfs = MockBmicDevice::new(Bank::First);
    broken_sysfs.pci_lookup_fails = true;
    let err = verify_controller(&mut broken_sysfs, EmbeddedPolicy::Refuse).unwrap_err();
    assert!(matches!(err, BmicError::PciLookup(_)), "{err}");

    // P410i subsystem ID (103c:3245) blocks flashing without --allow-embedded even if INQUIRY claims generic Smart Array.
    for (subsys, expected_name) in [(0x3245_u16, "P410i"), (0x324a_u16, "P712m"), (0x324b_u16, "P711m")] {
        let mut embedded = MockBmicDevice::new(Bank::First);
        embedded.pci_ids =
            Some(PciIds { vendor: 0x103c, device: 0x323a, subsys_vendor: 0x103c, subsys_device: subsys });
        embedded.inquiry = Some(ControllerInquiry { vendor: "HP".to_owned(), product: "SMART ARRAY".to_owned() });
        let err = verify_controller(&mut embedded, EmbeddedPolicy::Refuse).unwrap_err();
        assert!(
            matches!(&err, BmicError::EmbeddedController { product } if product.contains(expected_name)),
            "{subsys:#06x}: {err}"
        );
        verify_controller(&mut embedded, EmbeddedPolicy::Allow).unwrap();
    }

    // Discrete P212 passes without --allow-embedded.
    let mut p212 = MockBmicDevice::new(Bank::First);
    p212.pci_ids = Some(PciIds { vendor: 0x103c, device: 0x323a, subsys_vendor: 0x103c, subsys_device: 0x3241 });
    p212.inquiry = Some(ControllerInquiry { vendor: "HP".to_owned(), product: "P212".to_owned() });
    verify_controller(&mut p212, EmbeddedPolicy::Refuse).unwrap();
}

#[test]
fn sysfs_sg_pci_parent_lookup_reads_vendor_device_and_subsystem_ids() {
    let root = env::temp_dir().join(format!("pm8011-vfio-sg-sysfs-{}", process::id()));
    let _ = fs::remove_dir_all(&root);
    let pci_dir = root.join("devices/pci0000:00/0000:02:00.0");
    let scsi_dir = pci_dir.join("host0/target0:0:0/0:0:0:0");
    let sg_class = root.join("class/scsi_generic/sg3");
    fs::create_dir_all(&scsi_dir).unwrap();
    fs::create_dir_all(&sg_class).unwrap();
    fs::write(pci_dir.join("vendor"), "0x103c\n").unwrap();
    fs::write(pci_dir.join("device"), "0x323a\n").unwrap();
    fs::write(pci_dir.join("subsystem_vendor"), "0x103c\n").unwrap();
    fs::write(pci_dir.join("subsystem_device"), "0x3245\n").unwrap();
    std::os::unix::fs::symlink(&scsi_dir, sg_class.join("device")).unwrap();

    let ids = read_sg_pci_ids_in(&root, Path::new("/dev/sg3")).unwrap();
    assert_eq!(ids, PciIds { vendor: 0x103c, device: 0x323a, subsys_vendor: 0x103c, subsys_device: 0x3245 });
    assert!(read_sg_pci_ids_in(&root, Path::new("/dev/null")).is_err());

    let _ = fs::remove_dir_all(&root);
}
