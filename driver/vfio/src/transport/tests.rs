//! The tests of what a card needs before it is opened, on a directory in place of sysfs.

use std::ffi::OsString;
use std::path::PathBuf;
use std::{env, fs, process};

use super::{BarTransport, SysfsBarDevice, check_vfio_safety_in};
use crate::args::{BusResetPolicy, Invocation, PciAddress};

const IDLE_D3: &str = "module/vfio_pci/parameters/disable_idle_d3";
const CARD: &str = "bus/pci/devices/0000:01:00.0";

/// A sysfs of one test with the card `0000:01:00.0`, removed with it.
struct Sysfs(PathBuf);

impl Sysfs {
    fn new(test: &str) -> Self {
        let path = env::temp_dir().join(format!("pm8011-vfio-sysfs-{test}-{}", process::id()));
        fs::create_dir(&path).unwrap();
        let sysfs = Self(path);
        fs::create_dir_all(sysfs.0.join(CARD)).unwrap();
        fs::create_dir_all(sysfs.0.join(IDLE_D3).parent().unwrap()).unwrap();
        sysfs
    }

    /// Creates the file when it has a content.
    fn with(self, path: &str, content: Option<&[u8]>) -> Self {
        if let Some(content) = content {
            fs::write(self.0.join(path), content).unwrap();
        }
        self
    }

    /// Writes the config space with the register Command and a BAR0 of 8 KiB with its first word.
    fn with_bar0(self, command: u16, word: u32) -> Self {
        let mut config = [0; 64];
        config[4..6].copy_from_slice(&command.to_le_bytes());
        let mut bar = vec![0; 8192];
        bar[..4].copy_from_slice(&word.to_le_bytes());
        self.with(&format!("{CARD}/config"), Some(&config)).with(&format!("{CARD}/resource0"), Some(&bar))
    }
}

impl Drop for Sysfs {
    fn drop(&mut self) {
        // A leftover in the temporary directory is no reason to fail.
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn card() -> PciAddress {
    let line = ["bar0", "0000:01:00.0", "probe"].map(OsString::from);
    let Ok(Invocation::Bar0 { address, .. }) = Invocation::parse(line) else {
        panic!("the line is a command through BAR0");
    };
    address
}

/// Returns the text of the refusal, `None` when the card may be opened.
fn refusal(test: &str, reset_method: Option<&str>, idle_d3: Option<&str>, bus_reset: BusResetPolicy) -> Option<String> {
    let sysfs = Sysfs::new(test)
        .with(&format!("{CARD}/reset_method"), reset_method.map(str::as_bytes))
        .with(IDLE_D3, idle_d3.map(str::as_bytes));
    check_vfio_safety_in(&sysfs.0, &card(), bus_reset).err().map(|error| error.to_string())
}

#[test]
fn a_card_that_vfio_resets_through_the_bus_is_refused() {
    for (test, methods, cause) in [
        ("bus", "bus\n", "on open and close"),
        ("flr-bus", "flr bus\n", "on open and close"),
        ("no-method", "\n", "on close: vfio_pci_core_disable() calls pci_reset_bus()"),
    ] {
        let text = refusal(test, Some(methods), Some("Y\n"), BusResetPolicy::Refuse).unwrap();
        for part in [cause, "pm8011-vfio bar0 0000:01:00.0", "pm8011_hba.ko", "--allow-bus-reset"] {
            assert!(text.contains(part), "{methods:?}: {part:?} is not in {text}");
        }
    }
}

#[test]
fn a_card_that_may_sleep_in_d3hot_is_refused_whatever_the_reset() {
    for (test, methods, bus_reset) in
        [("d3-allow", "bus\n", BusResetPolicy::Allow), ("d3-refuse", "flr\n", BusResetPolicy::Refuse)]
    {
        let text = refusal(test, Some(methods), Some("N\n"), bus_reset).unwrap();
        assert!(text.contains("D3hot") && text.contains("modprobe vfio-pci disable_idle_d3=1"), "{text}");
    }
}

#[test]
fn a_card_without_a_reset_of_the_bus_and_without_d3hot_is_accepted() {
    for (test, methods, idle_d3, bus_reset) in [
        ("allowed", Some("bus\n"), Some("Y\n"), BusResetPolicy::Allow),
        ("flr", Some("flr\n"), Some("Y\n"), BusResetPolicy::Refuse),
        ("pm", Some("pm\n"), Some("1\n"), BusResetPolicy::Refuse),
        // The name of a method is compared as a whole.
        ("pm-bus", Some("pm_bus\n"), Some("Y\n"), BusResetPolicy::Refuse),
        ("no-files", None, None, BusResetPolicy::Refuse),
    ] {
        assert_eq!(refusal(test, methods, idle_d3, bus_reset), None, "{test}");
    }
}

#[test]
fn a_file_that_cannot_be_read_is_no_absent_file() {
    let sysfs = Sysfs::new("unreadable");
    // A directory in place of the file: its read fails, but not with NotFound.
    fs::create_dir(sysfs.0.join(CARD).join("reset_method")).unwrap();
    let error = check_vfio_safety_in(&sysfs.0, &card(), BusResetPolicy::Refuse).unwrap_err();
    assert!(error.to_string().starts_with("reading "), "{error}");
}

#[test]
fn a_card_with_its_memory_switched_off_is_not_mapped() {
    let sysfs = Sysfs::new("memory-off").with_bar0(0x0004, 0);
    let error = SysfsBarDevice::open_in(&sysfs.0, &card(), false).unwrap_err();
    assert_eq!(error.to_string(), "0000:01:00.0: BAR0 memory decoding is disabled in PCI Command");
}

#[test]
fn an_empty_bar_is_refused() {
    let sysfs = Sysfs::new("empty-bar").with_bar0(0x0002, 0).with(&format!("{CARD}/resource0"), Some(b""));
    let error = SysfsBarDevice::open_in(&sysfs.0, &card(), false).unwrap_err();
    assert!(error.to_string().ends_with("resource0: file is empty"), "{error}");
}

#[test]
fn bar0_is_read_and_written_through_sysfs_without_dma() {
    let sysfs = Sysfs::new("bar0").with_bar0(0x0002, 0x504d_0002);
    let mut device = SysfsBarDevice::open_in(&sysfs.0, &card(), true).unwrap();
    assert_eq!((device.bar_len(), device.read32(0)), (8192, 0x504d_0002));

    device.write32(8188, 0x1122_3344);
    let file = fs::read(sysfs.0.join(CARD).join("resource0")).unwrap();
    assert_eq!(file[8188..], [0x44, 0x33, 0x22, 0x11]);

    let no_dma = "DMA: direct BAR0 access does not support DMA";
    assert_eq!(device.enable_dma().unwrap_err().to_string(), no_dma);
    assert_eq!(device.alloc_dma(4096).unwrap_err().to_string(), no_dma);
}

#[test]
#[should_panic(expected = "the mapping is read-only")]
fn bar0_opened_for_reading_takes_no_write() {
    let sysfs = Sysfs::new("bar0-read-only").with_bar0(0x0002, 0);
    SysfsBarDevice::open_in(&sysfs.0, &card(), false).unwrap().write32(0, 1);
}
