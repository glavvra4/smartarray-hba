//! A controller with the stock firmware for the tests: its flash and the commands BMIC.
//!
//! It panics on what would make a real one read or write past the flash.

use std::io;
use std::time::Duration;

use super::{Bank, BmicTransport, Cdb, CommandFailure, ControllerInquiry, PciIds};
use crate::sys::SgDirection;

#[path = "../../../../tools/rust/crates/pm8011-image/tests/common/mod.rs"]
mod common;

const BANK: usize = 0x40_0000;

/// Returns a valid image of 4 MiB.
pub(crate) fn image() -> Vec<u8> {
    common::synthetic_image()
}

/// The controller. A test changes the fields before the commands and looks at them after.
pub(crate) struct MockBmicDevice {
    pub(crate) flash: Vec<u8>,
    /// The bank the reads are relative to.
    pub(crate) running: Bank,
    /// Whether the reads become relative to the new bank as soon as it is written.
    pub(crate) switches_at_once: bool,
    /// Whether the firmware selects the bank it has written.
    pub(crate) selects: bool,
    /// The numbers of the commands that fail with a status, from 0.
    pub(crate) failing: Vec<usize>,
    /// The numbers of the commands that the kernel does not pass on, from 0.
    pub(crate) io_failing: Vec<usize>,
    /// Every command with the length of its data and the timeout in seconds.
    pub(crate) commands: Vec<(Cdb, usize, u64)>,
    pub(crate) is_paused: bool,
    pub(crate) inquiry: Option<ControllerInquiry>,
    pub(crate) inquiry_fails: bool,
    pub(crate) pci_ids: Option<PciIds>,
    pub(crate) pci_lookup_fails: bool,
    collected: Vec<u8>,
}

impl MockBmicDevice {
    /// Returns a controller that runs from the bank. The first bank has the synthetic image, the second one bytes that
    /// tell their place, after the sector with the selector.
    pub(crate) fn new(running: Bank) -> Self {
        let mut flash = image();
        flash.extend((0..BANK).map(|offset| (offset >> 14) as u8));
        flash[BANK..BANK + 0x1_0000].fill(0xff);
        flash[BANK] = running as u8;
        Self {
            flash,
            running,
            switches_at_once: false,
            selects: true,
            failing: Vec::new(),
            io_failing: Vec::new(),
            commands: Vec::new(),
            is_paused: false,
            inquiry: None,
            inquiry_fails: false,
            pci_ids: None,
            pci_lookup_fails: false,
            collected: Vec::new(),
        }
    }

    /// Returns the values of `cdb[6]` of the commands that are not reads.
    pub(crate) fn writes(&self) -> Vec<u8> {
        self.commands.iter().map(|(cdb, ..)| cdb[6]).filter(|opcode| *opcode != 0xf6).collect()
    }

    fn read(&self, param: u32, out: &mut [u8]) {
        let base = if self.running == Bank::First { 0 } else { BANK as u32 };
        let start = param.wrapping_add(base) as usize;
        assert!(start + out.len() <= self.flash.len(), "a read past the flash at {start:#x}");
        out.copy_from_slice(&self.flash[start..start + out.len()]);
    }

    fn write_flash(&mut self) {
        assert_eq!(self.collected.len(), BANK);
        assert!(self.is_paused, "the flash is written during the background activity");
        if self.collected[..0x1_0000] != self.flash[..0x1_0000] {
            self.flash[..0x1_0000].copy_from_slice(&self.collected[..0x1_0000]);
        }
        let target = self.running.other();
        let start = if target == Bank::First { 0 } else { BANK };
        self.flash[start + 0x1_0000..start + 0x39_0000].copy_from_slice(&self.collected[0x1_0000..0x39_0000]);
        if self.selects {
            self.flash[BANK..BANK + 0x1_0000].fill(0xff);
            self.flash[BANK] = target as u8;
        }
        if self.switches_at_once {
            self.running = target;
        }
    }
}

impl BmicTransport for MockBmicDevice {
    fn send(&mut self, cdb: &Cdb, data: SgDirection<'_>, timeout: Duration) -> Result<(), CommandFailure> {
        let number = self.commands.len();
        let len = match &data {
            SgDirection::None => 0,
            SgDirection::ToDev(data) => data.len(),
            SgDirection::FromDev(data) => data.len(),
        };
        self.commands.push((*cdb, len, timeout.as_secs()));
        if self.failing.contains(&number) {
            return Err(CommandFailure::Status { status: 2, host: 0, driver: 8, sense: vec![0x70, 0, 5] });
        }
        if self.io_failing.contains(&number) {
            return Err(CommandFailure::Io(io::Error::other("SG_IO")));
        }
        match (cdb[6], data) {
            (0xf6, SgDirection::FromDev(out)) => {
                self.read(u32::from_be_bytes([cdb[2], cdb[3], cdb[4], cdb[5]]), out);
            }
            (0x98, SgDirection::None) => self.is_paused = true,
            (0x99, SgDirection::None) => self.is_paused = false,
            // As `hpsa` reports it from a P212 with the IOP 6.64.
            (0xd3, SgDirection::None) if self.collected.is_empty() => {
                return Err(CommandFailure::Status { status: 0, host: 1, driver: 0, sense: Vec::new() });
            }
            (0xd3, SgDirection::None) => self.collected.clear(),
            (0xd2, SgDirection::ToDev(chunk)) => self.collected.extend_from_slice(chunk),
            (0xf7, SgDirection::None) => self.write_flash(),
            (opcode, data) => panic!("the command {opcode:#04x} with {data:?}"),
        }
        Ok(())
    }

    fn inquiry(&mut self) -> Result<Option<ControllerInquiry>, CommandFailure> {
        if self.inquiry_fails {
            return Err(CommandFailure::Io(io::Error::other("INQUIRY failed")));
        }
        Ok(self.inquiry.clone())
    }

    fn pci_ids(&mut self) -> io::Result<Option<PciIds>> {
        if self.pci_lookup_fails {
            return Err(io::Error::other("sysfs unreadable"));
        }
        Ok(self.pci_ids)
    }
}
