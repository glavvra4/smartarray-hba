//! The flash in the uncached address space behind [`NorBus`], and the bank the ILA has started from.
//!
//! The program runs from the DDR2 and so do its vectors, so nothing needs the flash while the chip is busy.
//! The firmware runs with interrupts off (`Status.IE` is 0). If that changes, a command and the read of the ID, the CFI
//! or the status after it have to run with interrupts disabled.

// The mapped flash is reached through raw pointers.
#![allow(unsafe_code)]

use core::ptr;

use pm8011_boot::arch::mips;
use pm8011_boot::handoff::Handoff;
use pm8011_boot::{flash, time};
use pm8011_pac::addr;
use pm8011_proto::flash::{FlashBank, SELECTOR_OFFSET};

use crate::flash_cfi::NorBus;

const _: () = assert!(addr::FLASH_SIZE == pm8011_proto::flash::FLASH_SIZE);

/// Returns the bank of the handoff, `None` for a number that is no bank.
pub(super) fn booted_bank(handoff: &Handoff) -> Option<FlashBank> {
    FlashBank::from_raw(u8::try_from(handoff.bank).ok()?)
}

/// Resolves the running bank: from the ILA handoff when valid, otherwise from the flash selector at `0x400000`.
pub(super) fn effective_booted_bank(handoff: Option<&Handoff>) -> Option<FlashBank> {
    handoff.and_then(booted_bank).or_else(|| {
        let mut selector = [0_u8; 4];
        flash::read(SELECTOR_OFFSET, &mut selector);
        FlashBank::from_raw(selector[0])
    })
}

/// The window of the flash. Only one exists: two drivers would mix their commands.
pub(super) struct Pm8011NorBus(());

impl Pm8011NorBus {
    /// Returns the window. The caller makes one and gives it to the driver of the chip.
    pub(super) const fn new() -> Self {
        Self(())
    }

    /// Returns the address of 16 bits; the offset wraps around at the end of the flash.
    const fn address(offset: u32) -> usize {
        (addr::FLASH + (offset & (addr::FLASH_SIZE - 2))) as usize
    }

    fn read_bytes(&mut self, offset: u32, dst: &mut [u8]) {
        for (offset, byte) in (offset..).zip(dst) {
            let [low, high] = self.read16(offset).to_le_bytes();
            *byte = if offset.is_multiple_of(2) { low } else { high };
        }
    }
}

impl NorBus for Pm8011NorBus {
    fn read16(&mut self, offset: u32) -> u16 {
        mips::sync();
        // SAFETY: the address is aligned and in the flash, which is always mapped there.
        let value = unsafe { ptr::read_volatile(Self::address(offset) as *const u16) };
        // The core does not wait for the data of a load by itself: a posted write to another address, such as the reset
        // of the chip, would overtake the read on the bus.
        mips::complete_load(u32::from(value));
        value
    }

    fn write16(&mut self, offset: u32, value: u16) {
        // SAFETY: the address is aligned and in the flash; a write there is a cycle of a command and changes no memory
        // of the program.
        unsafe { ptr::write_volatile(Self::address(offset) as *mut u16, value) };
        mips::sync();
    }

    fn read_slice(&mut self, offset: u32, dst: &mut [u8]) {
        // The words in the middle at once, the bytes around them one by one.
        let head_len = dst.len().min((offset.wrapping_neg() % 4) as usize);
        let (head, rest) = dst.split_at_mut(head_len);
        let (words, tail) = rest.split_at_mut(rest.len() & !3);
        let words_offset = offset + head.len() as u32;
        let tail_offset = words_offset + words.len() as u32;
        self.read_bytes(offset, head);
        flash::read(words_offset, words);
        if let Some(last) = words.last_chunk::<4>() {
            // As in `read16`: a command after this must not overtake the last read on the bus.
            mips::complete_load(u32::from_le_bytes(*last));
        }
        self.read_bytes(tail_offset, tail);
    }

    fn delay_us(&mut self, us: u32) {
        time::udelay(us);
    }
}
