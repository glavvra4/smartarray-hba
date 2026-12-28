//! Reads of the flash, which is mapped into the address space. The writes are in `pm8011-hba`.

// The mapped flash is reached through a raw pointer.
#![allow(unsafe_code)]

use core::ptr;

use pm8011_pac::addr;

use crate::handoff::BOOT_CFG_OFFSETS;

/// The offset of the `boot_cfg`, which the ILA calls `initstring`, in the first image.
pub const BOOT_CFG: u32 = BOOT_CFG_OFFSETS[0];

/// Reads bytes from an offset that is aligned to a word; the length is a multiple of four.
pub fn read(offset: u32, bytes: &mut [u8]) {
    for (offset, word) in (offset..).step_by(4).zip(bytes.as_chunks_mut::<4>().0) {
        *word = read_word(offset).to_le_bytes();
    }
}

/// Reads a word; the offset wraps around at the end of the flash.
fn read_word(offset: u32) -> u32 {
    let address = addr::FLASH + (offset & (addr::FLASH_SIZE - 4));
    // SAFETY: the address is aligned and in the flash, which is always mapped there; a read has no side effect.
    unsafe { ptr::read_volatile(address as usize as *const u32) }
}
