//! The tables of the SAS block in the GSM as registers, and the lines of the data cache over the IOST.

use pm8011_boot::arch::mips;
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::periph;
use pm8011_pac::sas::IOST_FLUSH;

use super::{COMMAND_TIMEOUT_US, wait};
use crate::hw::memory::GSM_ITCT;
use crate::sas::iost::IostEntry;
use crate::sas::itct::{ItctEntry, ItctTag};
use crate::sas::phy::SasHwError;

/// The number of words in an entry of the ITCT.
pub(super) const ITCT_WORDS: usize = size_of::<ItctEntry>() / 4;
/// The size in bytes of the half of an IOST entry that the hardware reads and writes: one line of the data cache.
pub(super) const IOST_HARDWARE_SIZE: u32 = size_of::<IostEntry>() as u32;

/// Returns words of the GSM; there are none for a range outside of it, which only broken elements have.
pub(super) fn cells(offset: u32, count: usize) -> &'static [ReadWrite<u32>] {
    periph::gsm_range(offset, count).unwrap_or(&[])
}

pub(super) fn itct_cells(tag: ItctTag) -> &'static [ReadWrite<u32>] {
    cells(GSM_ITCT + u32::from(tag.index()) * size_of::<ItctEntry>() as u32, ITCT_WORDS)
}

/// Returns the cached address and the words of an entry of the IOST, `None` for a number above the table.
pub(super) fn iost_entry(index: u16) -> Option<(u32, &'static [ReadWrite<u32>; 16])> {
    let cells = periph::iost_entry(index)?;
    Some(((&raw const *cells) as usize as u32, cells))
}

/// Returns an entry as [`iost_entry`] does, after the cached copy of its hardware half is dropped: the next read gets
/// what the hardware has written.
pub(super) fn fresh_iost_entry(index: u16) -> Option<(u32, &'static [ReadWrite<u32>; 16])> {
    let entry = iost_entry(index)?;
    // SAFETY: the line holds nothing but the entry, and every write of the CPU to it was written back at once.
    unsafe { mips::dcache_invalidate_range(entry.0, IOST_HARDWARE_SIZE) };
    Some(entry)
}

/// Takes the copy of an entry out of the cache of the hardware. The entry in the memory is invalid already.
pub(super) fn flush_iost(index: u16) -> Result<(), SasHwError> {
    let flush = &periph::hsst().iost_flush;
    wait_iost_flush(flush)?;
    flush.write(IOST_FLUSH | u32::from(index));
    wait_iost_flush(flush)
}

/// Waits until no flush of the IOST runs.
fn wait_iost_flush(flush: &ReadWrite<u32>) -> Result<(), SasHwError> {
    wait("iost flush", COMMAND_TIMEOUT_US, &mut || flush.read() & IOST_FLUSH == 0)
}

pub(super) fn zero_cells(cells: &[ReadWrite<u32>]) {
    for cell in cells {
        cell.write(0);
    }
}
