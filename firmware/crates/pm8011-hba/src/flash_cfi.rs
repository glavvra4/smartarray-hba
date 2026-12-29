//! The NOR flash behind a bus of 16 bits: its commands, its sectors, and what a sector and a bank have to be.
//!
//! The chip describes itself through the Common Flash Interface (CFI) and takes the commands of AMD or of Intel. During
//! an operation it returns its status instead of the data. With AMD bit 7 is the inverse of the data bit until the end,
//! bit 6 toggles with each read, and bit 5 reports a failure; with Intel bit 7 is set at the end, and the bits below
//! report failures. Every function leaves the chip in the mode in which it returns its data, whatever the result.
//!
//! Source of the Intel commands: the stock driver, `firmware.stp` 6.64, `0x808db728`. They have run only against the
//! mock of the tests: no board with such a chip has been tried.

use core::fmt;
use core::ops::Range;

use pm8011_boot::checksum::sum8;
use pm8011_boot::line::LineBuf;
use pm8011_proto::flash::{
    BANK_DATA, BANK_SIZE, FLASH_SIZE, FlashBank, FlashFault, MX29LV640EB_DEVICE, MX29LV640EB_MANUFACTURER, SECTOR_SIZE,
    SELECTOR_OFFSET,
};

/// The data of a sector of [`SECTOR_SIZE`], the unit of a write; the chip may have smaller ones.
pub type Sector = [u8; SECTOR_SIZE as usize];

/// The byte offset that takes the code of a command of AMD.
const COMMAND: u32 = 0xaaa;
/// The two cycles that start a command of AMD.
const UNLOCK_1: (u32, u16) = (COMMAND, 0xaa);
const UNLOCK_2: (u32, u16) = (0x554, 0x55);
/// The codes that make a chip of AMD and one of Intel return the data.
const AMD_RESET: u16 = 0xf0;
const INTEL_RESET: u16 = 0xff;
/// The byte offset of the query, the word `0x55`; it needs no unlock cycles.
const CFI_QUERY_OFFSET: u32 = 0x0aa;
const CFI_QUERY_CMD: u16 = 0x98;

const DATA_POLLING: u16 = 1 << 7;
const TOGGLE: u16 = 1 << 6;
const EXCEEDED: u16 = 1 << 5;

/// The commands of Intel. Those of a block go to the block, those of a word to the word.
const INTEL_READ_ID: u16 = 0x90;
const INTEL_LOCK_SETUP: u16 = 0x60;
const INTEL_ERASE_SETUP: u16 = 0x20;
const INTEL_CONFIRM: u16 = 0xd0;
const INTEL_PROGRAM: u16 = 0x40;
const INTEL_CLEAR_STATUS: u16 = 0x50;
/// The status of Intel: the operation is over, and the bits that the stock driver looks at then (`0x80896aac`).
const INTEL_READY: u16 = 1 << 7;
const INTEL_STATUS: u16 = 0xfe;

/// The primary command set of AMD, Fujitsu and Macronix in the CFI.
const CMDSET_AMD: u16 = 0x0002;
/// Those of Intel: the extended and the standard one.
const CMDSETS_INTEL: [u16; 2] = [0x0001, 0x0003];
/// The most regions of erase sectors that are read. The stock driver takes 16; chips have up to four.
const MAX_REGIONS: usize = 8;
/// The lowest word that the primary table of AMD can start at (`firmware.stp` `0x808964a4`).
const PRIMARY_TABLE_MIN: u16 = 0x33;
/// The word of that table with the place of the boot sectors, and its value for the ones at the top.
const BOOT_SECTORS: u32 = 0x0f;
const BOOT_SECTORS_TOP: u8 = 3;

/// The wait after a write. The stock driver has the same in its CFI query (`0x808962e4` of `firmware.stp` 6.64); the
/// data sheet of the MX29LV640EBTI-70G asks for a write cycle `tWC` of 70 ns and a valid status `tBUSY` after 90 ns.
const CMD_SETTLE_US: u32 = 1;
/// The wait between the last cycle of an erase and the first read of the status. The chip starts only after `tSEA`,
/// 50 us in the data sheet, and `tBUSY`; the stock driver waits 1000 us (`0x80896f88`).
const ERASE_SETTLE_US: u32 = 100;
const ERASE_POLL_US: u32 = 100;
const ERASE_LIMIT_US: u32 = 5_000_000;
const PROGRAM_POLL_US: u32 = 1;
const PROGRAM_LIMIT_US: u32 = 5_000;

/// The name that the containers of a bank start with.
const CONTAINER_NAME: &[u8; 7] = b"SANDMAN";
/// How much is read at a time to compare or to sum up; it goes to the stack.
const CHUNK: usize = 1024;

const _: () = assert!((BANK_DATA.end - BANK_DATA.start).is_multiple_of(CHUNK as u32));
const _: () = assert!(SECTOR_SIZE.is_multiple_of(CHUNK as u32));

/// The flash in the address space. The offsets count bytes; those of 16-bit accesses are even.
pub trait NorBus {
    /// Reads 16 bits; the byte at the lower offset is the low one. The chip has answered before any later access.
    fn read16(&mut self, offset: u32) -> u16;

    /// Writes 16 bits, a cycle of a command. No later access overtakes it.
    fn write16(&mut self, offset: u32, value: u16);

    /// Reads bytes from any offset. The range is in the flash.
    fn read_slice(&mut self, offset: u32, dst: &mut [u8]);

    /// Waits for at least the given time.
    fn delay_us(&mut self, us: u32);
}

/// The commands that a chip takes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashProtocol {
    /// Those of AMD, Fujitsu and Macronix.
    Amd,
    /// Those of Intel.
    Intel,
}

impl FlashProtocol {
    /// Returns the protocol of a primary command set in the CFI, `None` for one that is not known.
    pub fn from_cmdset(cmdset: u16) -> Option<Self> {
        match cmdset {
            CMDSET_AMD => Some(Self::Amd),
            _ if CMDSETS_INTEL.contains(&cmdset) => Some(Self::Intel),
            _ => None,
        }
    }
}

/// Neighbouring sectors of one size.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EraseRegion {
    /// The number of sectors.
    pub block_count: u32,
    /// The size of a sector in bytes.
    pub block_size: u32,
}

impl EraseRegion {
    /// The filler after the last region.
    const NONE: Self = Self { block_count: 0, block_size: 0 };
}

/// What the chip tells about itself through the Common Flash Interface. The regions cover the chip exactly.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CfiInfo {
    cmdset: u16,
    size_bytes: u32,
    regions: [EraseRegion; MAX_REGIONS],
    region_count: u8,
}

impl CfiInfo {
    /// Returns the description of a chip with the regions from the lowest offset up, `None` when they do not add up to
    /// the size or are too many.
    pub fn new(cmdset: u16, size_bytes: u32, regions: &[EraseRegion]) -> Option<Self> {
        let mut places = [EraseRegion::NONE; MAX_REGIONS];
        places.get_mut(..regions.len())?.copy_from_slice(regions);
        let covered = regions.iter().try_fold(0_u32, |sum, region| {
            region.block_count.checked_mul(region.block_size).and_then(|bytes| sum.checked_add(bytes))
        })?;
        let region_count = regions.len() as u8;
        (covered == size_bytes).then_some(Self { cmdset, size_bytes, regions: places, region_count })
    }

    /// Returns the primary command set, see [`FlashProtocol::from_cmdset`].
    pub const fn cmdset(&self) -> u16 {
        self.cmdset
    }

    /// Returns the size of the chip in bytes.
    pub const fn size_bytes(&self) -> u32 {
        self.size_bytes
    }

    /// Returns the regions from the lowest offset up.
    pub fn regions(&self) -> &[EraseRegion] {
        &self.regions[..usize::from(self.region_count)]
    }

    /// Returns the erase sectors that lie in a window as a whole, from the lowest offset up.
    pub fn sectors_in_window(&self, start: u32, len: u32) -> WindowSectors<'_> {
        WindowSectors { regions: self.regions(), block: 0, offset: 0, start, end: start.saturating_add(len) }
    }

    /// Returns whether an erase of the sectors in a window erases the window and nothing else, and none of them is
    /// larger than [`SECTOR_SIZE`].
    pub fn window_is_erase_safe(&self, start: u32, len: u32) -> bool {
        let mut covered = 0;
        for sector in self.sectors_in_window(start, len) {
            let size = sector.end - sector.start;
            if size > SECTOR_SIZE {
                return false;
            }
            covered += size;
        }
        covered == len
    }
}

/// The erase sectors in a window, see [`CfiInfo::sectors_in_window`].
#[derive(Debug, Clone)]
pub struct WindowSectors<'a> {
    /// The regions from the current one on, and the number of its sectors before the next one.
    regions: &'a [EraseRegion],
    block: u32,
    /// The start of the next sector.
    offset: u32,
    /// The window.
    start: u32,
    end: u32,
}

impl Iterator for WindowSectors<'_> {
    type Item = Range<u32>;

    fn next(&mut self) -> Option<Range<u32>> {
        loop {
            let (region, rest) = self.regions.split_first()?;
            if self.block == region.block_count {
                (self.regions, self.block) = (rest, 0);
                continue;
            }
            let sector = self.offset..self.offset + region.block_size;
            if sector.end > self.end {
                return None;
            }
            self.block += 1;
            self.offset = sector.end;
            if sector.start >= self.start {
                return Some(sector);
            }
        }
    }
}

/// Returns the sectors and the commands of a chip that is known by its manufacturer and device, for one without a CFI.
fn known_geometry(ids: (u16, u16)) -> Option<CfiInfo> {
    /// The boot sectors of the MX29LV640EB are at the bottom.
    const REGIONS: [EraseRegion; 2] =
        [EraseRegion { block_count: 8, block_size: 0x2000 }, EraseRegion { block_count: 127, block_size: 0x1_0000 }];
    match ids {
        (MX29LV640EB_MANUFACTURER, MX29LV640EB_DEVICE) => CfiInfo::new(CMDSET_AMD, FLASH_SIZE, &REGIONS),
        _ => None,
    }
}

/// An operation of the chip that failed, with its place.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipError {
    /// What went wrong.
    pub fault: FlashFault,
    /// The offset in the flash.
    pub offset: u32,
}

impl ChipError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        let what = match self.fault {
            FlashFault::Timeout => "did not finish in time",
            FlashFault::Failed => "reported a failure",
            FlashFault::Verify => "returns other data than was written",
        };
        line.put_str("the flash ").put_str(what).put_str(" at 0x").put_hex_u32(self.offset);
    }
}

impl fmt::Display for ChipError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for ChipError {}

/// The chip, with what it has told about itself at the start.
pub struct NorFlash<B> {
    bus: B,
    protocol: FlashProtocol,
    ids: (u16, u16),
    cfi: Option<CfiInfo>,
}

impl<B: NorBus> NorFlash<B> {
    /// Returns the chip, which is brought to its data from whatever the program before has left, and asked what it is.
    ///
    /// A chip whose commands are not known gets those of AMD, and these only to read its ID.
    pub fn new(bus: B) -> Self {
        let mut flash = Self { bus, protocol: FlashProtocol::Amd, ids: (0, 0), cfi: None };
        flash.reset_read_array();
        flash.cfi = flash.query_cfi();
        if let Some(protocol) = flash.cfi.and_then(|cfi| FlashProtocol::from_cmdset(cfi.cmdset)) {
            flash.protocol = protocol;
        }
        flash.ids = flash.autoselect();
        flash
    }

    /// Returns the bus of the chip.
    pub const fn bus(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Returns the manufacturer and the device.
    pub const fn ids(&self) -> (u16, u16) {
        self.ids
    }

    /// Returns what the chip has told through the CFI, `None` when it has not answered or the answer makes no sense.
    pub const fn cfi(&self) -> Option<CfiInfo> {
        self.cfi
    }

    /// Returns the sectors and the commands of the chip: from the CFI, or for a chip without one by its ID.
    pub fn geometry(&self) -> Option<CfiInfo> {
        self.cfi.or_else(|| known_geometry(self.ids))
    }

    /// Makes the chip return its data, whichever commands it takes.
    ///
    /// The order is that of the stock driver (`0x808962e4`). A chip of Intel does not know the first code, and the last
    /// one brings it back.
    fn reset_read_array(&mut self) {
        self.write_cycles(&[(COMMAND, AMD_RESET), (COMMAND, INTEL_RESET)]);
    }

    /// Writes the cycles of a command and gives the chip its time after each.
    fn write_cycles(&mut self, cycles: &[(u32, u16)]) {
        for (offset, value) in cycles {
            self.bus.write16(*offset, *value);
            self.bus.delay_us(CMD_SETTLE_US);
        }
    }

    /// Reads the manufacturer and the device.
    fn autoselect(&mut self) -> (u16, u16) {
        self.reset_read_array();
        match self.protocol {
            FlashProtocol::Amd => self.write_cycles(&[UNLOCK_1, UNLOCK_2, (COMMAND, 0x90)]),
            FlashProtocol::Intel => self.write_cycles(&[(0x000, INTEL_READ_ID)]),
        }
        let ids = (self.bus.read16(0x000), self.bus.read16(0x002));
        self.reset_read_array();
        ids
    }

    /// Asks the chip what it is, `None` when it does not answer the query or the answer makes no sense.
    ///
    /// The query is one cycle without the unlock offsets, so together with [`Self::autoselect`] it tells a bus that
    /// loses writes from a chip that has other unlock offsets.
    fn query_cfi(&mut self) -> Option<CfiInfo> {
        self.write_cycles(&[(0x000, AMD_RESET), (0x000, INTEL_RESET), (CFI_QUERY_OFFSET, CFI_QUERY_CMD)]);
        let info = self.read_cfi();
        self.reset_read_array();
        info
    }

    /// Reads the table of a chip that has taken the query, as the stock driver does (`0x808964a4..0x808968f0`).
    fn read_cfi(&mut self) -> Option<CfiInfo> {
        if [0x10, 0x11, 0x12].map(|word| self.cfi_byte(word)) != *b"QRY" {
            return None;
        }
        let cmdset = self.cfi_u16(0x13);
        let has_top_boot = cmdset == CMDSET_AMD && self.has_top_boot_sectors();
        let size_bytes = 1_u32.checked_shl(u32::from(self.cfi_byte(0x27)))?;
        let mut places = [EraseRegion::NONE; MAX_REGIONS];
        let regions = places.get_mut(..usize::from(self.cfi_byte(0x2c)))?;
        for (word, region) in (0x2d..).step_by(4).zip(regions.iter_mut()) {
            let (count, size) = (self.cfi_u16(word), self.cfi_u16(word + 2));
            let block_size = if size == 0 { 128 } else { u32::from(size) * 256 };
            *region = EraseRegion { block_count: u32::from(count) + 1, block_size };
        }
        if has_top_boot {
            regions.reverse();
        }
        CfiInfo::new(cmdset, size_bytes, regions)
    }

    /// Returns whether a chip of AMD has its boot sectors at the top. Such a chip lists its regions from the top down.
    ///
    /// The table of Intel has another meaning at this place.
    fn has_top_boot_sectors(&mut self) -> bool {
        let table = self.cfi_u16(0x15);
        if table < PRIMARY_TABLE_MIN {
            return false;
        }
        let table = u32::from(table);
        [0, 1, 2].map(|word| self.cfi_byte(table + word)) == *b"PRI"
            && self.cfi_byte(table + BOOT_SECTORS) == BOOT_SECTORS_TOP
    }

    /// Reads a byte of the table, the low one of a word.
    fn cfi_byte(&mut self, word: u32) -> u8 {
        self.bus.read16(word << 1) as u8
    }

    /// Reads two bytes of the table, the low one first.
    fn cfi_u16(&mut self, word: u32) -> u16 {
        u16::from_le_bytes([self.cfi_byte(word), self.cfi_byte(word + 1)])
    }

    /// Erases a sector of the chip, whatever its size: all its bytes become `0xff`. `on_wait` runs while the chip is
    /// busy.
    fn erase_sector(&mut self, sector: u32, on_wait: &mut dyn FnMut()) -> Result<(), ChipError> {
        match self.protocol {
            FlashProtocol::Amd => {
                self.write_cycles(&[UNLOCK_1, UNLOCK_2, (COMMAND, 0x80), UNLOCK_1, UNLOCK_2, (sector, 0x30)]);
                self.bus.delay_us(ERASE_SETTLE_US);
            }
            FlashProtocol::Intel => {
                self.unlock_block(sector, on_wait)?;
                self.write_cycles(&[(sector, INTEL_ERASE_SETUP), (sector, INTEL_CONFIRM)]);
            }
        }
        self.finish(sector, 0xffff, (ERASE_POLL_US, ERASE_LIMIT_US), on_wait)
    }

    /// Writes 16 bits at an even offset of an erased sector. `on_wait` runs while the chip is busy.
    fn program_word(&mut self, offset: u32, value: u16, on_wait: &mut dyn FnMut()) -> Result<(), ChipError> {
        // The erased state already.
        if value == 0xffff {
            return Ok(());
        }
        match self.protocol {
            FlashProtocol::Amd => {
                self.write_cycles(&[UNLOCK_1, UNLOCK_2, (COMMAND, 0xa0), (offset, value)]);
            }
            FlashProtocol::Intel => {
                self.write_cycles(&[(offset, INTEL_PROGRAM), (offset, value)]);
            }
        }
        self.finish(offset, value, (PROGRAM_POLL_US, PROGRAM_LIMIT_US), on_wait)
    }

    /// Takes the lock off the block of an offset and waits for completion: Intel blocks may be locked after power-on,
    /// and StrataFlash J3 clears lock bits asynchronously.
    fn unlock_block(&mut self, offset: u32, on_wait: &mut dyn FnMut()) -> Result<(), ChipError> {
        self.write_cycles(&[(offset, INTEL_LOCK_SETUP), (offset, INTEL_CONFIRM)]);
        self.finish(offset, 0xffff, (ERASE_POLL_US, ERASE_LIMIT_US), on_wait)
    }

    /// Erases [`SECTOR_SIZE`] bytes from an offset, writes the data and compares every byte.
    ///
    /// Only the sectors of the chip that lie in this window are erased. The caller has checked with
    /// [`CfiInfo::window_is_erase_safe`] that they fill it. `on_wait` runs again and again while the chip is busy, which
    /// takes seconds.
    ///
    /// # Errors
    ///
    /// The first [`ChipError`]; the contents of the window are not defined then.
    pub fn erase_and_program_sector(
        &mut self,
        geometry: &CfiInfo,
        sector: u32,
        data: &Sector,
        on_wait: &mut dyn FnMut(),
    ) -> Result<(), ChipError> {
        for part in geometry.sectors_in_window(sector, SECTOR_SIZE) {
            self.erase_sector(part.start, on_wait)?;
        }
        for (offset, bytes) in (sector..).step_by(2).zip(data.as_chunks::<2>().0) {
            self.program_word(offset, u16::from_le_bytes(*bytes), on_wait)?;
        }
        self.verify(sector, data)
    }

    fn verify(&mut self, sector: u32, data: &Sector) -> Result<(), ChipError> {
        let mut chunk = [0; CHUNK];
        for (offset, expected) in (sector..).step_by(CHUNK).zip(data.as_chunks::<CHUNK>().0) {
            self.bus.read_slice(offset, &mut chunk);
            if let Some(index) = chunk.iter().zip(expected).position(|(read, written)| read != written) {
                return Err(ChipError { fault: FlashFault::Verify, offset: offset + index as u32 });
            }
        }
        Ok(())
    }

    /// Ends an operation that leaves `value` at the offset: whatever the result, the chip returns its data then. The
    /// times are the pause between two looks and the limit.
    fn finish(
        &mut self,
        offset: u32,
        value: u16,
        times_us: (u32, u32),
        on_wait: &mut dyn FnMut(),
    ) -> Result<(), ChipError> {
        let result = self.wait(offset, value, times_us, on_wait);
        if self.protocol == FlashProtocol::Intel {
            // The bits of a failure stay until this command.
            self.write_cycles(&[(offset, INTEL_CLEAR_STATUS)]);
        }
        self.reset_read_array();
        result.map_err(|fault| ChipError { fault, offset })
    }

    /// Waits for the end of an operation that leaves `value` at the offset.
    fn wait(
        &mut self,
        offset: u32,
        value: u16,
        (poll_us, limit_us): (u32, u32),
        on_wait: &mut dyn FnMut(),
    ) -> Result<(), FlashFault> {
        let mut waited_us = 0;
        loop {
            match self.status(offset, value) {
                Status::Done => return Ok(()),
                // The operation may have ended between the reads.
                Status::Exceeded if self.status(offset, value) == Status::Done => return Ok(()),
                Status::Exceeded => return Err(FlashFault::Failed),
                Status::Busy if waited_us >= limit_us => return Err(FlashFault::Timeout),
                Status::Busy => on_wait(),
            }
            self.bus.delay_us(poll_us);
            waited_us += poll_us;
        }
    }

    /// Reads the state of an operation that leaves `value` at the offset.
    fn status(&mut self, offset: u32, value: u16) -> Status {
        match self.protocol {
            FlashProtocol::Amd => self.amd_status(offset, value),
            FlashProtocol::Intel => self.intel_status(offset),
        }
    }

    fn intel_status(&mut self, offset: u32) -> Status {
        match self.bus.read16(offset) & INTEL_STATUS {
            INTEL_READY => Status::Done,
            status if status & INTEL_READY != 0 => Status::Exceeded,
            _ => Status::Busy,
        }
    }

    fn amd_status(&mut self, offset: u32, value: u16) -> Status {
        let (first, second) = (self.bus.read16(offset), self.bus.read16(offset));
        let is_done = (first ^ second) & TOGGLE == 0 && (second ^ value) & DATA_POLLING == 0;
        match (is_done, second & EXCEEDED != 0) {
            (true, _) => Status::Done,
            (false, true) => Status::Exceeded,
            (false, false) => Status::Busy,
        }
    }
}

/// How far an operation of the chip is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Status {
    Busy,
    Done,
    /// The chip has given up, or has refused the operation.
    Exceeded,
}

/// Returns whether the ILA would start the bank: the containers are there and the sum of their bytes is 0.
pub fn validate_bank_image(bus: &mut impl NorBus, bank: FlashBank) -> bool {
    let start = bank.base() + BANK_DATA.start;
    let mut name = [0; CONTAINER_NAME.len()];
    bus.read_slice(start, &mut name);
    if name != *CONTAINER_NAME {
        return false;
    }
    let mut sum = 0_u8;
    let mut chunk = [0; CHUNK];
    for offset in (start..bank.base() + BANK_DATA.end).step_by(CHUNK) {
        bus.read_slice(offset, &mut chunk);
        sum = sum.wrapping_add(sum8(&chunk));
    }
    sum == 0
}

/// Fills the sector of [`SELECTOR_OFFSET`]: the number of the bank, `0xff` and a last byte that makes the sum 0.
pub fn build_flag_sector(target: FlashBank, sector: &mut Sector) {
    sector.fill(0xff);
    sector[0] = target as u8;
    let last = sector.len() - 1;
    sector[last] = 0;
    sector[last] = 0_u8.wrapping_sub(sum8(sector));
}

/// Why a sector must not be written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SectorError {
    /// The offset is no sector, or it is one of the ILA, of the selector or of the bank that runs.
    Forbidden,
    /// The bank that runs is not the selected one, or one of them is not known: no bank is free.
    BanksDiffer,
}

/// Checks that a sector belongs to the bank that neither runs nor is selected.
///
/// Nothing else protects the ILA and the running firmware: the host only names an offset.
///
/// # Errors
///
/// [`SectorError`].
pub fn check_sector_writable(
    offset: u32,
    booted: Option<FlashBank>,
    active: Option<FlashBank>,
) -> Result<(), SectorError> {
    let is_reserved = offset < BANK_DATA.start || offset == SELECTOR_OFFSET;
    if is_reserved || offset >= FLASH_SIZE || !offset.is_multiple_of(SECTOR_SIZE) {
        return Err(SectorError::Forbidden);
    }
    let bank = match (booted, active) {
        (Some(booted), Some(active)) if booted == active => booted,
        _ => return Err(SectorError::BanksDiffer),
    };
    let base = bank.other().base();
    let free = base + BANK_DATA.start..base + BANK_SIZE;
    if free.contains(&offset) { Ok(()) } else { Err(SectorError::Forbidden) }
}

#[cfg(test)]
pub(crate) mod mock;

#[cfg(test)]
mod tests {
    extern crate std;

    use std::boxed::Box;
    use std::vec;
    use std::vec::Vec;

    use pm8011_proto::flash::{FlashBank, FlashFault};

    use super::mock::{BOTTOM_BOOT, Breakdown, CfiTable, MockNor, Sectors};
    use super::{
        CfiInfo, ChipError, EraseRegion, FlashProtocol, NorFlash, Sector, SectorError, build_flag_sector,
        check_sector_writable, validate_bank_image,
    };

    const SECTOR: u32 = 0x41_0000;

    /// An operation on [`SECTOR`].
    type Operation = fn(&mut NorFlash<MockNor>) -> Result<(), ChipError>;

    const ERASE: Operation = |flash| flash.erase_sector(SECTOR, &mut || ());
    const PROGRAM: Operation = |flash| flash.program_word(SECTOR, 0, &mut || ());

    fn flash() -> NorFlash<MockNor> {
        NorFlash::new(MockNor::new())
    }

    /// Returns a chip with 128 sectors of 64 KiB and the commands of Intel.
    fn intel_flash() -> NorFlash<MockNor> {
        NorFlash::new(MockNor::with_sectors(FlashProtocol::Intel, &[(128, 0x1_0000)]))
    }

    /// Returns the description of a chip, as the driver has to see it.
    fn info(cmdset: u16, size_bytes: u32, regions: &[Sectors]) -> CfiInfo {
        let region = |(block_count, block_size): Sectors| EraseRegion { block_count, block_size };
        let regions: Vec<EraseRegion> = regions.iter().copied().map(region).collect();
        CfiInfo::new(cmdset, size_bytes, &regions).unwrap()
    }

    /// Erases and programs [`SECTOR`].
    fn write_sector(flash: &mut NorFlash<MockNor>, data: &Sector) -> Result<(), ChipError> {
        let geometry = flash.geometry().unwrap();
        flash.erase_and_program_sector(&geometry, SECTOR, data, &mut || ())
    }

    /// Returns data with a word of `0xffff` at the start of each 256 bytes.
    fn data() -> Box<Sector> {
        let mut data = Box::new([0; 0x1_0000]);
        for (index, byte) in data.iter_mut().enumerate() {
            *byte = if index % 256 < 2 { 0xff } else { (index % 251) as u8 };
        }
        data
    }

    #[test]
    fn autoselect_returns_the_ids_and_then_the_data_is_back() {
        let mut flash = flash();
        flash.bus().flash[0..4].copy_from_slice(&[1, 2, 3, 4]);
        assert_eq!(flash.autoselect(), (0x00c2, 0x22cb));
        assert!(flash.bus().returns_data());
        assert_eq!(flash.bus().flash[0..4], [1, 2, 3, 4]);

        // Something has left the chip in the middle.
        flash.bus().leave_in_autoselect();
        assert_eq!(flash.autoselect(), (0x00c2, 0x22cb));
        assert!(flash.bus().returns_data());
    }

    /// Returns the answer to the query of a chip whose CFI has the values.
    fn queried(cmdset: u16, size_shift: u8, regions: &[Sectors], primary: [u8; 3], boot: u8) -> Option<CfiInfo> {
        let protocol = FlashProtocol::from_cmdset(cmdset).unwrap_or(FlashProtocol::Amd);
        let mut bus = MockNor::with_sectors(protocol, &BOTTOM_BOOT);
        bus.cfi = Some(CfiTable { cmdset, size_shift, regions: regions.to_vec(), primary, boot });
        let mut flash = NorFlash::new(bus);
        assert!(flash.bus().returns_data(), "{cmdset:#x} {size_shift} {regions:?}");
        flash.cfi()
    }

    #[test]
    fn the_cfi_query_returns_the_size_and_the_regions() {
        type Case<'a> = (u16, u8, &'a [Sectors], Option<CfiInfo>);
        let cases: [Case<'_>; 9] = [
            (0x0002, 23, &BOTTOM_BOOT, Some(info(0x0002, 0x80_0000, &[(8, 0x2000), (127, 0x1_0000)]))),
            // The size 0 of a sector stands for 128 bytes.
            (0x0102, 23, &[(0x1_0000, 128)], Some(info(0x0102, 0x80_0000, &[(0x1_0000, 128)]))),
            (0x0002, 31, &[(0x8000, 0x1_0000)], Some(info(0x0002, 0x8000_0000, &[(0x8000, 0x1_0000)]))),
            (0x0002, 23, &[(16, 0x1_0000); 8], Some(info(0x0002, 0x80_0000, &[(16, 0x1_0000); 8]))),
            // More regions than there is place for, none, a sum that is not the size, and sizes of more than 32 bits.
            (0x0002, 23, &[(16, 0x1_0000); 9], None),
            (0x0002, 23, &[], None),
            (0x0002, 24, &BOTTOM_BOOT, None),
            (0x0002, 32, &BOTTOM_BOOT, None),
            (0x0002, 31, &[(0x1_0000, 0x1_0000)], None),
        ];
        for (cmdset, size_shift, regions, expected) in cases {
            assert_eq!(queried(cmdset, size_shift, regions, *b"PRI", 2), expected, "{size_shift} {regions:?}");
        }
    }

    #[test]
    fn a_chip_without_a_cfi_is_known_only_by_its_id() {
        let known = info(0x0002, 0x80_0000, &[(8, 0x2000), (127, 0x1_0000)]);
        for (ids, expected) in [((0x00c2, 0x22cb), Some(known)), ((0x00c2, 0x22c9), None), ((0x0001, 0x22cb), None)] {
            let mut bus = MockNor::new();
            (bus.cfi, bus.ids) = (None, ids);
            let flash = NorFlash::new(bus);
            assert_eq!((flash.ids(), flash.cfi(), flash.geometry()), (ids, None, expected));
        }
    }

    #[test]
    fn only_a_chip_of_amd_with_boot_sectors_at_the_top_has_its_regions_turned() {
        let (listed, turned) = ([(8, 0x2000), (127, 0x1_0000)], [(127, 0x1_0000), (8, 0x2000)]);
        for (cmdset, primary, boot, expected) in [
            (0x0002, b"PRI", 3, turned),
            (0x0002, b"PRI", 2, listed),
            (0x0002, b"ALT", 3, listed),
            // With Intel the word means something else.
            (0x0001, b"PRI", 3, listed),
            (0x0003, b"PRI", 3, listed),
        ] {
            let result = queried(cmdset, 23, &listed, *primary, boot);
            assert_eq!(result, Some(info(cmdset, 0x80_0000, &expected)), "{cmdset:#x} {primary:?} {boot}");
        }
    }

    #[test]
    fn a_window_is_safe_when_small_sectors_fill_it() {
        let boot = info(0x0002, 0x80_0000, &BOTTOM_BOOT);
        let large = info(0x0002, 0x80_0000, &[(64, 0x2_0000)]);
        for (geometry, start, len, is_safe) in [
            (boot, 0, 0x1_0000, true),
            (boot, 0x2000, 0x4000, true),
            (boot, 0x1_0000, 0x7f_0000, true),
            (boot, 0x7f_0000, 0x1_0000, true),
            // One end is inside of a sector, or behind the chip.
            (boot, 0x1000, 0x3000, false),
            (boot, 0x2000, 0x3000, false),
            (boot, 0x1_8000, 0x1_0000, false),
            (boot, 0x7f_0000, 0x2_0000, false),
            (boot, 0xffff_0000, 0x1_0000, false),
            // The sectors fit and are too large.
            (large, 0, 0x2_0000, false),
            (large, 0x1_0000, 0x1_0000, false),
        ] {
            assert_eq!(geometry.window_is_erase_safe(start, len), is_safe, "{start:#x} {len:#x}");
        }
    }

    #[test]
    fn a_new_driver_leaves_a_command_that_was_not_finished() {
        for mut bus in [MockNor::new(), MockNor::with_sectors(FlashProtocol::Intel, &[(128, 0x1_0000)])] {
            bus.leave_in_autoselect();
            assert!(NorFlash::new(bus).bus().returns_data());
        }
    }

    #[test]
    fn the_reset_of_amd_comes_before_the_one_of_intel() {
        for mut flash in [flash(), intel_flash()] {
            flash.bus().resets.clear();
            flash.reset_read_array();
            assert_eq!(flash.bus().resets, [0xf0, 0xff]);
        }
    }

    #[test]
    fn a_chip_of_intel_is_written_with_its_own_commands() {
        let (mut flash, data) = (intel_flash(), data());
        assert_eq!(flash.ids(), (0x0089, 0x8917));
        flash.bus().flash.fill(0);
        assert_eq!(write_sector(&mut flash, &data), Ok(()));
        let bus = flash.bus();
        assert!(bus.flash[0x41_0000..0x42_0000] == data[..], "the sector differs");
        assert_eq!((bus.flash[0x40_ffff], bus.flash[0x42_0000]), (0, 0));
        assert_eq!((bus.erased.as_slice(), bus.programmed, bus.unlocks), (&[SECTOR][..], 0x8000 - 256, 1));
        assert!(bus.returns_data());
    }

    #[test]
    fn intel_unlock_waits_for_ready_and_reports_failures() {
        let mut flash = intel_flash();
        flash.bus().unlock_delay_us = 300;
        let mut looks = 0;
        assert_eq!(flash.unlock_block(SECTOR, &mut || looks += 1), Ok(()));
        assert_eq!((looks, flash.bus().unlocks), (3, 1));
        assert!(flash.bus().returns_data());

        for (breakdown, fault) in [(Breakdown::Report, FlashFault::Failed), (Breakdown::Hang, FlashFault::Timeout)] {
            let mut flash = intel_flash();
            flash.bus().unlock_delay_us = 100;
            flash.bus().unlock_breakdown = Some(breakdown);
            assert_eq!(flash.erase_sector(SECTOR, &mut || ()), Err(ChipError { fault, offset: SECTOR }));
            assert!(flash.bus().returns_data(), "{breakdown:?}");
            assert!(flash.bus().erased.is_empty(), "{breakdown:?}");
        }
    }

    #[test]
    fn an_erase_changes_only_its_sector() {
        let mut flash = flash();
        flash.bus().flash.fill(0x55);
        assert_eq!(ERASE(&mut flash), Ok(()));
        let bytes = &flash.bus().flash;
        assert!(bytes[0x41_0000..0x42_0000].iter().all(|byte| *byte == 0xff));
        assert_eq!((bytes[0x40_ffff], bytes[0x42_0000]), (0x55, 0x55));
    }

    #[test]
    fn a_word_is_written_with_the_low_byte_first() {
        let mut flash = flash();
        assert_eq!(flash.program_word(SECTOR + 2, 0x1234, &mut || ()), Ok(()));
        assert_eq!(flash.bus().flash[0x41_0000..0x41_0006], [0xff, 0xff, 0x34, 0x12, 0xff, 0xff]);
    }

    #[test]
    fn a_word_of_the_erased_state_is_not_written() {
        let mut flash = flash();
        assert_eq!(flash.program_word(SECTOR, 0xffff, &mut || ()), Ok(()));
        assert_eq!(flash.bus().programmed, 0);
    }

    #[test]
    fn a_sector_gets_the_data() {
        let (mut flash, data) = (flash(), data());
        flash.bus().flash.fill(0);
        assert_eq!(write_sector(&mut flash, &data), Ok(()));
        assert!(flash.bus().flash[0x41_0000..0x42_0000] == data[..], "the sector differs");
        let bus = flash.bus();
        assert_eq!((bus.erased.as_slice(), bus.programmed), (&[SECTOR][..], 0x8000 - 256));
        assert!(bus.returns_data());
    }

    #[test]
    fn a_failed_operation_tells_its_place_and_leaves_the_data_readable() {
        // The offset of an erase is that of the sector; the words after it are programmed.
        for (offset, breakdown, fault) in [
            (SECTOR, Breakdown::Hang, FlashFault::Timeout),
            (SECTOR, Breakdown::Report, FlashFault::Failed),
            (SECTOR + 0x102, Breakdown::Hang, FlashFault::Timeout),
            (SECTOR + 0x102, Breakdown::Report, FlashFault::Failed),
            (SECTOR + 0x102, Breakdown::Corrupt, FlashFault::Verify),
        ] {
            for mut flash in [flash(), intel_flash()] {
                flash.bus().breakdown = Some((offset, breakdown));
                let result = write_sector(&mut flash, &data());
                assert_eq!(result, Err(ChipError { fault, offset }), "{offset:#x} {breakdown:?}");
                assert!(flash.bus().returns_data(), "{offset:#x} {breakdown:?}");
                // Nothing of the failure stays in the chip.
                flash.bus().breakdown = None;
                assert_eq!(write_sector(&mut flash, &data()), Ok(()), "{offset:#x} {breakdown:?}");
            }
        }
    }

    #[test]
    fn a_finished_operation_resets_the_chip_once() {
        for operation in [ERASE, PROGRAM] {
            let mut flash = flash();
            flash.bus().resets.clear();
            assert_eq!(operation(&mut flash), Ok(()));
            assert_eq!(flash.bus().resets, [0xf0, 0xff]);
        }
    }

    #[test]
    fn the_wait_for_the_chip_has_a_limit() {
        // The cycles, the start of the erase of AMD, the limit, the clear of the status of Intel and the two resets.
        let mut intel_program = intel_flash();
        assert_eq!(intel_program.unlock_block(SECTOR, &mut || ()), Ok(()));
        for (mut flash, operation, time_us) in [
            (flash(), ERASE, 5_000_108),
            (flash(), PROGRAM, 5_006),
            (intel_flash(), ERASE, 5_000_010),
            (intel_program, PROGRAM, 5_005),
        ] {
            flash.bus().time_us = 0;
            flash.bus().breakdown = Some((SECTOR, Breakdown::Hang));
            assert_eq!(operation(&mut flash), Err(ChipError { fault: FlashFault::Timeout, offset: SECTOR }));
            assert_eq!(flash.bus().time_us, time_us);
        }
    }

    #[test]
    fn the_caller_runs_at_each_look_at_a_busy_chip() {
        let (mut flash, mut looks) = (flash(), 0);
        flash.bus().breakdown = Some((SECTOR, Breakdown::Hang));
        assert!(flash.erase_sector(SECTOR, &mut || looks += 1).is_err());
        // One each 100 us of the 5 s.
        assert_eq!(looks, 50_000);
    }

    #[test]
    fn a_bank_is_valid_with_its_name_and_a_sum_of_0() {
        let mut bus = MockNor::new();
        assert!(!validate_bank_image(&mut bus, FlashBank::First), "an erased bank");
        bus.put_image(FlashBank::Second);
        assert!(!validate_bank_image(&mut bus, FlashBank::First));
        assert!(validate_bank_image(&mut bus, FlashBank::Second));

        // The sum covers the first and the last byte of the containers and nothing around them.
        for (offset, is_valid) in [(0x41_0010, false), (0x78_ffff, false), (0x40_ffff, true), (0x79_0000, true)] {
            bus.flash[offset] ^= 1;
            assert_eq!(validate_bank_image(&mut bus, FlashBank::Second), is_valid, "{offset:#x}");
            bus.flash[offset] ^= 1;
        }

        // The name is wrong and the sum is right.
        bus.flash.swap(0x41_0000, 0x41_0001);
        assert!(!validate_bank_image(&mut bus, FlashBank::Second));
    }

    #[test]
    fn the_flag_sector_has_the_bank_first_and_a_sum_of_0() {
        for (bank, first, last) in [(FlashBank::First, 1, 0xfd), (FlashBank::Second, 2, 0xfc)] {
            let mut sector = Box::new([0; 0x1_0000]);
            build_flag_sector(bank, &mut sector);
            assert_eq!((sector[0], sector[0xffff]), (first, last));
            assert!(sector[1..0xffff].iter().all(|byte| *byte == 0xff));
            assert_eq!(sector.iter().map(|byte| u32::from(*byte)).sum::<u32>() % 256, 0);
        }
    }

    /// Returns the sectors of the flash that may be written, as ranges.
    fn writable(booted: Option<FlashBank>, active: Option<FlashBank>) -> Vec<(u32, u32)> {
        let mut ranges: Vec<(u32, u32)> = vec![];
        for offset in (0..0x100_0000).step_by(0x1_0000) {
            if check_sector_writable(offset, booted, active).is_err() {
                continue;
            }
            match ranges.last_mut() {
                Some((_, end)) if *end == offset => *end += 0x1_0000,
                _ => ranges.push((offset, offset + 0x1_0000)),
            }
        }
        ranges
    }

    #[test]
    fn only_the_containers_of_the_free_bank_are_writable() {
        let (first, second) = (Some(FlashBank::First), Some(FlashBank::Second));
        assert_eq!(writable(first, first), [(0x41_0000, 0x80_0000)]);
        assert_eq!(writable(second, second), [(0x01_0000, 0x40_0000)]);
        for (booted, active) in [(first, second), (second, first), (None, first), (first, None), (None, None)] {
            assert!(writable(booted, active).is_empty(), "{booted:?} {active:?}");
            assert_eq!(check_sector_writable(SECTOR, booted, active), Err(SectorError::BanksDiffer));
        }
    }

    #[test]
    fn a_reserved_sector_is_forbidden_in_any_state() {
        for bank in [None, Some(FlashBank::First), Some(FlashBank::Second)] {
            for offset in [0, 0x2000, 0xffff, 0x40_0000, 0x41_0001, 0x01_8000, 0x80_0000, 0xffff_0000] {
                let result = check_sector_writable(offset, bank, bank);
                assert_eq!(result, Err(SectorError::Forbidden), "{offset:#x} {bank:?}");
            }
        }
    }
}
