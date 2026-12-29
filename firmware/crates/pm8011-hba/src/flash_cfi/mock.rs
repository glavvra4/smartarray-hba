//! The chip for the tests: it follows the cycles of the commands and panics on any that the real one would not take, or
//! that comes too early.
//!
//! The commands of AMD are those of the data sheet of the MX29LV640EB, the ones of Intel follow the stock driver
//! (`firmware.stp` 6.64, `0x808db728`): no real chip of Intel stands behind this side of the mock.

extern crate std;

use std::ops::Range;
use std::vec;
use std::vec::Vec;

use pm8011_proto::flash::FlashBank;

use super::{FlashProtocol, NorBus};

const ERASE_US: u64 = 700_000;
const PROGRAM_US: u64 = 11;
/// The time from a write to the next access: the write cycle `tWC` is 70 ns and the status is valid after `tBUSY`,
/// 90 ns; the clock counts microseconds.
const T_CMD_US: u64 = 1;
/// The time-out of a sector erase: until then a chip of AMD waits for more sectors and has not started.
const T_SEA_US: u64 = 50;
/// The status of Intel: ready, and a failed erase or program.
const READY: u16 = 0x80;
const FAILED: u16 = 0x30;

/// The first word of the primary table in the CFI.
const PRIMARY_TABLE: u8 = 0x60;

/// Neighbouring sectors: their number and the size of each.
pub(crate) type Sectors = (u32, u32);

/// The sectors of the MX29LV640EB, with the boot ones at the bottom.
pub(crate) const BOTTOM_BOOT: [Sectors; 2] = [(8, 0x2000), (127, 0x1_0000)];
/// The sectors of a chip with the boot ones at the top.
pub(crate) const TOP_BOOT: [Sectors; 2] = [(127, 0x1_0000), (8, 0x2000)];

/// How an operation goes wrong.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Breakdown {
    /// It never ends.
    Hang,
    /// The chip gives up and says so.
    Report,
    /// It ends, and the low byte has a wrong bit.
    Corrupt,
}

/// What the chip answers to the query of the CFI.
#[derive(Debug, Clone)]
pub(crate) struct CfiTable {
    pub(crate) cmdset: u16,
    /// The power of two of the size.
    pub(crate) size_shift: u8,
    /// The regions in the order of the table.
    pub(crate) regions: Vec<Sectors>,
    /// The signature of the primary table.
    pub(crate) primary: [u8; 3],
    /// The word `0x0f` of the primary table: with AMD, 2 for boot sectors at the bottom and 3 for the top.
    pub(crate) boot: u8,
}

impl CfiTable {
    fn byte(&self, word: u32) -> u8 {
        let primary = u32::from(PRIMARY_TABLE);
        match word {
            0x10..0x13 => b"QRY"[word as usize - 0x10],
            0x13..0x15 => self.cmdset.to_le_bytes()[word as usize - 0x13],
            0x15 => PRIMARY_TABLE,
            0x16 => 0,
            0x27 => self.size_shift,
            0x2c => self.regions.len() as u8,
            0x2d..0x60 => {
                let index = word as usize - 0x2d;
                let (count, size) = self.regions[index / 4];
                let entry = ((size / 256) << 16) | (count - 1);
                entry.to_le_bytes()[index % 4]
            }
            _ if (primary..primary + 3).contains(&word) => self.primary[(word - primary) as usize],
            _ if word == primary + 0x0f => self.boot,
            _ => panic!("a read of the CFI at the word {word:#x}"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    Data,
    Unlocked(u8),
    Autoselect,
    CfiQuery,
    Program,
    EraseUnlocked(u8),
    /// An operation that leaves the value at the end.
    Busy {
        value: u16,
        /// When the status may be read.
        status_us: u64,
        until_us: u64,
        breakdown: Option<Breakdown>,
    },
    /// Intel: the first cycle of a change of the lock and of an erase.
    LockSetup,
    EraseSetup,
    /// Intel: reads return the status, also after the end of an operation.
    Status,
    /// Intel: a code that is no command has come; only a reset is taken.
    Undefined,
}

/// The chip. A test changes the fields before an operation and looks at them after; what the chip is has to be set
/// before the driver asks it.
pub(crate) struct MockNor {
    pub(crate) flash: Vec<u8>,
    pub(crate) ids: (u16, u16),
    /// The table of the CFI, `None` for a chip without one.
    pub(crate) cfi: Option<CfiTable>,
    /// The offset of the operation that goes wrong.
    pub(crate) breakdown: Option<(u32, Breakdown)>,
    /// The sectors that were erased.
    pub(crate) erased: Vec<u32>,
    /// The number of words that were written.
    pub(crate) programmed: usize,
    /// Intel: how many block unlocks were issued.
    pub(crate) unlocks: usize,
    /// Intel: optional duration of a block unlock (models StrataFlash J3 asynchronous unlock).
    pub(crate) unlock_delay_us: u64,
    /// Intel: optional failure injected into a block unlock.
    pub(crate) unlock_breakdown: Option<Breakdown>,
    /// The codes that were written to bring the data back.
    pub(crate) resets: Vec<u16>,
    /// How long the driver has waited.
    pub(crate) time_us: u64,
    protocol: FlashProtocol,
    /// The sectors as they are, from the lowest offset up.
    sectors: Vec<Range<u32>>,
    /// Intel: the starts of the sectors without a lock.
    unlocked: Vec<u32>,
    /// Intel: the bits of the status that stay until they are cleared.
    failures: u16,
    /// The time of the last write, until the chip is ready for the next access.
    last_write_us: Option<u64>,
    state: State,
    toggle: u16,
}

impl MockNor {
    /// Returns an erased chip of the P212.
    pub(crate) fn new() -> Self {
        Self::with_sectors(FlashProtocol::Amd, &BOTTOM_BOOT)
    }

    /// Returns an erased chip with the sectors from the lowest offset up. Its CFI lists them in the same order.
    pub(crate) fn with_sectors(protocol: FlashProtocol, regions: &[Sectors]) -> Self {
        let mut sectors: Vec<Range<u32>> = Vec::new();
        for (count, size) in regions {
            for _ in 0..*count {
                let start = sectors.last().map_or(0, |sector| sector.end);
                sectors.push(start..start + size);
            }
        }
        let size = sectors.last().map_or(0, |sector| sector.end);
        let (ids, cmdset) = match protocol {
            FlashProtocol::Amd => ((0x00c2, 0x22cb), 0x0002),
            FlashProtocol::Intel => ((0x0089, 0x8917), 0x0003),
        };
        let size_shift = size.ilog2() as u8;
        Self {
            flash: vec![0xff; size as usize],
            ids,
            cfi: Some(CfiTable { cmdset, size_shift, regions: regions.to_vec(), primary: *b"PRI", boot: 2 }),
            breakdown: None,
            erased: Vec::new(),
            programmed: 0,
            unlocks: 0,
            unlock_delay_us: 0,
            unlock_breakdown: None,
            resets: Vec::new(),
            time_us: 0,
            protocol,
            sectors,
            unlocked: Vec::new(),
            failures: 0,
            last_write_us: None,
            state: State::Data,
            toggle: 0,
        }
    }

    /// Returns an erased chip of AMD with its boot sectors at the top. Its CFI lists the regions from the top down.
    pub(crate) fn with_top_boot() -> Self {
        let mut chip = Self::with_sectors(FlashProtocol::Amd, &TOP_BOOT);
        let table = chip.cfi.as_mut().unwrap();
        (table.regions, table.boot) = (vec![(8, 0x2000), (127, 0x1_0000)], 3);
        chip
    }

    /// Returns whether a read returns the data.
    pub(crate) fn returns_data(&self) -> bool {
        self.state == State::Data
    }

    pub(crate) fn leave_in_autoselect(&mut self) {
        self.state = State::Autoselect;
    }

    /// Writes containers with a right sum to a bank.
    pub(crate) fn put_image(&mut self, bank: FlashBank) {
        let start = bank.base() as usize + 0x1_0000;
        let data = &mut self.flash[start..start + 0x38_0000];
        data.fill(0);
        data[..12].copy_from_slice(b"SANDMAN 1.00");
        let sum = data.iter().fold(0_u8, |sum, byte| sum.wrapping_add(*byte));
        data[0x37_ffff] = 0_u8.wrapping_sub(sum);
    }

    fn start(&mut self, offset: u32, value: u16, settle_us: u64, duration_us: u64) {
        let breakdown = self.breakdown.filter(|(at, _)| *at == offset).map(|(_, breakdown)| breakdown);
        if breakdown == Some(Breakdown::Corrupt) {
            self.flash[offset as usize] ^= 1;
        }
        let (status_us, until_us) = (self.time_us + settle_us, self.time_us + duration_us);
        self.state = State::Busy { value, status_us, until_us, breakdown };
    }

    /// Returns the sector of an offset.
    fn sector_of(&self, offset: u32) -> Range<u32> {
        self.sectors.iter().find(|sector| sector.contains(&offset)).unwrap().clone()
    }

    /// Checks that a chip of Intel may change the sector of an offset.
    fn assert_unlocked(&self, offset: u32) {
        let is_open = self.protocol == FlashProtocol::Amd || self.unlocked.contains(&self.sector_of(offset).start);
        assert!(is_open, "a change of a locked sector at {offset:#x}");
    }

    fn erase(&mut self, offset: u32) {
        self.assert_unlocked(offset);
        let sector = self.sector_of(offset);
        assert_eq!(sector.start, offset, "an erase inside of a sector");
        self.erased.push(offset);
        self.flash[sector.start as usize..sector.end as usize].fill(0xff);
        let settle_us = match self.protocol {
            FlashProtocol::Amd => T_SEA_US,
            FlashProtocol::Intel => T_CMD_US,
        };
        self.start(offset, 0xffff, settle_us, ERASE_US);
    }

    /// Writes a word: a bit goes from 1 to 0 and not back.
    fn program(&mut self, offset: u32, value: u16) {
        self.assert_unlocked(offset);
        self.programmed += 1;
        for (byte, value) in self.flash[offset as usize..][..2].iter_mut().zip(value.to_le_bytes()) {
            *byte &= value;
        }
        self.start(offset, value, T_CMD_US, PROGRAM_US);
    }

    fn word(&self, offset: u32) -> u16 {
        u16::from_le_bytes([self.flash[offset as usize], self.flash[offset as usize + 1]])
    }

    /// Returns a word of the CFI. A chip without the table answers with ones.
    fn cfi_word(&self, offset: u32) -> u16 {
        self.cfi.as_ref().map_or(0xffff, |table| u16::from(table.byte(offset / 2)))
    }

    /// Returns the status of an operation of AMD, or the data after its end.
    fn amd_status(&mut self, offset: u32, value: u16, is_over: bool, breakdown: Option<Breakdown>) -> u16 {
        let exceeded = match breakdown {
            None | Some(Breakdown::Corrupt) if is_over => {
                self.state = State::Data;
                return self.word(offset);
            }
            Some(Breakdown::Report) if is_over => 1 << 5,
            _ => 0,
        };
        self.toggle ^= 1 << 6;
        (!value & (1 << 7)) | self.toggle | exceeded
    }

    /// Returns the status of an operation of Intel; it stays after the end.
    fn intel_status(&mut self, is_over: bool, breakdown: Option<Breakdown>) -> u16 {
        if !is_over || breakdown == Some(Breakdown::Hang) {
            return 0;
        }
        if breakdown == Some(Breakdown::Report) {
            self.failures = FAILED;
        }
        self.state = State::Status;
        READY | self.failures
    }

    fn write_amd(&mut self, offset: u32, value: u16) {
        self.state = match (self.state, offset, value) {
            (State::Program, _, _) => return self.program(offset, value),
            (_, _, 0xf0) => State::Data,
            // The reset of Intel is no command here, and does no harm to a chip that returns its data.
            (State::Data, _, 0xff) => State::Data,
            (State::Data, 0x0aa, 0x98) => State::CfiQuery,
            (State::Data, 0xaaa, 0xaa) => State::Unlocked(1),
            (State::Unlocked(1), 0x554, 0x55) => State::Unlocked(2),
            (State::Unlocked(2), 0xaaa, 0x90) => State::Autoselect,
            (State::Unlocked(2), 0xaaa, 0xa0) => State::Program,
            (State::Unlocked(2), 0xaaa, 0x80) => State::EraseUnlocked(0),
            (State::EraseUnlocked(0), 0xaaa, 0xaa) => State::EraseUnlocked(1),
            (State::EraseUnlocked(1), 0x554, 0x55) => State::EraseUnlocked(2),
            (State::EraseUnlocked(2), _, 0x30) => return self.erase(offset),
            (state, ..) => panic!("the cycle {value:#x} at {offset:#x} in {state:?}"),
        };
    }

    /// Takes a cycle of Intel. An operation that hangs ends with the reset, unlike on a real chip.
    fn write_intel(&mut self, offset: u32, value: u16) {
        self.state = match (self.state, value) {
            (State::Program, _) => return self.program(offset, value),
            (State::LockSetup, 0xd0) => {
                self.unlocks += 1;
                let start = self.sector_of(offset).start;
                if !self.unlocked.contains(&start) {
                    self.unlocked.push(start);
                }
                if self.unlock_delay_us > 0 || self.unlock_breakdown.is_some() {
                    let (status_us, until_us) = (self.time_us + T_CMD_US, self.time_us + self.unlock_delay_us);
                    State::Busy { value: 0xffff, status_us, until_us, breakdown: self.unlock_breakdown }
                } else {
                    State::Status
                }
            }
            (State::EraseSetup, 0xd0) => return self.erase(offset),
            (_, 0xff) => State::Data,
            (state @ State::Busy { .. }, 0x50 | 0xf0) => state,
            (_, 0xf0) => State::Undefined,
            (State::Status, 0x50) => {
                self.failures = 0;
                State::Status
            }
            (State::Data, 0x98) if offset == 0x0aa => State::CfiQuery,
            (State::Data, 0x90) => State::Autoselect,
            (State::Data | State::Status, 0x60) => State::LockSetup,
            (State::Data | State::Status, 0x20) => State::EraseSetup,
            (State::Data | State::Status, 0x40) => State::Program,
            (state, _) => panic!("the cycle {value:#x} at {offset:#x} in {state:?}"),
        };
    }

    fn assert_settled(&self) {
        assert!(self.last_write_us.is_none(), "an access less than {T_CMD_US} us after a write in {:?}", self.state);
    }
}

impl NorBus for MockNor {
    fn read16(&mut self, offset: u32) -> u16 {
        assert!(offset.is_multiple_of(2), "a read of 16 bits at {offset:#x}");
        self.assert_settled();
        match (self.state, offset) {
            (State::Data, _) => self.word(offset),
            (State::Autoselect, 0) => self.ids.0,
            (State::Autoselect, 2) => self.ids.1,
            (State::CfiQuery, _) => self.cfi_word(offset),
            (State::Status, _) => READY | self.failures,
            (State::Busy { value, status_us, until_us, breakdown }, _) => {
                assert!(self.time_us >= status_us, "a read of the status before the operation has started");
                let is_over = self.time_us >= until_us;
                match self.protocol {
                    FlashProtocol::Amd => self.amd_status(offset, value, is_over, breakdown),
                    FlashProtocol::Intel => self.intel_status(is_over, breakdown),
                }
            }
            (state, _) => panic!("a read at {offset:#x} in {state:?}"),
        }
    }

    fn write16(&mut self, offset: u32, value: u16) {
        self.assert_settled();
        self.last_write_us = Some(self.time_us);
        if self.state != State::Program && matches!(value, 0xf0 | 0xff) {
            self.resets.push(value);
        }
        match self.protocol {
            FlashProtocol::Amd => self.write_amd(offset, value),
            FlashProtocol::Intel => self.write_intel(offset, value),
        }
    }

    /// The offset wraps around at the end of the chip, as the address lines do.
    fn read_slice(&mut self, offset: u32, dst: &mut [u8]) {
        assert!(self.returns_data(), "a read of the data in {:?}", self.state);
        self.assert_settled();
        let start = offset as usize % self.flash.len();
        dst.copy_from_slice(&self.flash[start..][..dst.len()]);
    }

    fn delay_us(&mut self, us: u32) {
        self.time_us += u64::from(us);
        self.last_write_us = self.last_write_us.filter(|at| self.time_us < at + T_CMD_US);
    }
}
