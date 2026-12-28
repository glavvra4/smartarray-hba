//! The register values of the DDR2 controller for a module.
//!
//! The ILA copies a template from its data (`0x9fc1f31c`) and puts the parameters of the module into it (`0xbfc0ad6c`).
//! [`DmcConfig::from_spd`] does the same; a parameter that does not fit its field is an error here, not cut off.

use core::fmt;

use pm8011_pac::ddr::{MODE_138_LOAD, MODE_138_MASK, TERMINATION_148_MASK, TERMINATION_MASK, extension, word};
use pm8011_pac::spc::DdrClock;

use crate::spd::{DdrTimingPlan, SpdDdr2};

/// The offset of the first register of [`DmcConfig::extension`].
const EXTENSION: usize = 0x124;
/// The picoseconds in the 500 us of [`field::STARTUP`].
const STARTUP_PS: u32 = 500_000_000;
/// The Rtt field of the mode register for 150 ohms.
const RTT_150_OHM: u32 = 2;

/// The template, before the parameters of the module are in it.
#[rustfmt::skip]
const TEMPLATE: DmcConfig = DmcConfig {
    words: [
        0x0000_0001, 0x0101_0101, 0x0100_0101, 0x0100_0001, // 0x00
        0x0000_0001, 0x0000_0000, 0x0100_0100, 0x0001_0000, // 0x10
        0x0001_0100, 0x0001_0001, 0x0200_0000, 0x0202_0001, // 0x20
        0x0101_0102, 0x0501_0101, 0x0203_0002, 0x0302_0200, // 0x30
        0x0a0f_0402, 0x020f_0b0b, 0x0003_0600, 0x0200_0000, // 0x40
        0x4200_000c, 0x4200_4200, 0x1c1c_1c00, 0x1c1c_1c1c, // 0x50
        0x157f_1c1c, 0x2424_245f, 0x2424_2424, 0x0021_2424, // 0x60
        0x0000_a57b, 0x0003_0800, 0x0000_7c00, 0x0000_0000, // 0x70
        0x0612_0000, 0x001c_001c, 0x0000_001c, 0x0000_0000, // 0x80
        0x0000_00c8, 0x0000_36a6,                           // 0x90
    ],
    extension: [
        0x00c8_0017, 0x0100_0100, 0x0300_0001,              // 0x124
        0x0b03_0203, 0x0b03_0400, 0x0003_0202, 0x0000_0000, // 0x130
        0x0000_0000, 0x0000_0000, 0x0000_0000, 0x0050_0000, // 0x140
        0x0000_0002, 0x0000_0028, 0x0000_0000, 0x0000_0100, // 0x150
    ],
};

/// A field of a register.
#[derive(Debug, Clone, Copy)]
struct Field {
    offset: usize,
    shift: u32,
    width: u32,
}

impl Field {
    const fn new(offset: usize, shift: u32, width: u32) -> Self {
        Self { offset, shift, width }
    }

    /// Returns the low 7 bits of a byte, one of a row that has a byte for each lane.
    const fn lane(offset: usize) -> Self {
        Self::new(offset & !3, (offset as u32 & 3) * 8, 7)
    }
}

/// The fields that depend on the module. A name says what the ILA puts there.
mod field {
    use super::Field;

    /// Only half of the data lanes at a fast clock.
    pub(super) const FAST_HALF_WIDTH: Field = Field::new(0x00, 24, 1);
    /// Cleared: the ILA has an option for it that nothing sets.
    pub(super) const OPTION_000: Field = Field::new(0x00, 8, 1);
    /// Cleared: the ILA has an option for it that nothing sets.
    pub(super) const OPTION_008: Field = Field::new(0x08, 24, 1);
    pub(super) const EIGHT_BANKS: Field = Field::new(0x10, 16, 1);
    pub(super) const REGISTERED: Field = Field::new(0x1c, 8, 1);
    pub(super) const HALF_WIDTH: Field = Field::new(0x1c, 0, 1);
    /// A bit for each rank.
    pub(super) const RANKS: Field = Field::new(0x24, 16, 2);
    pub(super) const ECC: Field = Field::new(0x24, 24, 2);
    pub(super) const ONE_RANK_028: Field = Field::new(0x28, 24, 2);
    pub(super) const ONE_RANK_02C: Field = Field::new(0x2c, 0, 2);
    /// 16 less the number of rows.
    pub(super) const UNUSED_ROWS: Field = Field::new(0x30, 0, 3);
    pub(super) const CL: Field = Field::new(0x34, 24, 3);
    /// 12 less the number of columns.
    pub(super) const UNUSED_COLUMNS: Field = Field::new(0x38, 0, 3);
    pub(super) const TWR: Field = Field::new(0x3c, 24, 3);
    pub(super) const TRTP: Field = Field::new(0x3c, 16, 3);
    pub(super) const TRRD: Field = Field::new(0x3c, 8, 3);
    pub(super) const CL_040: Field = Field::new(0x40, 8, 3);
    pub(super) const TWTR: Field = Field::new(0x40, 0, 3);
    pub(super) const CL_045: Field = Field::new(0x44, 8, 4);
    pub(super) const CL_044: Field = Field::new(0x44, 0, 4);
    pub(super) const TRP: Field = Field::new(0x48, 16, 4);
    pub(super) const TDAL: Field = Field::new(0x48, 8, 4);
    pub(super) const TRC: Field = Field::new(0x50, 0, 5);
    pub(super) const TRFC: Field = Field::new(0x60, 24, 8);
    pub(super) const CLOCK_071: Field = Field::new(0x70, 8, 8);
    pub(super) const CLOCK_070: Field = Field::new(0x70, 0, 8);
    pub(super) const TRCD: Field = Field::new(0x74, 16, 8);
    pub(super) const TRAS: Field = Field::new(0x74, 8, 8);
    pub(super) const CLOCK_079: Field = Field::new(0x78, 8, 8);
    pub(super) const TREFI: Field = Field::new(0x80, 16, 14);
    pub(super) const TREFI_094: Field = Field::new(0x94, 0, 16);
    pub(super) const CLOCK_124: Field = Field::new(0x124, 0, 16);
    pub(super) const CL_133: Field = Field::new(0x130, 24, 4);
    pub(super) const CL_137: Field = Field::new(0x134, 24, 4);
    pub(super) const CLOCK_14E: Field = Field::new(0x14c, 16, 16);
    /// 500 us in clocks.
    pub(super) const STARTUP: Field = Field::new(0x154, 0, 24);
}

/// Why there are no register values for a module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DmcError {
    /// The ILA has no values for the CAS latency.
    CasLatency(u8),
    /// The controller has no more than 16 row and 12 column address bits.
    Geometry,
    /// A parameter does not fit its field.
    Range {
        /// The offset of the register.
        offset: usize,
        /// The parameter.
        value: u32,
    },
}

impl fmt::Display for DmcError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CasLatency(cl) => write!(f, "CAS latency {cl} is not supported"),
            Self::Geometry => write!(f, "too many address bits for the controller"),
            Self::Range { offset, value } => write!(f, "{value} does not fit the DMC register {offset:#05x}"),
        }
    }
}

impl core::error::Error for DmcError {}

/// The values of the parameter registers of the controller; the start bit is clear.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DmcConfig {
    words: [u32; 38],
    extension: [u32; 15],
}

impl DmcConfig {
    /// Encodes the parameters of a module.
    ///
    /// # Errors
    ///
    /// What the controller or the ILA does not support.
    pub fn from_spd(spd: &SpdDdr2, plan: &DdrTimingPlan) -> Result<Self, DmcError> {
        let mut config = TEMPLATE;
        config.words[word::START] &= !1;
        config.set_geometry(spd, plan.clock)?;
        config.set_termination(match plan.clock {
            DdrClock::Ddr2At400 | DdrClock::Ddr2At533 => RTT_150_OHM,
            DdrClock::Ddr2At667 | DdrClock::Ddr2At800 => 1 + 2 * u32::from(spd.termination_50_ohm),
        });
        config.set_timing(plan)?;
        config.set_latency(spd, plan)?;
        config.set_clock(plan.clock)?;
        Ok(config)
    }

    /// Returns the registers `0x00..0x98`.
    pub const fn words(&self) -> &[u32; 38] {
        &self.words
    }

    /// Returns the registers `0x124..0x160`.
    pub const fn extension(&self) -> &[u32; 15] {
        &self.extension
    }

    /// Returns what the register `0x138` holds while the words from [`word::AFTER_MODE_138`] on are loaded.
    pub const fn mode_138_during_load(&self) -> u32 {
        (self.extension[extension::MODE_138] & !MODE_138_MASK) | MODE_138_LOAD
    }

    /// Returns the values for the running controller: the ILA sets the termination to 150 ohms after the start.
    pub fn after_start(&self) -> Self {
        let mut config = self.clone();
        config.set_termination(RTT_150_OHM);
        config
    }

    fn set_geometry(&mut self, spd: &SpdDdr2, clock: DdrClock) -> Result<(), DmcError> {
        let half_width = spd.data_width < 64;
        let fast = matches!(clock, DdrClock::Ddr2At667 | DdrClock::Ddr2At800);
        self.set(field::FAST_HALF_WIDTH, u32::from(half_width && fast))?;
        self.set(field::OPTION_000, 0)?;
        self.set(field::OPTION_008, 0)?;
        self.set(field::EIGHT_BANKS, u32::from(spd.banks > 4))?;
        self.set(field::REGISTERED, u32::from(spd.registered))?;
        self.set(field::HALF_WIDTH, u32::from(half_width))?;
        self.set(field::ECC, if spd.ecc { 3 } else { 0 })?;
        if spd.ranks == 1 {
            self.set(field::RANKS, 1)?;
            self.set(field::ONE_RANK_028, 1)?;
            self.set(field::ONE_RANK_02C, 0)?;
        } else {
            self.set(field::RANKS, 3)?;
        }
        let unused = |most: u32, used: u8| most.checked_sub(u32::from(used)).ok_or(DmcError::Geometry);
        self.set(field::UNUSED_ROWS, unused(16, spd.rows)?)?;
        self.set(field::UNUSED_COLUMNS, unused(12, spd.columns)?)
    }

    /// Sets the Rtt field of the mode register in the two places it has.
    fn set_termination(&mut self, rtt: u32) {
        let termination = &mut self.words[word::TERMINATION];
        *termination = (*termination & !TERMINATION_MASK) | (rtt << 16);
        let repeated = &mut self.extension[extension::TERMINATION_148];
        *repeated = (*repeated & !TERMINATION_148_MASK) | ((rtt & 1) << 2) | ((rtt & 2) << 5);
    }

    fn set_timing(&mut self, plan: &DdrTimingPlan) -> Result<(), DmcError> {
        let fields = [
            (field::TWR, plan.twr),
            (field::TRTP, plan.trtp),
            (field::TRRD, plan.trrd),
            (field::TWTR, plan.twtr),
            (field::TRP, plan.trp),
            (field::TDAL, plan.tdal),
            (field::TRC, plan.trc),
            (field::TRFC, plan.trfc),
            (field::TRCD, plan.trcd),
            (field::TRAS, plan.tras),
            (field::TREFI, plan.trefi),
            (field::TREFI_094, plan.trefi),
            (field::STARTUP, STARTUP_PS.div_ceil(plan.period_ps)),
        ];
        fields.into_iter().try_for_each(|(field, value)| self.set(field, value))
    }

    /// Sets the fields that follow from the CAS latency.
    fn set_latency(&mut self, spd: &SpdDdr2, plan: &DdrTimingPlan) -> Result<(), DmcError> {
        let cl = u32::from(plan.cl);
        let (cl_045, cl_044) = match cl {
            3 => (0x9, 0xa),
            4 => (0xa, 0xc),
            5 | 6 => (0xc, 0xe),
            _ => return Err(DmcError::CasLatency(plan.cl)),
        };
        self.set(field::CL, cl)?;
        self.set(field::CL_045, cl_045)?;
        self.set(field::CL_044, cl_044)?;

        // Where the ILA has no rule, the template stays.
        let at_800 = plan.clock == DdrClock::Ddr2At800;
        let cl_040 = match (at_800, cl) {
            (true, 6) => Some(cl - 2),
            (true, _) => Some(cl - 1),
            (false, 6) => None,
            (false, _) => Some(cl),
        };
        let cl_133 = match (at_800, cl) {
            (true, 6) => 0x9,
            (true, _) => 0xa,
            (false, 6) => 0x9 + u32::from(spd.registered),
            (false, _) => 0xb,
        };
        let cl_137 = match (at_800, cl) {
            (true, 6) => Some(0x9),
            (true, 5) => Some(0xa),
            (true, _) | (false, 6) => None,
            (false, _) => Some(0xb),
        };
        self.set(field::CL_133, cl_133)?;
        for (field, value) in [(field::CL_040, cl_040), (field::CL_137, cl_137)] {
            if let Some(value) = value {
                self.set(field, value)?;
            }
        }
        Ok(())
    }

    /// Sets the delays that depend on the clock alone; the template has those of the two slow clocks.
    fn set_clock(&mut self, clock: DdrClock) -> Result<(), DmcError> {
        let (lane_059, lane_065, clock_071, clock_079) = match clock {
            DdrClock::Ddr2At400 | DdrClock::Ddr2At533 => return Ok(()),
            DdrClock::Ddr2At667 => (0x1b, 0x15, 0x63, 0x4a),
            DdrClock::Ddr2At800 => (0x18, 0x10, 0x53, 0x3e),
        };
        for lane in 0..9 {
            self.set(Field::lane(0x59 + lane), lane_059)?;
            self.set(Field::lane(0x65 + lane), lane_065)?;
        }
        self.set(field::CLOCK_071, clock_071)?;
        self.set(field::CLOCK_070, 0x4b)?;
        self.set(field::CLOCK_079, clock_079)?;
        self.set(field::CLOCK_124, 0x27)?;
        self.set(field::CLOCK_14E, 0x86)
    }

    /// Puts a value into a field.
    fn set(&mut self, field: Field, value: u32) -> Result<(), DmcError> {
        let Field { offset, shift, width } = field;
        let mask = (1 << width) - 1;
        if value > mask {
            return Err(DmcError::Range { offset, value });
        }
        let register = match offset.checked_sub(EXTENSION) {
            Some(offset) => &mut self.extension[offset / 4],
            None => &mut self.words[offset / 4],
        };
        *register = (*register & !(mask << shift)) | (value << shift);
        Ok(())
    }
}

/// Returns the size in MiB of the module that loaded registers `0x00..0x98` describe: the reverse of
/// [`DmcConfig::from_spd`], for a program that starts after the DDR2 was set up.
pub const fn size_mib(words: &[u32; 38]) -> u32 {
    const fn get(words: &[u32; 38], field: Field) -> u32 {
        (words[field.offset / 4] >> field.shift) & ((1 << field.width) - 1)
    }

    let rows = 16 - get(words, field::UNUSED_ROWS);
    let columns = 12 - get(words, field::UNUSED_COLUMNS);
    let bank_bits = 2 + get(words, field::EIGHT_BANKS);
    let byte_bits = 3 - get(words, field::HALF_WIDTH);
    let rank_mib = ((1_u64 << (rows + columns + bank_bits + byte_bits)) >> 20) as u32;
    if get(words, field::RANKS) == 3 { 2 * rank_mib } else { rank_mib }
}

#[cfg(test)]
mod tests {
    use super::{DmcConfig, DmcError, size_mib};
    use crate::spd::{CasLatency, DdrTimingPlan, SpdDdr2};

    /// A module of one rank, 14 rows, 10 columns, 4 banks, 64 bits and ECC that runs only at the given latency.
    fn module(clocks: u8, min_period_ps: u32) -> SpdDdr2 {
        SpdDdr2 {
            rows: 14,
            columns: 10,
            banks: 4,
            ranks: 1,
            data_width: 64,
            ecc: true,
            registered: false,
            termination_50_ohm: false,
            rank_mib: 512,
            cas_latencies: [Some(CasLatency { clocks, min_period_ps }), None, None],
            trp: 15_000,
            trrd: 7_500,
            trcd: 15_000,
            tras: 45_000,
            trc: 60_000,
            trfc: 105_000,
            twr: 15_000,
            twtr: 7_500,
            trtp: 7_500,
            trefi: 7_800_000,
        }
    }

    fn config(spd: &SpdDdr2) -> Result<DmcConfig, DmcError> {
        DmcConfig::from_spd(spd, &DdrTimingPlan::new(spd).unwrap())
    }

    /// Returns the registers at some offsets.
    fn registers<const N: usize>(config: &DmcConfig, offsets: [usize; N]) -> [u32; N] {
        offsets.map(|offset| match offset {
            0x124.. => config.extension()[(offset - 0x124) / 4],
            _ => config.words()[offset / 4],
        })
    }

    /// The registers with the timing, and their values for CL 3 at 400, CL 4 at 533, CL 5 at 667 and CL 6 at 800.
    #[rustfmt::skip]
    const TIMING: [(usize, [u32; 4]); 23] = [
        (0x034, [0x0301_0101, 0x0401_0101, 0x0501_0101, 0x0601_0101]),
        (0x03c, [0x0302_0200, 0x0402_0200, 0x0503_0300, 0x0603_0300]),
        (0x040, [0x0a0f_0302, 0x0a0f_0402, 0x0a0f_0503, 0x0a0f_0403]),
        (0x044, [0x020f_090a, 0x020f_0a0c, 0x020f_0c0e, 0x020f_0c0e]),
        (0x048, [0x0003_0600, 0x0004_0800, 0x0005_0a00, 0x0006_0c00]),
        (0x050, [0x4200_000c, 0x4200_0010, 0x4200_0014, 0x4200_0018]),
        (0x058, [0x1c1c_1c00, 0x1c1c_1c00, 0x1b1b_1b00, 0x1818_1800]),
        (0x05c, [0x1c1c_1c1c, 0x1c1c_1c1c, 0x1b1b_1b1b, 0x1818_1818]),
        (0x060, [0x157f_1c1c, 0x1c7f_1c1c, 0x237f_1b1b, 0x2a7f_1818]),
        (0x064, [0x2424_245f, 0x2424_245f, 0x1515_155f, 0x1010_105f]),
        (0x068, [0x2424_2424, 0x2424_2424, 0x1515_1515, 0x1010_1010]),
        (0x06c, [0x0021_2424, 0x0021_2424, 0x0021_1515, 0x0021_1010]),
        (0x070, [0x0000_a57b, 0x0000_a57b, 0x0000_634b, 0x0000_534b]),
        (0x074, [0x0003_0900, 0x0004_0c00, 0x0005_0f00, 0x0006_1200]),
        (0x078, [0x0000_7c00, 0x0000_7c00, 0x0000_4a00, 0x0000_3e00]),
        (0x080, [0x0618_0000, 0x0820_0000, 0x0a28_0000, 0x0c30_0000]),
        (0x094, [0x0000_0618, 0x0000_0820, 0x0000_0a28, 0x0000_0c30]),
        (0x124, [0x00c8_0017, 0x00c8_0017, 0x00c8_0027, 0x00c8_0027]),
        (0x130, [0x0b03_0203, 0x0b03_0203, 0x0b03_0203, 0x0903_0203]),
        (0x134, [0x0b03_0400, 0x0b03_0400, 0x0b03_0400, 0x0903_0400]),
        (0x148, [0x0000_0040, 0x0000_0040, 0x0000_0004, 0x0000_0004]),
        (0x14c, [0x0050_0000, 0x0050_0000, 0x0086_0000, 0x0086_0000]),
        (0x154, [0x0001_86a0, 0x0002_08d6, 0x0002_8b0b, 0x0003_0d40]),
    ];

    #[test]
    fn every_clock_has_its_timing() {
        for (speed, (cl, period)) in [(3, 5000), (4, 3750), (5, 3000), (6, 2500)].into_iter().enumerate() {
            let config = config(&module(cl, period)).unwrap();
            for (offset, values) in TIMING {
                assert_eq!(registers(&config, [offset]), [values[speed]], "{offset:#x} at {period} ps");
            }
        }
    }

    /// The registers with the geometry.
    const GEOMETRY: [usize; 9] = [0x00, 0x10, 0x1c, 0x24, 0x28, 0x2c, 0x30, 0x38, 0x148];

    #[test]
    fn one_rank_of_64_bits_with_ecc_is_encoded() {
        let config = config(&module(6, 2500)).unwrap();
        #[rustfmt::skip]
        let expected = [
            0x0000_0001, 0x0000_0001, 0x0001_0000, 0x0301_0001, 0x0100_0000, 0x0201_0000, 0x0101_0102, 0x0203_0002,
            0x0000_0004,
        ];
        assert_eq!(registers(&config, GEOMETRY), expected);
    }

    #[test]
    fn two_registered_ranks_of_32_bits_with_8_banks_are_encoded() {
        let spd = SpdDdr2 {
            rows: 13,
            columns: 11,
            banks: 8,
            ranks: 2,
            data_width: 32,
            ecc: false,
            registered: true,
            termination_50_ohm: true,
            ..module(6, 2500)
        };
        #[rustfmt::skip]
        let expected = [
            0x0100_0001, 0x0001_0001, 0x0001_0101, 0x0003_0001, 0x0200_0000, 0x0203_0001, 0x0101_0103, 0x0203_0001,
            0x0000_0044,
        ];
        assert_eq!(registers(&config(&spd).unwrap(), GEOMETRY), expected);
        assert_eq!(size_mib(config(&spd).unwrap().words()), 1024);
    }

    #[test]
    fn the_registers_tell_the_size_of_one_rank_of_64_bits() {
        assert_eq!(size_mib(config(&module(6, 2500)).unwrap().words()), 512);
    }

    #[test]
    fn a_registered_module_has_its_own_value_for_cl_6_at_667() {
        let unbuffered = module(6, 3000);
        let registered = SpdDdr2 { registered: true, ..unbuffered };
        assert_eq!(registers(&config(&unbuffered).unwrap(), [0x40, 0x130]), [0x0a0f_0403, 0x0903_0203]);
        assert_eq!(registers(&config(&registered).unwrap(), [0x40, 0x130]), [0x0a0f_0403, 0x0a03_0203]);
    }

    #[test]
    fn the_load_keeps_the_controller_stopped() {
        let config = config(&module(6, 2500)).unwrap();
        assert_eq!(registers(&config, [0x20]), [0x0001_0100]);
        assert_eq!((config.mode_138_during_load(), registers(&config, [0x138])), (0x0007_0202, [0x0003_0202]));
    }

    #[test]
    fn the_running_controller_has_150_ohms() {
        let config = config(&module(6, 2500)).unwrap();
        assert_eq!(registers(&config.after_start(), [0x2c, 0x148]), [0x0202_0000, 0x0000_0040]);
    }

    #[test]
    fn what_does_not_fit_is_refused() {
        assert_eq!(config(&module(7, 2500)), Err(DmcError::CasLatency(7)));
        let wide = SpdDdr2 { columns: 13, ..module(6, 2500) };
        assert_eq!(config(&wide), Err(DmcError::Geometry));
        // 62.5 us are 25000 clocks, and the field has 14 bits.
        let slow = SpdDdr2 { trefi: 62_500_000, ..module(6, 2500) };
        assert_eq!(config(&slow), Err(DmcError::Range { offset: 0x80, value: 25_000 }));
    }
}
