//! The SPD of a DDR2 module and the timing the controller needs for it.
//!
//! The format is that of JEDEC Standard 21-C, 4.1.2.10 (SPD for DDR2 SDRAM). [`SpdDdr2::parse`] accepts only a valid
//! SPD, and [`DdrTimingPlan::new`] only a module that one of the four clocks of the chip fits.

use core::fmt;

use pm8011_pac::spc::DdrClock;

use crate::checksum::sum8;

/// The size of the part of an SPD that the standard defines and the checksum covers.
pub const SPD_SIZE: usize = 64;

/// The memory type of DDR2 SDRAM.
const TYPE_DDR2: u8 = 8;
/// The bit of byte 11, the configuration, that stands for data ECC.
const CONFIGURATION_ECC: u8 = 0x02;
/// The module types of byte 20 that have a register: RDIMM and Mini-RDIMM.
const MODULE_REGISTERED: u8 = 0x11;
/// The bit of byte 22, the device attributes, that stands for the 50 ohm termination.
const ATTRIBUTE_50_OHM: u8 = 0x02;

/// Why an SPD is refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpdError {
    /// Byte 63 is not the sum of the others.
    Checksum {
        /// The sum of bytes 0 to 62.
        calculated: u8,
        /// Byte 63.
        stored: u8,
    },
    /// The module is not DDR2; the value is byte 2.
    MemoryType(u8),
    /// The numbers of rows, columns, banks or the width are out of the standard.
    Geometry,
    /// The density of a rank does not follow from its geometry.
    Density,
    /// A time or the set of CAS latencies is missing or reserved.
    Timing,
    /// No clock of the chip is slow enough for the module at a CAS latency it supports.
    NoClock,
}

impl fmt::Display for SpdError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Checksum { calculated, stored } => {
                write!(f, "bad SPD checksum: calculated {calculated:#04x}, stored {stored:#04x}")
            }
            Self::MemoryType(value) => write!(f, "memory type {value:#04x} is not DDR2"),
            Self::Geometry => write!(f, "unsupported module geometry"),
            Self::Density => write!(f, "the rank density does not match the geometry"),
            Self::Timing => write!(f, "missing or reserved timing"),
            Self::NoClock => write!(f, "no DDR2 clock fits the module"),
        }
    }
}

impl core::error::Error for SpdError {}

/// A CAS latency and the shortest clock period the module allows with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CasLatency {
    /// The latency in clocks.
    pub clocks: u8,
    /// The shortest period in picoseconds.
    pub min_period_ps: u32,
}

/// The parameters of a DDR2 module. All times are in picoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpdDdr2 {
    /// The number of row address bits.
    pub rows: u8,
    /// The number of column address bits.
    pub columns: u8,
    /// The number of banks of a device.
    pub banks: u8,
    /// The number of ranks.
    pub ranks: u8,
    /// The width of the data without ECC, in bits.
    pub data_width: u8,
    /// Whether the module has the ECC lane and says that it is for ECC.
    pub ecc: bool,
    /// Whether a register drives the addresses and commands.
    pub registered: bool,
    /// Whether the devices have the termination of 50 ohms.
    pub termination_50_ohm: bool,
    /// The size of a rank without ECC, in MiB.
    pub rank_mib: u32,
    /// The highest CAS latency and up to two shorter ones.
    pub cas_latencies: [Option<CasLatency>; 3],
    /// Precharge to activate.
    pub trp: u32,
    /// Activate to activate of another bank.
    pub trrd: u32,
    /// Activate to read or write.
    pub trcd: u32,
    /// Activate to precharge.
    pub tras: u32,
    /// Activate to activate of the same bank.
    pub trc: u32,
    /// Refresh to activate or refresh.
    pub trfc: u32,
    /// The write recovery.
    pub twr: u32,
    /// Write to read.
    pub twtr: u32,
    /// Read to precharge.
    pub trtp: u32,
    /// The average interval between refreshes.
    pub trefi: u32,
}

impl SpdDdr2 {
    /// Parses the first 64 bytes of an SPD.
    ///
    /// # Errors
    ///
    /// The first rule the SPD breaks; [`SpdError::NoClock`] is not among them.
    pub fn parse(spd: &[u8; SPD_SIZE]) -> Result<Self, SpdError> {
        let (calculated, stored) = (sum8(&spd[..SPD_SIZE - 1]), spd[SPD_SIZE - 1]);
        if calculated != stored {
            return Err(SpdError::Checksum { calculated, stored });
        }
        if spd[2] != TYPE_DDR2 {
            return Err(SpdError::MemoryType(spd[2]));
        }
        let (rows, columns, banks, ranks) = (spd[3], spd[4], spd[17], (spd[5] & 0x7) + 1);
        let (data_width, ecc_lane) = match spd[6] {
            32 => (32, false),
            40 => (32, true),
            64 => (64, false),
            72 => (64, true),
            _ => return Err(SpdError::Geometry),
        };
        if !(12..=16).contains(&rows) || !(8..=13).contains(&columns) || !matches!(banks, 4 | 8) {
            return Err(SpdError::Geometry);
        }
        // At most 2^29 * 8 * 8 bytes; in MiB it fits 32 bits.
        let rank_bytes = (1_u64 << (rows + columns)) * u64::from(banks) * u64::from(data_width / 8);
        let rank_mib = u32::try_from(rank_bytes >> 20).map_err(|_| SpdError::Geometry)?;
        if density_mib(spd[31]) != Some(rank_mib) {
            return Err(SpdError::Density);
        }
        let extension = spd[40];
        let trfc_ns = (u32::from(extension & 1) << 8) + u32::from(spd[42]);
        Ok(Self {
            rows,
            columns,
            banks,
            ranks,
            data_width,
            ecc: ecc_lane && spd[11] & CONFIGURATION_ECC != 0,
            registered: spd[20] & MODULE_REGISTERED != 0,
            termination_50_ohm: spd[22] & ATTRIBUTE_50_OHM != 0,
            rank_mib,
            cas_latencies: cas_latencies(spd)?,
            trp: quarters(spd[27])?,
            trrd: quarters(spd[28])?,
            trcd: quarters(spd[29])?,
            tras: nonzero(u32::from(spd[30]) * 1000)?,
            trc: nonzero(u32::from(spd[41]) * 1000)? + fraction(extension >> 4)?,
            trfc: nonzero(trfc_ns * 1000)? + fraction(extension >> 1)?,
            twr: quarters(spd[36])?,
            twtr: quarters(spd[37])?,
            trtp: quarters(spd[38])?,
            trefi: refresh_interval(spd[12])?,
        })
    }

    /// Returns the size of the module without ECC, in MiB.
    pub const fn size_mib(&self) -> u32 {
        self.rank_mib * self.ranks as u32
    }
}

/// The timing of a module at the fastest clock that fits it, in clocks unless the name says otherwise.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DdrTimingPlan {
    /// The clock.
    pub clock: DdrClock,
    /// The period of the clock in picoseconds.
    pub period_ps: u32,
    /// The CAS latency.
    pub cl: u8,
    /// Precharge to activate.
    pub trp: u32,
    /// Activate to activate of another bank.
    pub trrd: u32,
    /// Activate to read or write.
    pub trcd: u32,
    /// Activate to precharge.
    pub tras: u32,
    /// Activate to activate of the same bank.
    pub trc: u32,
    /// Refresh to activate or refresh.
    pub trfc: u32,
    /// The write recovery.
    pub twr: u32,
    /// The last written data to activate, with the precharge in between.
    pub tdal: u32,
    /// Write to read.
    pub twtr: u32,
    /// Read to precharge.
    pub trtp: u32,
    /// The average interval between refreshes, rounded down.
    pub trefi: u32,
}

/// The clocks of the chip with their periods in picoseconds, the fastest first.
const CLOCKS: [(DdrClock, u32); 4] = [
    (DdrClock::Ddr2At800, 2500),
    (DdrClock::Ddr2At667, 3000),
    (DdrClock::Ddr2At533, 3750),
    (DdrClock::Ddr2At400, 5000),
];

impl DdrTimingPlan {
    /// Returns the timing at the fastest clock the module allows, with the lowest CAS latency for it.
    ///
    /// # Errors
    ///
    /// [`SpdError::NoClock`] when even the slowest clock is too fast.
    pub fn new(spd: &SpdDdr2) -> Result<Self, SpdError> {
        let latency = |period: u32| {
            let latencies = spd.cas_latencies.iter().flatten();
            latencies.filter(|latency| latency.min_period_ps <= period).map(|latency| latency.clocks).min()
        };
        let fitting = CLOCKS.iter().find_map(|(clock, period)| Some((*clock, *period, latency(*period)?)));
        let (clock, period_ps, cl) = fitting.ok_or(SpdError::NoClock)?;
        let clocks = |time: u32| time.div_ceil(period_ps);
        // DDR2 needs at least two clocks for tRRD, tWTR and tRTP at any rate.
        Ok(Self {
            clock,
            period_ps,
            cl,
            trp: clocks(spd.trp),
            trrd: clocks(spd.trrd).max(2),
            trcd: clocks(spd.trcd),
            tras: clocks(spd.tras),
            trc: clocks(spd.trc),
            trfc: clocks(spd.trfc),
            twr: clocks(spd.twr),
            tdal: clocks(spd.trp + spd.twr),
            twtr: clocks(spd.twtr).max(2),
            trtp: clocks(spd.trtp).max(2),
            trefi: spd.trefi / period_ps,
        })
    }
}

/// Decodes byte 31, the density of a rank: one bit, 1 GiB at bit 0 up to 16 GiB at bit 4, then 128 MiB at bit 5.
fn density_mib(byte: u8) -> Option<u32> {
    byte.is_power_of_two().then(|| 128 << byte.rotate_left(3).trailing_zeros())
}

/// Decodes byte 18 and the periods at the highest latency and the two below it.
fn cas_latencies(spd: &[u8; SPD_SIZE]) -> Result<[Option<CasLatency>; 3], SpdError> {
    // Bits 2 to 7 stand for the latencies 2 to 7.
    let supported = spd[18] & 0xfc;
    let highest = supported.checked_ilog2().ok_or(SpdError::Timing)?;
    let mut latencies = [None; 3];
    for (below, (entry, period)) in (0..).zip(latencies.iter_mut().zip([spd[9], spd[23], spd[25]])) {
        let clocks = highest.saturating_sub(below);
        if supported & (1 << clocks) != 0 {
            let clocks = u8::try_from(clocks).map_err(|_| SpdError::Timing)?;
            *entry = Some(CasLatency { clocks, min_period_ps: clock_period(period)? });
        }
    }
    Ok(latencies)
}

/// Decodes a clock period: nanoseconds above tenths, with codes for the usual fractions.
fn clock_period(byte: u8) -> Result<u32, SpdError> {
    let fraction = match byte & 0xf {
        tenths @ 0..=9 => u32::from(tenths) * 100,
        0xa => 250,
        0xb => 330,
        0xc => 660,
        0xd => 750,
        _ => return Err(SpdError::Timing),
    };
    nonzero(u32::from(byte >> 4) * 1000 + fraction)
}

/// Decodes a time in quarters of a nanosecond.
fn quarters(byte: u8) -> Result<u32, SpdError> {
    nonzero(u32::from(byte) * 250)
}

/// Decodes a 3-bit field of byte 40, the fraction of a nanosecond.
fn fraction(field: u8) -> Result<u32, SpdError> {
    match field & 0x7 {
        0 => Ok(0),
        1 => Ok(250),
        2 => Ok(330),
        3 => Ok(500),
        4 => Ok(660),
        5 => Ok(750),
        _ => Err(SpdError::Timing),
    }
}

/// Decodes byte 12, the refresh interval; bit 7 is the self-refresh flag.
fn refresh_interval(byte: u8) -> Result<u32, SpdError> {
    match byte & 0x7f {
        0 => Ok(15_625_000),
        1 => Ok(3_900_000),
        2 => Ok(7_800_000),
        3 => Ok(31_300_000),
        4 => Ok(62_500_000),
        5 => Ok(125_000_000),
        _ => Err(SpdError::Timing),
    }
}

/// Refuses a time of zero: the module does not state it.
fn nonzero(time: u32) -> Result<u32, SpdError> {
    if time == 0 { Err(SpdError::Timing) } else { Ok(time) }
}

#[cfg(test)]
mod tests {
    use super::{CasLatency, DdrClock, DdrTimingPlan, SPD_SIZE, SpdDdr2, SpdError};

    /// Bytes of a 512 MiB DDR2-800 module with ECC: one rank, 14 rows, 10 columns, 4 banks, CL 4 to 6.
    const MODULE: [(usize, u8); 26] = [
        (0, 0x80),
        (1, 0x08),
        (2, 0x08),
        (3, 14),
        (4, 10),
        (5, 0x60),
        (6, 72),
        (9, 0x25),
        (11, 0x02),
        (12, 0x82),
        (17, 4),
        (18, 0x70),
        (23, 0x30),
        (25, 0x3d),
        (27, 0x3c),
        (28, 0x1e),
        (29, 0x3c),
        (30, 45),
        (31, 0x80),
        (36, 0x3c),
        (37, 0x1e),
        (38, 0x1e),
        (40, 0x00),
        (41, 60),
        (42, 105),
        (62, 0x12),
    ];
    /// The sum of the bytes of [`MODULE`].
    const MODULE_CHECKSUM: u8 = 0x4c;

    /// Returns the module with some bytes changed and the checksum corrected by as much.
    fn module(changes: &[(usize, u8)]) -> [u8; SPD_SIZE] {
        let mut spd = [0; SPD_SIZE];
        spd[SPD_SIZE - 1] = MODULE_CHECKSUM;
        for (index, byte) in MODULE {
            spd[index] = byte;
        }
        for (index, byte) in changes {
            spd[SPD_SIZE - 1] = spd[SPD_SIZE - 1].wrapping_sub(spd[*index]).wrapping_add(*byte);
            spd[*index] = *byte;
        }
        spd
    }

    #[test]
    fn a_module_is_decoded() {
        let spd = SpdDdr2::parse(&module(&[])).unwrap();
        let expected = SpdDdr2 {
            rows: 14,
            columns: 10,
            banks: 4,
            ranks: 1,
            data_width: 64,
            ecc: true,
            registered: false,
            termination_50_ohm: false,
            rank_mib: 512,
            cas_latencies: [
                Some(CasLatency { clocks: 6, min_period_ps: 2500 }),
                Some(CasLatency { clocks: 5, min_period_ps: 3000 }),
                Some(CasLatency { clocks: 4, min_period_ps: 3750 }),
            ],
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
        };
        assert_eq!(spd, expected);
    }

    #[test]
    fn the_size_counts_every_rank_and_no_ecc() {
        // Two ranks of 8 banks on a 40-bit module: 2^24 * 8 * 4 bytes each.
        let spd = SpdDdr2::parse(&module(&[(5, 0x61), (6, 40), (17, 8)])).unwrap();
        assert_eq!((spd.data_width, spd.ecc, spd.size_mib()), (32, true, 1024));
        // 2^25 * 8 * 8 bytes: the density code wraps around to bit 1.
        let spd = SpdDdr2::parse(&module(&[(3, 15), (17, 8), (31, 0x02)])).unwrap();
        assert_eq!(spd.size_mib(), 2048);
    }

    #[test]
    fn the_attributes_come_from_their_bytes() {
        let attributes = |change| {
            let spd = SpdDdr2::parse(&module(&[change])).unwrap();
            (spd.ecc, spd.registered, spd.termination_50_ohm)
        };
        assert_eq!(attributes((11, 0x00)), (false, false, false));
        // An RDIMM, a Mini-RDIMM and a UDIMM.
        assert_eq!(attributes((20, 0x01)), (true, true, false));
        assert_eq!(attributes((20, 0x10)), (true, true, false));
        assert_eq!(attributes((20, 0x02)), (true, false, false));
        assert_eq!(attributes((22, 0x02)), (true, false, true));
    }

    #[test]
    fn the_extension_byte_adds_to_trc_and_trfc() {
        // tRFC: 256 ns and 0.75 ns more; tRC: 0.33 ns more.
        let spd = SpdDdr2::parse(&module(&[(40, 0x2b)])).unwrap();
        assert_eq!((spd.trc, spd.trfc), (60_330, 361_750));
    }

    #[test]
    fn a_broken_rule_is_named() {
        let mut damaged = module(&[]);
        damaged[SPD_SIZE - 1] ^= 1;
        assert_eq!(SpdDdr2::parse(&damaged), Err(SpdError::Checksum { calculated: 0x4c, stored: 0x4d }));
        let cases = [
            ((2, 7), SpdError::MemoryType(7)),
            ((6, 80), SpdError::Geometry),
            ((3, 17), SpdError::Geometry),
            ((4, 7), SpdError::Geometry),
            ((17, 5), SpdError::Geometry),
            ((31, 0x40), SpdError::Density),
            ((31, 0x81), SpdError::Density),
            ((18, 0x03), SpdError::Timing),
            ((9, 0x2f), SpdError::Timing),
            ((27, 0), SpdError::Timing),
            ((40, 0x0c), SpdError::Timing),
            ((12, 0x86), SpdError::Timing),
        ];
        for (change, error) in cases {
            assert_eq!(SpdDdr2::parse(&module(&[change])), Err(error), "{change:?}");
        }
    }

    #[test]
    fn the_plan_rounds_the_times_up_and_the_refresh_down() {
        let plan = DdrTimingPlan::new(&SpdDdr2::parse(&module(&[(42, 104)])).unwrap()).unwrap();
        let expected = DdrTimingPlan {
            clock: DdrClock::Ddr2At800,
            period_ps: 2500,
            cl: 6,
            trp: 6,
            trrd: 3,
            trcd: 6,
            tras: 18,
            trc: 24,
            trfc: 42,
            twr: 6,
            tdal: 12,
            twtr: 3,
            trtp: 3,
            trefi: 3120,
        };
        assert_eq!(plan, expected);
    }

    #[test]
    fn the_plan_takes_the_fastest_clock_and_its_lowest_latency() {
        /// A module and the clock and latency it gets.
        struct Case {
            changes: &'static [(usize, u8)],
            clock: DdrClock,
            cl: u8,
        }

        let cases = [
            // CL 5 reaches 2.5 ns as well.
            Case { changes: &[(23, 0x25)], clock: DdrClock::Ddr2At800, cl: 5 },
            Case { changes: &[(9, 0x30)], clock: DdrClock::Ddr2At667, cl: 5 },
            // CL 5 is not supported, so its period does not count.
            Case { changes: &[(9, 0x3d), (18, 0x50)], clock: DdrClock::Ddr2At533, cl: 4 },
            Case { changes: &[(9, 0x50), (23, 0x50), (25, 0x50)], clock: DdrClock::Ddr2At400, cl: 4 },
        ];
        for Case { changes, clock, cl } in cases {
            let plan = DdrTimingPlan::new(&SpdDdr2::parse(&module(changes)).unwrap()).unwrap();
            assert_eq!((plan.clock, plan.cl), (clock, cl), "{changes:?}");
        }
        let slow = SpdDdr2::parse(&module(&[(9, 0x60), (18, 0x40)])).unwrap();
        assert_eq!(DdrTimingPlan::new(&slow), Err(SpdError::NoClock));
    }
}
