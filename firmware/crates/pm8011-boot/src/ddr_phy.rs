//! The register values of the DDR2 PHY for a module.
//!
//! The ILA has no formula for them: it chooses one of nine tables by the clock, the register and the ranks of the
//! module (`0xbfc0b4c0`) and changes one field for a fast module without a register (`0xbfc0b64c`).

use pm8011_pac::ddr::PHY_PARAMETERS;
use pm8011_pac::spc::DdrClock;

use crate::spd::{DdrTimingPlan, SpdDdr2};

/// The place of the register `0x2c` in [`DdrPhyConfig::parameters`].
const PARAMETER_02C: usize = 8;

/// The values of the parameter registers of the PHY.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DdrPhyConfig {
    /// The parameters: `0x00..0x0c`, `0x14..0x1c`, `0x20..0x3c` and `0xa0..0xb4`.
    pub parameters: [u32; PHY_PARAMETERS],
    /// The first and the second set of delays: 8 data lanes and the ECC lane, from `0xb4` and from `0xd8`.
    pub lane_delays: [[u32; 9]; 2],
}

impl DdrPhyConfig {
    /// Returns the values for a module at the clock of the plan.
    pub fn from_spd(spd: &SpdDdr2, plan: &DdrTimingPlan) -> Self {
        let mut config = match (plan.clock, spd.registered, spd.ranks > 1) {
            (DdrClock::Ddr2At667, false, false) => tables::UNBUFFERED_667_ONE_RANK,
            (_, false, _) => tables::UNBUFFERED,
            (DdrClock::Ddr2At400, true, _) => tables::REGISTERED_400,
            (DdrClock::Ddr2At533, true, false) => tables::REGISTERED_533_ONE_RANK,
            (DdrClock::Ddr2At533, true, true) => tables::REGISTERED_533_TWO_RANKS,
            (DdrClock::Ddr2At667, true, false) => tables::REGISTERED_667_ONE_RANK,
            (DdrClock::Ddr2At667, true, true) => tables::REGISTERED_667_TWO_RANKS,
            (DdrClock::Ddr2At800, true, false) => tables::REGISTERED_800_ONE_RANK,
            (DdrClock::Ddr2At800, true, true) => tables::REGISTERED_800_TWO_RANKS,
        };
        if plan.clock == DdrClock::Ddr2At800 && !spd.registered {
            // Bits 5:3 become 3.
            let parameter = &mut config.parameters[PARAMETER_02C];
            *parameter = (*parameter & !0x38) | 0x18;
        }
        config
    }
}

/// The tables of the ILA, behind the pointers at `0x9fc1f430`.
#[rustfmt::skip]
mod tables {
    use super::DdrPhyConfig;

    /// The delays of a lane that the ILA leaves in the middle.
    const EVEN: [[u32; 9]; 2] = [[0x808; 9], [0; 9]];
    /// The delays of the registered modules at 800.
    const DELAYS_800: [[u32; 9]; 2] = [
        [0x0300, 0x3e3e, 0x0301, 0x0503, 0x003d, 0x0000, 0x003c, 0x003c, 0x003f],
        [0x3e02, 0x3d00, 0x3e03, 0x3e02, 0x3d01, 0x3d02, 0x3b01, 0x3f02, 0x3d02],
    ];

    pub(super) const UNBUFFERED: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8042, 0x064b, 0x01f0, 0x0618, 0x0000, 0x2011, 0x4447, 0x0000, 0x0482,
            0x0000, 0x9336, 0x0000, 0x3f3f, 0x3f3f, 0x3f3f, 0x0000, 0x0000,
        ],
        lane_delays: EVEN,
    };
    pub(super) const UNBUFFERED_667_ONE_RANK: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8043, 0x0eca, 0x01f0, 0x0618, 0x0000, 0x2011, 0x7770, 0x0000, 0x2492,
            0x0002, 0x531b, 0x140f, 0x0605, 0x0605, 0x0605, 0x0000, 0x0000,
        ],
        lane_delays: [
            [0x0305, 0x0305, 0x0305, 0x0305, 0x0305, 0x0305, 0x0306, 0x0305, 0x0104],
            [0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0002, 0x0000, 0x0002, 0x0002],
        ],
    };
    pub(super) const REGISTERED_400: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8042, 0x064a, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x0482,
            0x0000, 0x9336, 0x0000, 0x060d, 0x060d, 0x060d, 0x0000, 0x0000,
        ],
        lane_delays: EVEN,
    };
    pub(super) const REGISTERED_533_ONE_RANK: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8042, 0x064b, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x0492,
            0x0002, 0x6b25, 0x0005, 0x190b, 0x190b, 0x190b, 0x0a05, 0x0a05,
        ],
        lane_delays: [[0x601; 9], [0; 9]],
    };
    pub(super) const REGISTERED_533_TWO_RANKS: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8042, 0x064a, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x0482,
            0x0000, 0x6b25, 0x0005, 0x060d, 0x060d, 0x060d, 0x0000, 0x0000,
        ],
        lane_delays: EVEN,
    };
    pub(super) const REGISTERED_667_ONE_RANK: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8043, 0x064b, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x2492,
            0x0002, 0x531b, 0x3b10, 0x190b, 0x190b, 0x190b, 0x0a05, 0x0a05,
        ],
        lane_delays: [[0x0600, 0x063d, 0x0600, 0x0603, 0x063d, 0x063d, 0x063d, 0x063a, 0x063d], [0; 9]],
    };
    pub(super) const REGISTERED_667_TWO_RANKS: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8043, 0x064a, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x2482,
            0x0000, 0x531b, 0x3b09, 0x060d, 0x060d, 0x060d, 0x0000, 0x0000,
        ],
        lane_delays: [
            [0x0606, 0x0606, 0x0205, 0x0106, 0x0106, 0x0005, 0x0007, 0x0006, 0x0004],
            [0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0001, 0x0002, 0x0000],
        ],
    };
    pub(super) const REGISTERED_800_ONE_RANK: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8003, 0x064b, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x048a,
            0x0001, 0x4314, 0x0000, 0x190b, 0x190b, 0x190b, 0x0a05, 0x0a05,
        ],
        lane_delays: DELAYS_800,
    };
    pub(super) const REGISTERED_800_TWO_RANKS: DdrPhyConfig = DdrPhyConfig {
        parameters: [
            0x8003, 0x064b, 0x01f0, 0x0618, 0x0000, 0x2011, 0x0007, 0x0000, 0x048a,
            0x0001, 0x4314, 0x000b, 0x190b, 0x190b, 0x190b, 0x0000, 0x0a05,
        ],
        lane_delays: DELAYS_800,
    };
}

#[cfg(test)]
mod tests {
    use super::DdrPhyConfig;
    use crate::spd::{CasLatency, DdrTimingPlan, SpdDdr2};

    fn config(period: u32, registered: bool, ranks: u8) -> DdrPhyConfig {
        let spd = SpdDdr2 {
            rows: 14,
            columns: 10,
            banks: 4,
            ranks,
            data_width: 64,
            ecc: true,
            registered,
            termination_50_ohm: false,
            rank_mib: 512,
            cas_latencies: [Some(CasLatency { clocks: 5, min_period_ps: period }), None, None],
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
        DdrPhyConfig::from_spd(&spd, &DdrTimingPlan::new(&spd).unwrap())
    }

    /// The period, whether there is a register, and the ranks.
    type Module = (u32, bool, u8);

    /// The modules, their registers 0x00, 0x04, 0x2c, 0x38 and 0xa0, and their delays of lane 1.
    #[rustfmt::skip]
    const CASES: [(Module, [u32; 5], [u32; 2]); 16] = [
        ((5000, false, 1), [0x8042, 0x064b, 0x0482, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((5000, false, 2), [0x8042, 0x064b, 0x0482, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((5000, true, 1), [0x8042, 0x064a, 0x0482, 0x0000, 0x060d], [0x0808, 0x0000]),
        ((5000, true, 2), [0x8042, 0x064a, 0x0482, 0x0000, 0x060d], [0x0808, 0x0000]),
        ((3750, false, 1), [0x8042, 0x064b, 0x0482, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((3750, false, 2), [0x8042, 0x064b, 0x0482, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((3750, true, 1), [0x8042, 0x064b, 0x0492, 0x0005, 0x190b], [0x0601, 0x0000]),
        ((3750, true, 2), [0x8042, 0x064a, 0x0482, 0x0005, 0x060d], [0x0808, 0x0000]),
        ((3000, false, 1), [0x8043, 0x0eca, 0x2492, 0x140f, 0x0605], [0x0305, 0x0002]),
        ((3000, false, 2), [0x8042, 0x064b, 0x0482, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((3000, true, 1), [0x8043, 0x064b, 0x2492, 0x3b10, 0x190b], [0x063d, 0x0000]),
        ((3000, true, 2), [0x8043, 0x064a, 0x2482, 0x3b09, 0x060d], [0x0606, 0x0001]),
        ((2500, false, 1), [0x8042, 0x064b, 0x049a, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((2500, false, 2), [0x8042, 0x064b, 0x049a, 0x0000, 0x3f3f], [0x0808, 0x0000]),
        ((2500, true, 1), [0x8003, 0x064b, 0x048a, 0x0000, 0x190b], [0x3e3e, 0x3d00]),
        ((2500, true, 2), [0x8003, 0x064b, 0x048a, 0x000b, 0x190b], [0x3e3e, 0x3d00]),
    ];

    #[test]
    fn the_clock_the_register_and_the_ranks_choose_the_table() {
        for ((period, registered, ranks), parameters, delays) in CASES {
            let config = config(period, registered, ranks);
            let name = (period, registered, ranks);
            assert_eq!([0, 1, 8, 11, 12].map(|index| config.parameters[index]), parameters, "{name:?}");
            assert_eq!(config.lane_delays.map(|set| set[1]), delays, "{name:?}");
        }
    }

    #[test]
    fn a_delay_register_has_two_6_bit_values() {
        for ((period, registered, ranks), ..) in CASES {
            for delay in config(period, registered, ranks).lane_delays.as_flattened() {
                assert_eq!(delay & !0x3f3f, 0, "{delay:#06x} at {period} ps");
            }
        }
    }
}
