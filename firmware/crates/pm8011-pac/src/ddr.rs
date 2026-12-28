//! The DDR2 controller (DMC) and its PHY.
//!
//! Source: `re/registers/pm8011-memory-uart-boot.md`, 4.4 and 6, and the ILA from `0xbfc0838c` for the self-test. The
//! ILA loads the controller as an array of words, so the block has an array too; [`word`] names the registers that do
//! something. The timing fields are described where they are encoded, in `pm8011-boot`.

use crate::addr;
use crate::mmio::{ReadOnly, ReadWrite, gap};

/// The registers of the controller at [`crate::addr::DMC`].
#[repr(C)]
pub struct ControllerRegisters {
    /// The parameters the ILA loads; the indices of the known ones are in [`word`].
    pub words: [ReadWrite<u32>; 38],
    /// Written by the MBIC DMA code of the stock firmware; the meaning is not established.
    pub setup_098: ReadWrite<u32>,
    _gap09c: [u32; gap(0x9c, 0xa4)],
    /// Cleared before the built-in self-test.
    pub bist_0a4: ReadWrite<u32>,
    /// Cleared before the built-in self-test.
    pub bist_0a8: ReadWrite<u32>,
    _gap0ac: [u32; gap(0xac, 0xb4)],
    /// The address of an ECC error.
    pub ecc_address: ReadOnly<u32>,
    _gap0b8: [u32; gap(0xb8, 0x124)],
    /// The second array of parameters.
    pub extension: [ReadWrite<u32>; 15],
}

/// The indices of the known registers in [`ControllerRegisters::words`].
pub mod word {
    /// Offset `0x08`: the self-test, see [`super::BIST_ENABLE`] and [`super::BIST_START`].
    pub const BIST: usize = 0x08 / 4;
    /// Offset `0x18`: see [`super::DISABLE_018`].
    pub const SETUP_018: usize = 0x18 / 4;
    /// Offset `0x20`: starts the controller, see [`super::CONTROLLER_START`].
    pub const START: usize = 0x20 / 4;
    /// Offset `0x24`: the result of the self-test, see [`super::BIST_PASSED`].
    pub const BIST_RESULT: usize = 0x24 / 4;
    /// Offset `0x2c`: the termination of the modules, see [`super::TERMINATION_MASK`].
    pub const TERMINATION: usize = 0x2c / 4;
    /// Offset `0x40`: the first word that is loaded after [`super::MODE_138_LOAD`] was written.
    pub const AFTER_MODE_138: usize = 0x40 / 4;
    /// Offset `0x50`: the size of the self-test, see [`super::BIST_SIZE_MASK`].
    pub const BIST_SIZE: usize = 0x50 / 4;
    /// Offset `0x70`: the syndrome of an ECC error.
    pub const ECC_SYNDROME: usize = 0x70 / 4;
    /// Offset `0x78`: clears the status, see [`super::STATUS_CLEAR_ALL`].
    pub const STATUS_CLEAR: usize = 0x78 / 4;
    /// Offset `0x80`: the status.
    pub const STATUS: usize = 0x80 / 4;
}

/// The indices of the known registers in [`ControllerRegisters::extension`].
pub mod extension {
    /// Offset `0x138`: see [`super::MODE_138_LOAD`].
    pub const MODE_138: usize = (0x138 - 0x124) / 4;
    /// Offset `0x148`: the termination once more, see [`super::TERMINATION_148_MASK`].
    pub const TERMINATION_148: usize = (0x148 - 0x124) / 4;
}

/// The bit of [`word::START`] that starts the controller.
pub const CONTROLLER_START: u32 = 1;
/// The bit of [`word::BIST`] that lets the self-test have the memory.
pub const BIST_ENABLE: u32 = 1 << 8;
/// The bit of [`word::BIST`] that starts the self-test.
pub const BIST_START: u32 = 1 << 16;
/// The field of [`word::BIST_SIZE`] with the number of address bits that the self-test covers.
pub const BIST_SIZE_MASK: u32 = 0x3f00;
/// The size in [`BIST_SIZE_MASK`] of the test that decides whether the memory works.
pub const BIST_SIZE_FULL: u32 = 0x10 << 8;
/// The bit of [`word::BIST_RESULT`] that is set when the self-test found no error.
pub const BIST_PASSED: u32 = 1 << 8;
/// The field of [`word::TERMINATION`] with the Rtt of the mode register.
pub const TERMINATION_MASK: u32 = 0x3 << 16;
/// The bits of [`extension::TERMINATION_148`] that repeat the Rtt: bit 2 is its bit 0, bit 6 its bit 1.
pub const TERMINATION_148_MASK: u32 = 0x44;
/// The field of [`extension::MODE_138`] that has another value until all words are loaded.
pub const MODE_138_MASK: u32 = 0xf_0000;
/// The value of the field [`MODE_138_MASK`] during the load.
pub const MODE_138_LOAD: u32 = 0x7_0000;
/// The bit of [`word::SETUP_018`] the ILA sets when the DDR2 is not used.
pub const DISABLE_018: u32 = 0x1_0000;
/// The value of [`word::STATUS_CLEAR`] the ILA writes.
pub const STATUS_CLEAR_ALL: u32 = 0x07ff_0000;
/// The bits of [`word::STATUS`] that report an ECC error of the self-test.
pub const STATUS_ERRORS: u32 = 0x3c;
/// The bit of [`word::STATUS`] that reports the end of the self-test.
pub const STATUS_READY: u32 = 0x200;
/// The bit of [`word::STATUS`] that reports a DLL without a lock.
pub const STATUS_DLL_UNLOCKED: u32 = 0x400;

/// The registers of the PHY at [`crate::addr::DDR_PHY`].
#[repr(C)]
pub struct PhyRegisters {
    /// Parameters at `0x00..0x0c`.
    pub parameters_000: [ReadWrite<u32>; 3],
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// The state of the PHY in bits 8:0.
    pub state: ReadOnly<u32>,
    /// Parameters at `0x14..0x1c`.
    pub parameters_014: [ReadWrite<u32>; 2],
    _gap01c: [u32; gap(0x1c, 0x20)],
    /// Parameters at `0x20..0x3c`.
    pub parameters_020: [ReadWrite<u32>; 7],
    _gap03c: [u32; gap(0x3c, 0xa0)],
    /// Parameters at `0xa0..0xb4`.
    pub parameters_0a0: [ReadWrite<u32>; 5],
    /// The first set of delays: 8 data lanes and the ECC lane.
    pub lane_delay_0b4: [ReadWrite<u32>; 9],
    /// The second set of delays, in the same order.
    pub lane_delay_0d8: [ReadWrite<u32>; 9],
}

/// The number of the parameter registers of [`PhyRegisters`].
pub const PHY_PARAMETERS: usize = 17;
/// The mask of [`PhyRegisters::state`].
pub const PHY_STATE_MASK: u32 = 0x1ff;
/// The bits of the first parameter the ILA sets when the DDR2 is not used.
pub const PHY_DISABLE: u32 = 0x3f1c;

/// The two SPC registers with the DDR2 settings of the board.
const BOARD_REGISTERS: [u32; 2] = [addr::SPC + 0xc0, addr::SPC + 0xcc];

/// Returns whether the correction table of a board may write the register at `address`.
///
/// These are the parameters of the DDR2: no register that starts or reports something, and nothing outside the DMC, the
/// PHY and the two SPC registers of the DDR2.
pub const fn is_tunable(address: u32) -> bool {
    if !address.is_multiple_of(4) {
        return false;
    }
    match address {
        addr::DMC..addr::DDR_PHY => match address - addr::DMC {
            0x08 | 0x20 | 0x78 | 0x80 => false,
            offset => matches!(offset, 0x00..0x98 | 0x124..0x160),
        },
        addr::DDR_PHY..addr::PCIE_WRAPPER => {
            matches!(address - addr::DDR_PHY, 0x00..0x0c | 0x14..0x1c | 0x20..0x3c | 0xa0..0xfc)
        }
        _ => address == BOARD_REGISTERS[0] || address == BOARD_REGISTERS[1],
    }
}

#[cfg(test)]
mod tests {
    use super::{ControllerRegisters, PhyRegisters, is_tunable};

    #[test]
    fn a_correction_reaches_only_the_parameters_of_the_ddr2() {
        let parameters = [
            0xbf80_00c0,
            0xbf80_00cc,
            0xbf81_1000,
            0xbf81_1094,
            0xbf81_1124,
            0xbf81_115c,
            0xbf81_2000,
            0xbf81_2014,
            0xbf81_20f8,
        ];
        for address in parameters {
            assert!(is_tunable(address), "{address:#x}");
        }
        // The reset, the clock, the start, the status, the state of the PHY, gaps, a byte address, the SEEPROM port.
        let others = [
            0xbf80_0000,
            0xbf80_00b8,
            0xbf81_1020,
            0xbf81_1080,
            0xbf81_2010,
            0xbf81_1098,
            0xbf81_1160,
            0xbf81_20fc,
            0xbf81_1001,
            0xbf89_0020,
        ];
        for address in others {
            assert!(!is_tunable(address), "{address:#x}");
        }
    }

    #[test]
    fn the_layout_matches_the_specification() {
        assert_layout! {
            ControllerRegisters, size 0x160,
            words: 0x000, setup_098: 0x098, bist_0a4: 0x0a4, bist_0a8: 0x0a8, ecc_address: 0x0b4, extension: 0x124,
        }
        assert_layout! {
            PhyRegisters, size 0xfc,
            parameters_000: 0x00, state: 0x10, parameters_014: 0x14, parameters_020: 0x20, parameters_0a0: 0xa0,
            lane_delay_0b4: 0xb4, lane_delay_0d8: 0xd8,
        }
    }
}
