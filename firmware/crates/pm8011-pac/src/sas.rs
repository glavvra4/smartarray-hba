//! The SAS/SATA block: common registers, SERDES, HSST and the eight PHYs.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 5.1 to 5.8. The block inside a PHY is told by the offset: `0x0000` is the
//! DFE sampler, `0x1000` SSPL (the link), `0x2000` SSPA (the PHY layer), `0x3000` HSST (the transport).

use crate::addr;
use crate::mmio::{ReadOnly, ReadWrite, gap};

/// The error status registers of one PHY.
#[repr(C)]
pub struct ErrorRegisters {
    /// The common errors: bit 0 and the mask `0x330`; the stock firmware reads the first seven.
    pub common: ReadWrite<u32>,
    _gap04: u32,
    /// The errors of the PHY, the mask `0xf0f`.
    pub phy: ReadWrite<u32>,
    _gap0c: [u32; gap(0x0c, 0x14)],
}

/// The common registers at [`crate::addr::SAS_GLOBAL`]. The SERDES registers lie inside the last gap.
#[repr(C)]
pub struct GlobalRegisters {
    /// `0x1000_0000` during the setup, 0 after it.
    pub setup: ReadWrite<u32>,
    _gap004: [u32; gap(0x04, 0x08)],
    /// The setup writes `0x20_0020`; the meaning is not established.
    pub setup_008: ReadWrite<u32>,
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// The setup writes `0x32` to bits 23:16; the meaning is not established.
    pub setup_010: ReadWrite<u32>,
    _gap014: [u32; gap(0x14, 0x18)],
    /// The error status of the PHYs.
    pub errors: [ErrorRegisters; 8],
    /// The setup writes `0x1_0000`; the meaning is not established.
    pub setup_0b8: ReadWrite<u32>,
    _gap0bc: [u32; gap(0xbc, 0xd8)],
    /// The diagnostic mode of the PHYs, bits `16 + phy`.
    pub diagnostic: ReadWrite<u32>,
    _gap0dc: [u32; gap(0xdc, 0x908)],
    /// The adaptation of the receivers, common for all PHYs: see [`SERDES_908_DFE_ENABLE`].
    pub setup_908: ReadWrite<u32>,
}

/// The bit of `setup_908` that is clear while a PHY measures the phase of its receiver over its own transmitter.
pub const SERDES_908_LOOPBACK_BIT: u32 = 1 << 10;
/// The bits of `setup_908` that are set while the receivers adapt.
pub const SERDES_908_DFE_ENABLE: u32 = 0x0c00;

/// The SERDES registers of a PHY at [`PhyId::serdes_address`].
#[repr(C)]
pub struct SerdesRegisters {
    /// The analog parameters of the transmitter by rate (the CLD word, 5.6).
    pub transmitter: [ReadWrite<u32>; 3],
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// DFE coefficients.
    pub dfe_010: ReadWrite<u32>,
    /// DFE coefficients.
    pub dfe_014: ReadWrite<u32>,
    _gap018: [u32; gap(0x18, 0x20)],
    /// Transmitter fields and diagnostic bits.
    pub transmitter_020: ReadWrite<u32>,
    _gap024: [u32; gap(0x24, 0x28)],
    /// Transmitter fields.
    pub transmitter_028: ReadWrite<u32>,
    /// The power of the PHY, see [`SERDES_POWER_DOWN`].
    pub power: ReadWrite<u32>,
    /// Bits 16:15 choose the pair of slicers that is calibrated; bit 24 is set during the calibration.
    pub dfe_030: ReadWrite<u32>,
    /// Transmitter fields.
    pub transmitter_034: ReadWrite<u32>,
    /// Bits 15:12 are a part of the gain of the CTLE; bit 7 is set at 6 Gbit/s.
    pub dfe_038: ReadWrite<u32>,
    _gap03c: [u32; gap(0x3c, 0x40)],
    /// The control of the eye capture.
    pub eye_capture: ReadWrite<u32>,
    /// The phase of the receiver: the quadrant of the interpolator in bits 2:0 and its code in bits 6:3.
    pub pi_status: ReadOnly<u32>,
    _gap048: [u32; gap(0x48, 0x50)],
    /// Bits 1:0 start and stop the DFE.
    pub dfe_control: ReadWrite<u32>,
    _gap054: [u32; gap(0x54, 0x80)],
    /// The status of the SERDES, see [`SERDES_SIGNAL_DETECT`].
    pub status: ReadOnly<u32>,
}

/// The size of the analog block at [`crate::addr::SERDES`]: the registers of the eight PHYs and the common ones after
/// them, where [`GlobalRegisters::setup_908`] lies.
const SERDES_BLOCK_SIZE: u32 = 8 * addr::SERDES_STRIDE + 0x40;
/// The bit of `status` that is set while a signal is on the line.
pub const SERDES_SIGNAL_DETECT: u32 = 1 << 4;

/// The bit of `power` that turns the PHY off.
pub const SERDES_POWER_DOWN: u32 = 1 << 6;

/// The common HSST registers at [`crate::addr::HSST_GLOBAL`].
#[repr(C)]
pub struct HsstRegisters {
    /// Accessed by the IOP; the meaning is not established.
    pub setup_000: ReadWrite<u32>,
    /// The base of the IOST in units of 8 bytes.
    pub iost_base: ReadWrite<u32>,
    /// The base of the ITCT in units of 8 bytes.
    pub itct_base: ReadWrite<u32>,
    _gap00c: [u32; gap(0x0c, 0x10)],
    /// The port of every PHY as `1 << port`.
    pub phy_port: [ReadWrite<u32>; 8],
    _gap030: [u32; gap(0x30, 0x34)],
    /// Bits [`PHY_CMD_RESET_SHIFT`]` + phy` reset the transport of a PHY and are cleared at the end of it.
    pub phy_command: ReadWrite<u32>,
    _gap038: [u32; gap(0x38, 0x40)],
    /// The queue address in units of 8 bytes.
    pub queue_040: ReadWrite<u32>,
    _gap044: [u32; gap(0x44, 0x48)],
    /// Flushes an IOST entry from the cache, see [`IOST_FLUSH`].
    pub iost_flush: ReadWrite<u32>,
}

/// The bit of `phy_command` that resets the transport of PHY 0; the next PHYs follow it.
pub const PHY_CMD_RESET_SHIFT: u32 = 8;
/// The bit of `iost_flush` that starts a flush when written and is set while it runs.
pub const IOST_FLUSH: u32 = 1 << 16;

/// The registers of a PHY at [`PhyId::address`].
#[repr(C)]
pub struct PhyRegisters {
    _gap0000: [u32; gap(0x0000, 0x0014)],
    /// The access to a tap of the DFE, see [`DFE_TAP_BUSY`].
    pub dfe_tap_ctrl: ReadWrite<u32>,
    /// Cleared by `0x8080_8080` during the calibration of the slicers; the meaning is not established.
    pub dfe_cfg_018: ReadWrite<u32>,
    /// Cleared by `0xffff_8080` during the calibration of the slicers; the meaning is not established.
    pub dfe_cfg_01c: ReadWrite<u32>,
    _gap0020: [u32; gap(0x0020, 0x0034)],
    /// Bits 3:0 are the gain of the loops of the DFE.
    pub dfe_loop_gain: ReadWrite<u32>,
    _gap0038: [u32; gap(0x0038, 0x004c)],
    /// The start of the calibration: 3 in bits 27:24, then [`DFE_CAL_GO`]; [`DFE_CAL_DONE`] at the end.
    pub dfe_cal_trigger: ReadWrite<u32>,
    /// The mode of the DFE; the calibration writes `0x40` to bits 15:0.
    pub dfe_mode: ReadWrite<u32>,
    /// The number of samples.
    pub sampler_count: ReadWrite<u32>,
    /// Bit 31 starts the sampler, bits 10:0 are the number of samples.
    pub sampler_control: ReadWrite<u32>,
    /// The result of the sampler, two words.
    pub sampler_result: [ReadOnly<u32>; 2],
    /// The samples of the two slicers of a pair, see [`SLICER_SAMPLE_GO`].
    pub slicer_sample: [ReadWrite<u32>; 2],
    _gap006c: [u32; gap(0x006c, 0x1000)],
    /// The control of the PHY, see [`PHY_HOLD`] and [`PHY_RATES_SHIFT`].
    pub control: ReadWrite<u32>,
    /// The setup sets `0x100_0008`; the meaning is not established.
    pub setup_1004: ReadWrite<u32>,
    _gap1008: [u32; gap(0x1008, 0x100c)],
    /// The state of the link layer, see [`SSPL_STATE_BIT5`].
    pub sspl_state: ReadOnly<u32>,
    /// The negotiated rate, see [`LinkRate`].
    pub link_rate: ReadOnly<u32>,
    /// Bits 31:16 are a link timer.
    pub link_timer: ReadWrite<u32>,
    _gap1018: [u32; gap(0x1018, 0x101c)],
    /// The use of the DFE by the link layer, see [`SSPL_DFE_ENABLE`].
    pub sspl_dfe_ctrl: ReadWrite<u32>,
    /// The mask of `event_status`.
    pub event_mask: ReadWrite<u32>,
    /// The link events; writing ones clears them.
    pub event_status: ReadWrite<u32>,
    /// Bit 3 is set when the link is ready.
    pub link_status: ReadOnly<u32>,
    _gap102c: [u32; gap(0x102c, 0x1030)],
    /// Latches or clears the error counters.
    pub counter_latch: ReadWrite<u32>,
    /// The invalid dwords.
    pub invalid_dword_count: ReadOnly<u32>,
    /// The running disparity errors.
    pub disparity_error_count: ReadOnly<u32>,
    /// The code violations (from memory of the Linux driver).
    pub code_violation_count: ReadOnly<u32>,
    /// The losses of dword synchronization.
    pub loss_of_sync_count: ReadOnly<u32>,
    /// The failed resets of the PHY.
    pub reset_failed_count: ReadOnly<u32>,
    /// The sixth counter; the meaning is not established.
    pub counter_1048: ReadOnly<u32>,
    _gap104c: [u32; gap(0x104c, 0x1050)],
    /// The pattern generator and checker.
    pub pattern_control: ReadWrite<u32>,
    _gap1054: [u32; gap(0x1054, 0x1070)],
    /// Bit 0 is set after the sequencer starts.
    pub setup_1070: ReadWrite<u32>,
    /// Bits 15:8 are the rates this side offers in the speed negotiation window (SNW).
    pub snw_local_cap: ReadOnly<u32>,
    /// Bits 15:8 are the rates the other side offers.
    pub snw_remote_cap: ReadOnly<u32>,
    /// The length of the speed negotiation window, see [`SNW_WINDOW_MASK`].
    pub snw_window: ReadWrite<u32>,
    _gap1080: [u32; gap(0x1080, 0x2000)],
    /// The control of the PHY layer, see [`SSPA_CTRL_PAUSE`] and [`SSPA_CTRL_NOTIFY_SPINUP`].
    pub sspa_control: ReadWrite<u32>,
    /// Sends primitives: `0x401`, then `0x100`, makes a HARD_RESET.
    pub sspa_send: ReadWrite<u32>,
    /// The state of the PHY layer, see [`SSPA_STATE_SHIFT`].
    pub sspa_state: ReadOnly<u32>,
    _gap200c: [u32; gap(0x200c, 0x2018)],
    /// The stock firmware sets `0x100`; the meaning is not established.
    pub sspa_setup_2018: ReadWrite<u32>,
    /// The first interrupt mask, bits `0xc00`.
    pub sspa_mask1: ReadWrite<u32>,
    /// The first interrupt status.
    pub sspa_status1: ReadWrite<u32>,
    /// Cleared at start; the meaning is not established.
    pub sspa_setup_2024: ReadWrite<u32>,
    /// Used by the diagnostics; the meaning is not established.
    pub sspa_setup_2028: ReadWrite<u32>,
    /// The second interrupt mask.
    pub sspa_mask2: ReadWrite<u32>,
    /// The second interrupt status: bit 16 is BROADCAST.
    pub sspa_status2: ReadWrite<u32>,
    _gap2034: [u32; gap(0x2034, 0x209c)],
    /// The setup sets `0x1fe0_0000` and `0x5_0000`; the meaning is not established.
    pub sspa_setup_209c: ReadWrite<u32>,
    /// The setup writes the configuration of the PHY; the meaning is not established.
    pub sspa_setup_20a0: ReadWrite<u32>,
    _gap20a4: [u32; gap(0x20a4, 0x20c0)],
    /// Bit 3 is used; the meaning is not established.
    pub sspa_setup_20c0: ReadWrite<u32>,
    _gap20c4: [u32; gap(0x20c4, 0x3000)],
    /// The control of the transport, 0 while the microcode is loaded.
    pub transport_control: ReadWrite<u32>,
    /// Bit 5 pauses the port.
    pub transport_setup_3004: ReadWrite<u32>,
    /// The low word of the SAS address.
    pub sas_address_lo: ReadWrite<u32>,
    /// The high word of the SAS address.
    pub sas_address_hi: ReadWrite<u32>,
    /// The setup writes all ones; the meaning is not established.
    pub transport_setup_3010: ReadWrite<u32>,
    /// The setup writes 9; the meaning is not established.
    pub transport_setup_3014: ReadWrite<u32>,
    _gap3018: [u32; gap(0x3018, 0x3020)],
    /// The address in the microcode memory (WCS), see [`WCS_BUSY`].
    pub wcs_address: ReadWrite<u32>,
    /// The microcode word, see [`WCS_BUSY`].
    pub wcs_data: ReadWrite<u32>,
    /// The mode of the sequencer: see [`WCS_MODE_LOAD`] and [`WCS_MODE_RUN`].
    pub wcs_mode: ReadWrite<u32>,
    /// The setup writes 1; the meaning is not established.
    pub transport_setup_302c: ReadWrite<u32>,
    /// The commands to the sequencer.
    pub sequencer_command: ReadWrite<u32>,
    /// The setup writes `0xff_ffff`; the meaning is not established.
    pub transport_setup_3034: ReadWrite<u32>,
    /// Bits 31:16 are the current IOST index.
    pub current_iost: ReadWrite<u32>,
    /// Bits 31:16 are the current ITCT index, see [`CURRENT_ITCT_ACTIVE`] and [`CURRENT_ITCT_RELEASE`].
    pub current_itct: ReadWrite<u32>,
    _gap3040: [u32; gap(0x3040, 0x304c)],
    /// The setup sets `0x101b`; the meaning is not established.
    pub transport_setup_304c: ReadWrite<u32>,
    /// The number of descriptors of the PHY.
    pub descriptor_count: ReadWrite<u32>,
    /// The setup writes 4; the meaning is not established.
    pub transport_setup_3054: ReadWrite<u32>,
    /// The setup writes 0; the meaning is not established.
    pub transport_setup_3058: ReadWrite<u32>,
    _gap305c: [u32; gap(0x305c, 0x3060)],
    /// The address of the IDENTIFY frame in units of 8 bytes.
    pub identify_address: ReadWrite<u32>,
    /// The ITCT index and the generation of a SATA or SAS device attached directly, 0 for an expander.
    pub sata_itct: ReadWrite<u32>,
    _gap3068: [u32; gap(0x3068, 0x30b4)],
    /// The setup writes `0x19`; the meaning is not established.
    pub transport_setup_30b4: ReadWrite<u32>,
    /// The setup writes 5; the meaning is not established.
    pub transport_setup_30b8: ReadWrite<u32>,
    /// The setup sets `0x8304_0080`; the meaning is not established.
    pub transport_setup_30bc: ReadWrite<u32>,
    _gap30c0: [u32; gap(0x30c0, 0x30c4)],
    /// The BDMA requests of the PHY, see [`BDMA_IN_FLIGHT`] and [`BDMA_PAUSE`].
    pub bdma_state: ReadWrite<u32>,
    /// The index in the memory of the sequencer.
    pub sequencer_index: ReadWrite<u32>,
    /// The data of the memory of the sequencer.
    pub sequencer_data: [ReadWrite<u32>; 2],
    /// The layout of the descriptors.
    pub descriptor_layout: ReadWrite<u32>,
    /// Bits 15:0 are the ITCT tag of the open connection.
    pub active_itct: ReadOnly<u32>,
    _gap30dc: [u32; gap(0x30dc, 0x30e0)],
    /// An ITCT tag of an active connection.
    pub active_itct_30e0: ReadOnly<u32>,
    _gap30e4: [u32; gap(0x30e4, 0x4000)],
}

/// The bit of `control` that holds the PHY in reset.
pub const PHY_HOLD: u32 = 1 << 9;
/// The bit of `control` that the stock firmware sets for a reset of the link and clears when the link is ready.
pub const PHY_RESET: u32 = 1 << 7;
/// The lowest of the three bits of `control` that allow 1.5, 3 and 6 Gbit/s.
pub const PHY_RATES_SHIFT: u32 = 12;
/// The bit of `control` that inverts the polarity of the reset while the phase of the receiver is measured.
pub const PHY_RESET_POLARITY_INV: u32 = 1 << 25;
/// The bit of `setup_1004` that lets the link layer report errors of the eye.
pub const SSPL_CFG_EYE_ERR_EN: u32 = 1 << 27;
/// The bit of `pattern_control` that takes the receiver off the line during a calibration.
pub const RX_CTRL_CAL_ISOLATE: u32 = 1 << 20;
/// The bit of `dfe_tap_ctrl` that is set while an access to a tap runs.
pub const DFE_TAP_BUSY: u32 = 1 << 14;
/// The bit of `dfe_tap_ctrl` that makes the access a read.
pub const DFE_TAP_READ: u32 = 1 << 13;
/// The lowest bit of the address of the tap in `dfe_tap_ctrl`.
pub const DFE_TAP_ADDR_SHIFT: u32 = 8;
/// The mask of the value of the tap in `dfe_tap_ctrl`.
pub const DFE_TAP_DATA_MASK: u32 = 0x3f;
/// The bit of `dfe_cal_trigger` that starts the calibration.
pub const DFE_CAL_GO: u32 = 1 << 31;
/// The bit of `dfe_cal_trigger` that is set at the end of the calibration.
pub const DFE_CAL_DONE: u32 = 1 << 30;
/// The bit of `slicer_sample` that starts a capture when written and is set while it runs.
pub const SLICER_SAMPLE_GO: u32 = 1 << 31;
/// The mask of the captured bits in `slicer_sample`.
pub const SLICER_SAMPLE_MASK: u32 = 0x000f_ffff;
/// The bit of `sspl_state` that the stock firmware tests; the meaning is not established.
pub const SSPL_STATE_BIT5: u32 = 1 << 5;
/// The bit of `sspl_dfe_ctrl` that makes the link layer work with the DFE.
pub const SSPL_DFE_ENABLE: u32 = 1 << 8;
/// The bits of `snw_local_cap` and `snw_remote_cap` for 6 Gbit/s: a rate that both sides offer is the one they try.
pub const SNW_CAP_6G: u32 = 0x3000;
/// The mask of the length of the window in `snw_window`.
pub const SNW_WINDOW_MASK: u32 = 0x3_ffff;
/// The length of the window for links without an adaptation of the receiver.
pub const SNW_WINDOW_NORMAL: u32 = 0x2933;
/// The length of the window that leaves time for the adaptation at 6 Gbit/s.
pub const SNW_WINDOW_6G_DFE: u32 = 0xa4cc;
/// The bit of `event_status` for errors of the eye.
pub const EVENT_EYE_ERR: u32 = 1 << 1;
/// The bit of `event_status` for the end of the hot-plug time.
pub const EVENT_HOTPLUG_TIMEOUT: u32 = 1 << 2;
/// The bit of `event_status` for the loss of the link.
pub const EVENT_LINK_LOST: u32 = 1 << 3;
/// The bit of `event_status` for an OOB sequence, which starts the adaptation of the receiver again.
pub const EVENT_DFE_OOB_RESET: u32 = 1 << 9;
/// The bit of `event_status` for a signal on the line.
pub const EVENT_SIGNAL: u32 = 1 << 10;
/// The bit of `event_status` for the next window of the speed negotiation.
pub const EVENT_DFE_SNW_STEP: u32 = 1 << 30;
/// The bit of `event_status` for the loss of the dword synchronization.
pub const EVENT_DWORD_SYNC_LOST: u32 = 1 << 31;
/// The bits of `event_status` that drive the adaptation of the receiver.
pub const EVENT_DFE_IRQ_MASK: u32 = EVENT_DFE_OOB_RESET | EVENT_SIGNAL | EVENT_DFE_SNW_STEP;
/// The bits of `event_status` cleared when accepting a ready link (`aap2.mem` `0x80346e70..0x803470a4`).
pub const EVENT_ACCEPT_CLEAR: u32 = EVENT_LINK_LOST | EVENT_DWORD_SYNC_LOST;
/// The bit of `sspa_control` that stops new connections of the PHY.
pub const SSPA_CTRL_PAUSE: u32 = 1 << 11;
/// The bit of `sspa_control` that sends NOTIFY (ENABLE SPINUP) to the device (`aap2.mem` `0x80346050..0x80346070`).
pub const SSPA_CTRL_NOTIFY_SPINUP: u32 = 1 << 26;
/// The lowest bit of the state in `sspa_state`.
pub const SSPA_STATE_SHIFT: u32 = 24;
/// The mask of the state in `sspa_state` after the shift.
pub const SSPA_STATE_MASK: u32 = 0x7;
/// The bit of `current_itct` that is set while a connection holds the ITCT.
pub const CURRENT_ITCT_ACTIVE: u32 = 1 << 1;
/// The value that releases the ITCT when written to `current_itct`.
pub const CURRENT_ITCT_RELEASE: u32 = 1;
/// The bits of `sspa_status1`/`sspa_mask1` enabled for SAS targets on Rev C (`aap2.mem` `0x8034709c..0x803470a0`).
pub const SSPA_SAS_EVENTS: u32 = 0x0c00;
/// The bit of `sspa_status2` for a received SAS BROADCAST primitive.
pub const SSPA_BROADCAST: u32 = 1 << 16;
/// The second bit of `sspa_status2` enabled by the stock firmware (`sspa_mask2 = 0x9_0000`).
pub const SSPA_STATUS2_OTHER: u32 = 1 << 19;
/// The bit of `link_status` that is set when the link is ready.
pub const LINK_READY: u32 = 1 << 3;
/// The mask of the number of BDMA requests in flight in `bdma_state`.
pub const BDMA_IN_FLIGHT: u32 = 0xf;
/// The bit of `bdma_state` that pauses the BDMA requests of the PHY.
pub const BDMA_PAUSE: u32 = 1 << 9;
/// The bit of `wcs_address` and `wcs_data` that starts an access when written and is set while it runs.
pub const WCS_BUSY: u32 = 1 << 31;
/// The value of `wcs_mode` that lets the microcode be loaded.
pub const WCS_MODE_LOAD: u32 = 2;
/// The value of `wcs_mode` that runs the sequencer.
pub const WCS_MODE_RUN: u32 = 0x8000_0001;

/// The negotiated rate of a link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkRate {
    /// 1.5 Gbit/s.
    Gen1,
    /// 3 Gbit/s.
    Gen2,
    /// 6 Gbit/s.
    Gen3,
}

impl LinkRate {
    /// Returns the rate a value of `link_rate` names, or `None` without a link.
    pub const fn from_register(value: u32) -> Option<Self> {
        match value & 0x7 {
            1 => Some(Self::Gen1),
            2 => Some(Self::Gen2),
            4 => Some(Self::Gen3),
            _ => None,
        }
    }
}

/// One of the eight PHYs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PhyId(u8);

impl PhyId {
    /// All PHYs by their numbers.
    pub const ALL: [Self; 8] = [Self(0), Self(1), Self(2), Self(3), Self(4), Self(5), Self(6), Self(7)];

    /// Returns the PHY with the number, or `None` above 7.
    pub const fn new(number: u8) -> Option<Self> {
        if number < 8 { Some(Self(number)) } else { None }
    }

    /// Returns the number, 0 to 7.
    pub const fn number(self) -> u8 {
        self.0
    }

    /// Returns the address of the [`PhyRegisters`].
    pub const fn address(self) -> u32 {
        addr::SAS_PHY + self.0 as u32 * addr::SAS_PHY_STRIDE
    }

    /// Returns the address of the [`SerdesRegisters`].
    pub const fn serdes_address(self) -> u32 {
        addr::SERDES + self.0 as u32 * addr::SERDES_STRIDE
    }
}

/// One of the eight SAS/SATA hardware ports (send queues `0x50..=0x57` and `hsst.phy_port` bits `0..7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortId(u8);

impl PortId {
    /// All hardware ports by their numbers.
    pub const ALL: [Self; 8] = [Self(0), Self(1), Self(2), Self(3), Self(4), Self(5), Self(6), Self(7)];

    /// Returns the port with the number, or `None` above 7.
    pub const fn new(number: u8) -> Option<Self> {
        if number < 8 { Some(Self(number)) } else { None }
    }

    /// Returns the number, 0 to 7.
    pub const fn number(self) -> u8 {
        self.0
    }
}

/// Returns whether the records of the `initstring` for the SAS block may write the register: the SERDES and the link of
/// a PHY, or one of the two registers of the SPC that belong to them (`re/registers/pm8011-sas-phy.md`, 5.12).
pub const fn is_analog_parameter(address: u32) -> bool {
    let serdes = address.wrapping_sub(addr::SERDES);
    let phy = address.wrapping_sub(addr::SAS_PHY);
    let in_phy = phy % addr::SAS_PHY_STRIDE;
    let is_serdes = serdes < SERDES_BLOCK_SIZE;
    let is_phy = phy < 8 * addr::SAS_PHY_STRIDE && (in_phy < 0x64 || (in_phy >= 0x1000 && in_phy < 0x1080));
    let is_spc = address == addr::SPC + 0xd8 || address == addr::SPC + 0xdc;
    address.is_multiple_of(4) && (is_serdes || is_phy || is_spc)
}

#[cfg(test)]
mod tests {
    use super::{
        ErrorRegisters, GlobalRegisters, HsstRegisters, LinkRate, PhyId, PhyRegisters, PortId, SSPA_CTRL_NOTIFY_SPINUP,
        SSPA_CTRL_PAUSE, SerdesRegisters, is_analog_parameter,
    };

    #[test]
    fn the_commands_of_the_phy_layer_have_the_bits_of_the_stock_firmware() {
        assert_eq!((SSPA_CTRL_PAUSE, SSPA_CTRL_NOTIFY_SPINUP), (0x0000_0800, 0x0400_0000));
    }

    #[test]
    fn the_initstring_reaches_only_the_analog_part_of_the_sas_block() {
        // Some registers of the records with the key 6 in the stock flash, of the first and the last PHY.
        for address in [0xbf80_00d8, 0xbf80_00dc, 0xbf82_0100, 0xbf82_0934, 0xbf83_001c, 0xbf83_1004, 0xbf84_d07c] {
            assert!(is_analog_parameter(address), "{address:#x}");
        }
        for address in [0, 0xbf80_00e0, 0xbf82_0000, 0xbf82_0940, 0xbf83_001e, 0xbf83_1080, 0xbf83_3020, 0xbf85_0000] {
            assert!(!is_analog_parameter(address), "{address:#x}");
        }
    }

    #[test]
    fn the_layout_of_the_common_registers_matches_the_specification() {
        assert_layout! { ErrorRegisters, size 0x14, common: 0x0, phy: 0x8 }
        assert_layout! {
            GlobalRegisters, size 0x90c,
            setup: 0x000, setup_008: 0x008, setup_010: 0x010, errors: 0x018, setup_0b8: 0x0b8, diagnostic: 0x0d8,
            setup_908: 0x908,
        }
        assert_layout! {
            HsstRegisters, size 0x4c,
            setup_000: 0x00, iost_base: 0x04, itct_base: 0x08, phy_port: 0x10, phy_command: 0x34, queue_040: 0x40,
            iost_flush: 0x48,
        }
    }

    #[test]
    fn the_layout_of_the_serdes_matches_the_specification() {
        assert_layout! {
            SerdesRegisters, size 0x84,
            transmitter: 0x00, dfe_010: 0x10, dfe_014: 0x14, transmitter_020: 0x20, transmitter_028: 0x28,
            power: 0x2c, dfe_030: 0x30, transmitter_034: 0x34, dfe_038: 0x38, eye_capture: 0x40, pi_status: 0x44,
            dfe_control: 0x50, status: 0x80,
        }
    }

    #[test]
    fn the_layout_of_a_phy_matches_the_specification() {
        assert_layout! {
            PhyRegisters, size 0x4000,
            dfe_tap_ctrl: 0x0014, dfe_cfg_018: 0x0018, dfe_cfg_01c: 0x001c, dfe_loop_gain: 0x0034,
            dfe_cal_trigger: 0x004c, dfe_mode: 0x0050, sampler_count: 0x0054, sampler_control: 0x0058,
            sampler_result: 0x005c, slicer_sample: 0x0064, control: 0x1000, setup_1004: 0x1004, sspl_state: 0x100c,
            link_rate: 0x1010, link_timer: 0x1014, sspl_dfe_ctrl: 0x101c, event_mask: 0x1020, event_status: 0x1024,
            link_status: 0x1028,
            counter_latch: 0x1030, invalid_dword_count: 0x1034, disparity_error_count: 0x1038,
            code_violation_count: 0x103c, loss_of_sync_count: 0x1040, reset_failed_count: 0x1044,
            counter_1048: 0x1048, pattern_control: 0x1050, setup_1070: 0x1070, snw_local_cap: 0x1074,
            snw_remote_cap: 0x1078, snw_window: 0x107c, sspa_control: 0x2000, sspa_send: 0x2004, sspa_state: 0x2008,
            sspa_setup_2018: 0x2018, sspa_mask1: 0x201c, sspa_status1: 0x2020, sspa_setup_2024: 0x2024,
            sspa_setup_2028: 0x2028, sspa_mask2: 0x202c, sspa_status2: 0x2030, sspa_setup_209c: 0x209c,
            sspa_setup_20a0: 0x20a0, sspa_setup_20c0: 0x20c0, transport_control: 0x3000,
            transport_setup_3004: 0x3004, sas_address_lo: 0x3008, sas_address_hi: 0x300c,
            transport_setup_3010: 0x3010, transport_setup_3014: 0x3014, wcs_address: 0x3020, wcs_data: 0x3024,
            wcs_mode: 0x3028, transport_setup_302c: 0x302c, sequencer_command: 0x3030,
            transport_setup_3034: 0x3034, current_iost: 0x3038, current_itct: 0x303c, transport_setup_304c: 0x304c,
            descriptor_count: 0x3050, transport_setup_3054: 0x3054, transport_setup_3058: 0x3058,
            identify_address: 0x3060, sata_itct: 0x3064, transport_setup_30b4: 0x30b4, transport_setup_30b8: 0x30b8,
            transport_setup_30bc: 0x30bc, bdma_state: 0x30c4, sequencer_index: 0x30c8, sequencer_data: 0x30cc,
            descriptor_layout: 0x30d4, active_itct: 0x30d8, active_itct_30e0: 0x30e0,
        }
    }

    #[test]
    fn the_registers_of_a_phy_are_at_its_stride() {
        let last = PhyId::new(7).unwrap();
        assert_eq!((last.address(), last.serdes_address()), (0xbf84_c000, 0xbf82_0800));
        assert_eq!(PhyId::new(8), None);
        assert_eq!(PortId::new(7).map(PortId::number), Some(7));
        assert_eq!(PortId::new(8), None);
    }

    #[test]
    fn the_rate_is_one_of_three_bits() {
        assert_eq!(LinkRate::from_register(0x81), Some(LinkRate::Gen1));
        assert_eq!(LinkRate::from_register(2), Some(LinkRate::Gen2));
        assert_eq!(LinkRate::from_register(4), Some(LinkRate::Gen3));
        assert_eq!((LinkRate::from_register(0), LinkRate::from_register(3)), (None, None));
    }
}
