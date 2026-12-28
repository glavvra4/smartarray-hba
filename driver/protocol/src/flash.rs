//! The commands of the flash: its state, reads, writes of the bank that does not run and the choice of the bank.
//!
//! The flash has 8 MiB in two banks. A bank keeps the containers of the firmware in [`BANK_DATA`]. The ILA, which starts
//! the chip, lies once, before the containers of the first bank; the selector of the bank lies at [`SELECTOR_OFFSET`].

use core::ops::Range;

use crate::wire::{wire_enum, wire_struct};

/// The size of the flash.
pub const FLASH_SIZE: u32 = 0x80_0000;
/// The size of a sector, the unit of a write, and the highest length of a read.
pub const SECTOR_SIZE: u32 = 0x1_0000;
/// The size of a bank.
pub const BANK_SIZE: u32 = 0x40_0000;
/// The part of a bank the checksum of its containers covers, from the start of the bank.
pub const BANK_DATA: Range<u32> = 0x1_0000..0x39_0000;
/// The offset of the sector whose first byte is the number of the bank to start from.
pub const SELECTOR_OFFSET: u32 = 0x40_0000;
/// The manufacturer of the MX29LV640EB, the flash of the P212.
pub const MX29LV640EB_MANUFACTURER: u16 = 0x00c2;
/// The device of the MX29LV640EB, with the boot sectors at the bottom.
pub const MX29LV640EB_DEVICE: u16 = 0x22cb;
/// The value of [`FlashSwitchParams::magic`].
pub const SWITCH_MAGIC: [u8; 3] = *b"SWB";
/// The value of [`crate::cfg::CfgTable::emergency_magic`], `PMSW` from the high byte to the low one.
pub const EMERGENCY_SWITCH_MAGIC: u32 = 0x504d_5357;

wire_enum! {
    /// A bank of the flash, by the number the selector has for it.
    pub enum FlashBank {
        /// The bank at the start of the flash.
        First = 1,
        /// The bank at [`BANK_SIZE`].
        Second = 2,
    }
}

impl FlashBank {
    /// Returns the other bank.
    pub const fn other(self) -> Self {
        match self {
            Self::First => Self::Second,
            Self::Second => Self::First,
        }
    }

    /// Returns the offset of the bank in the flash.
    pub const fn base(self) -> u32 {
        match self {
            Self::First => 0,
            Self::Second => BANK_SIZE,
        }
    }
}

wire_enum! {
    /// Why a sector does not hold the data, in [`crate::queue::Cqe::detail`] of a write.
    pub enum FlashFault {
        /// The chip did not finish the operation in time.
        Timeout = 1,
        /// The chip reported a failure of the operation.
        Failed = 2,
        /// The sector reads back different from the data.
        Verify = 3,
    }
}

wire_enum! {
    /// Why [`crate::regs::DB_EMERGENCY_SWITCH_BANK`] has not selected the bank, in [`crate::cfg::CfgTable::last_error`].
    ///
    /// The codes differ from those of [`crate::cfg::ConfigError`] and from the codes of a fault, which are below `0x20`.
    /// Only the three failures of the chip leave the selector changed.
    pub enum EmergencySwitchError {
        /// [`crate::cfg::CfgTable::emergency_magic`] is not [`EMERGENCY_SWITCH_MAGIC`].
        BadMagic = 0x20,
        /// [`crate::cfg::CfgTable::emergency_bank`] is no [`FlashBank`].
        InvalidBank = 0x21,
        /// The bank has no valid containers.
        NoImage = 0x22,
        /// The chip is not the MX29LV640EB.
        UnknownChip = 0x23,
        /// [`FlashFault::Timeout`].
        ChipTimeout = 0x24,
        /// [`FlashFault::Failed`].
        ChipFailed = 0x25,
        /// [`FlashFault::Verify`].
        ChipVerify = 0x26,
    }
}

impl FlashFault {
    /// Returns the `detail` of the fault at an offset below [`FLASH_SIZE`]: the code in bits 31:24, the offset below.
    pub const fn detail(self, offset: u32) -> u32 {
        ((self as u32) << 24) | (offset & 0x00ff_ffff)
    }

    /// Returns the fault and the offset of a `detail`, `None` for a code the protocol does not have.
    pub const fn from_detail(detail: u32) -> Option<(Self, u32)> {
        match Self::from_raw((detail >> 24) as u8) {
            Some(fault) => Some((fault, detail & 0x00ff_ffff)),
            None => None,
        }
    }
}

wire_struct! {
    /// The data of `FLASH_INFO`.
    #[repr(C)]
    pub struct FlashInfoData [64] {
        /// The manufacturer the chip reports.
        0x00 => manuf_id: u16,
        /// The device the chip reports.
        0x02 => device_id: u16,
        /// [`FLASH_SIZE`].
        0x04 => total_size: u32,
        /// [`SECTOR_SIZE`].
        0x08 => sector_size: u32,
        /// [`BANK_SIZE`].
        0x0c => bank_size: u32,
        /// The [`FlashBank`] the selector names, 0 when it names none.
        0x10 => active_bank: u8,
        /// The [`FlashBank`] this firmware has started from, 0 when it is not known.
        0x11 => booted_bank: u8,
        /// 1 when the containers of the first bank are there and their sum is right, otherwise 0.
        0x12 => bank1_valid: u8,
        /// The same for the second bank.
        0x13 => bank2_valid: u8,
        /// Reserved, 0.
        0x14 => reserved: [u8; 4],
        /// The first bytes of the containers of the first bank.
        0x18 => bank1_header: [u8; 20],
        /// The first bytes of the containers of the second bank.
        0x2c => bank2_header: [u8; 20],
    }
}

wire_struct! {
    /// The parameters of `FLASH_READ` and `FLASH_WRITE_SECTOR` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct FlashRwParams [32] {
        /// The offset in the flash; of a write, a multiple of [`SECTOR_SIZE`].
        0x00 => offset: u32,
        /// Reserved, 0.
        0x04 => flags: u32,
        /// Reserved, 0.
        0x08 => reserved: [u8; 24],
    }
}

wire_struct! {
    /// The parameters of `FLASH_SWITCH_BANK` in [`crate::queue::Sqe::cmd`].
    #[repr(C)]
    pub struct FlashSwitchParams [32] {
        /// The [`FlashBank`] to start from.
        0x00 => target_bank: u8,
        /// [`SWITCH_MAGIC`].
        0x01 => magic: [u8; 3],
        /// Reserved, 0.
        0x04 => reserved: [u8; 28],
    }
}

#[cfg(test)]
mod tests {
    use super::{FlashBank, FlashFault, FlashInfoData, FlashRwParams, FlashSwitchParams, SWITCH_MAGIC};
    use crate::wire::image;

    // The images are the same as in driver/linux/tests/test_proto_abi.c.
    #[test]
    fn the_flash_info_has_its_image() {
        let mut info = FlashInfoData {
            manuf_id: 0x00c2,
            device_id: 0x22cb,
            total_size: 0x0080_0000,
            sector_size: 0x0001_0000,
            bank_size: 0x0040_0000,
            active_bank: 2,
            booted_bank: 1,
            bank1_valid: 3,
            bank2_valid: 4,
            ..FlashInfoData::zeroed()
        };
        info.bank1_header[..7].copy_from_slice(b"SANDMAN");
        info.bank2_header[19] = 0x5a;
        let raw = image(&[
            (0x00, &[0xc2, 0x00, 0xcb, 0x22, 0x00, 0x00, 0x80, 0x00]),
            (0x08, &[0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x40, 0x00]),
            (0x10, &[0x02, 0x01, 0x03, 0x04]),
            (0x18, b"SANDMAN"),
            (0x3f, &[0x5a]),
        ]);
        assert_eq!((info.to_bytes(), FlashInfoData::from_bytes(&raw)), (raw, info));
    }

    #[test]
    fn the_parameters_have_their_images() {
        let rw = FlashRwParams { offset: 0x0041_0000, flags: 0x0102_0304, reserved: [0; 24] };
        let raw = image(&[(0x00, &[0x00, 0x00, 0x41, 0x00, 0x04, 0x03, 0x02, 0x01])]);
        assert_eq!((rw.to_bytes(), FlashRwParams::from_bytes(&raw)), (raw, rw));
        let switch = FlashSwitchParams { target_bank: 2, magic: SWITCH_MAGIC, reserved: [0; 28] };
        let raw = image(&[(0x00, b"\x02SWB")]);
        assert_eq!((switch.to_bytes(), FlashSwitchParams::from_bytes(&raw)), (raw, switch));
    }

    #[test]
    fn a_bank_has_the_number_of_the_selector() {
        assert_eq!((FlashBank::from_raw(1), FlashBank::from_raw(2)), (Some(FlashBank::First), Some(FlashBank::Second)));
        assert_eq!([0, 3, 0xff].map(FlashBank::from_raw), [None; 3]);
    }

    #[test]
    fn a_fault_carries_its_offset() {
        let detail = FlashFault::Verify.detail(0x7f_1234);
        assert_eq!((detail, FlashFault::from_detail(detail)), (0x037f_1234, Some((FlashFault::Verify, 0x7f_1234))));
        assert_eq!((FlashFault::from_detail(0), FlashFault::from_detail(0x0400_0000)), (None, None));
    }
}
