//! The two banks of the flash as the host sees them: the commands of [`pm8011_proto::flash`] over the chip.

use core::fmt;

use pm8011_boot::line::LineBuf;
use pm8011_proto::flash::{
    BANK_DATA, BANK_SIZE, EmergencySwitchError, FLASH_SIZE, FlashBank, FlashFault, FlashInfoData, SECTOR_SIZE,
    SELECTOR_OFFSET,
};
use pm8011_proto::queue::StatusCode;

use crate::flash_cfi::{
    CfiInfo, ChipError, FlashProtocol, NorBus, NorFlash, Sector, SectorError, build_flag_sector, check_sector_writable,
    validate_bank_image,
};
use crate::transport::TransportOutcome;

/// Why the flash was not written.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlashError {
    /// The sector must not be written.
    Sector(SectorError),
    /// The bank to start from has no valid containers.
    NoImage,
    /// The commands of the chip are not known: it has no CFI and another ID than the MX29LV640EB, or a CFI with a
    /// command set that is neither AMD nor Intel.
    UnknownChip,
    /// The chip is smaller than two banks, or its sectors are too large for a write of [`SECTOR_SIZE`] to spare what
    /// lies around it.
    UnsupportedGeometry,
    /// The chip did not take the data. The contents of the sector are not defined.
    Chip(ChipError),
}

impl FlashError {
    /// Appends the text of the error to a line.
    pub fn describe(&self, line: &mut LineBuf) {
        let text = match self {
            Self::Sector(SectorError::Forbidden) => "the sector is protected",
            Self::Sector(SectorError::BanksDiffer) => "the bank that runs is not the selected one",
            Self::NoImage => "the bank has no valid image",
            Self::UnknownChip => "the flash has no CFI with the commands of AMD or Intel",
            Self::UnsupportedGeometry => "the flash needs 8 MiB in sectors of at most 64 KiB",
            Self::Chip(error) => return error.describe(line),
        };
        line.put_str(text);
    }
}

impl fmt::Display for FlashError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for FlashError {}

impl From<SectorError> for FlashError {
    fn from(error: SectorError) -> Self {
        Self::Sector(error)
    }
}

impl From<ChipError> for FlashError {
    fn from(error: ChipError) -> Self {
        Self::Chip(error)
    }
}

impl From<FlashError> for TransportOutcome {
    fn from(error: FlashError) -> Self {
        match error {
            FlashError::Sector(SectorError::Forbidden) | FlashError::NoImage => {
                Self::from_status(StatusCode::InvalidParam)
            }
            FlashError::Sector(SectorError::BanksDiffer) => Self::from_status(StatusCode::Busy),
            FlashError::UnknownChip | FlashError::UnsupportedGeometry => Self::from_status(StatusCode::Unsupported),
            FlashError::Chip(ChipError { fault, offset }) => {
                Self { status: StatusCode::DeviceError, residual: 0, detail: fault.detail(offset) }
            }
        }
    }
}

impl From<FlashError> for EmergencySwitchError {
    fn from(error: FlashError) -> Self {
        match error {
            // A switch writes no sector of a bank, so the first one does not come from it.
            FlashError::Sector(_) | FlashError::NoImage => Self::NoImage,
            FlashError::UnknownChip | FlashError::UnsupportedGeometry => Self::UnknownChip,
            FlashError::Chip(ChipError { fault: FlashFault::Timeout, .. }) => Self::ChipTimeout,
            FlashError::Chip(ChipError { fault: FlashFault::Failed, .. }) => Self::ChipFailed,
            FlashError::Chip(ChipError { fault: FlashFault::Verify, .. }) => Self::ChipVerify,
        }
    }
}

/// Checks that the driver has the commands of a chip and that its sectors fit the banks.
///
/// Every window of [`SECTOR_SIZE`] above the ILA, the one of the selector as well, has to consist of whole sectors: an
/// erase of one then changes neither the ILA nor the selector nor the other bank. A larger chip is used up to
/// [`FLASH_SIZE`].
fn check_geometry(geometry: Option<CfiInfo>) -> Result<CfiInfo, FlashError> {
    let geometry = geometry.ok_or(FlashError::UnknownChip)?;
    if FlashProtocol::from_cmdset(geometry.cmdset()).is_none() {
        return Err(FlashError::UnknownChip);
    }
    let mut windows = (BANK_DATA.start..FLASH_SIZE).step_by(SECTOR_SIZE as usize);
    let fits = windows.all(|window| geometry.window_is_erase_safe(window, SECTOR_SIZE));
    if fits { Ok(geometry) } else { Err(FlashError::UnsupportedGeometry) }
}

/// The flash and the bank this firmware has started from.
pub struct BankedFlash<B> {
    flash: NorFlash<B>,
    booted: Option<FlashBank>,
    /// The sectors of the chip, or why it is only read.
    geometry: Result<CfiInfo, FlashError>,
}

impl<B: NorBus> BankedFlash<B> {
    /// Returns the flash. `booted` is the bank that the ILA has started; when it is not known, the selector tells it as
    /// long as nobody has switched the bank, that is now.
    pub fn new(bus: B, booted: Option<FlashBank>) -> Self {
        let chip = NorFlash::new(bus);
        let geometry = check_geometry(chip.geometry());
        let mut flash = Self { flash: chip, booted, geometry };
        flash.booted = booted.or_else(|| flash.active());
        flash
    }

    /// Returns the bank the selector names, `None` for another value.
    fn active(&mut self) -> Option<FlashBank> {
        let mut selector = [0];
        self.read(SELECTOR_OFFSET, &mut selector);
        FlashBank::from_raw(selector[0])
    }

    /// Returns the manufacturer and the device of the chip.
    pub const fn chip_id(&self) -> (u16, u16) {
        self.flash.ids()
    }

    /// Returns what the chip tells about itself through the CFI, `None` when it has no such table.
    pub const fn cfi(&self) -> Option<CfiInfo> {
        self.flash.cfi()
    }

    /// Returns the sectors of a chip that can be written.
    ///
    /// # Errors
    ///
    /// [`FlashError::UnknownChip`] and [`FlashError::UnsupportedGeometry`]: the chip is only read.
    pub const fn writable_geometry(&self) -> Result<CfiInfo, FlashError> {
        self.geometry
    }

    /// Returns the data of `FLASH_INFO`. The sizes are those of the protocol, not of the chip.
    pub fn info(&mut self) -> FlashInfoData {
        let (manuf_id, device_id) = self.chip_id();
        let raw = |bank: Option<FlashBank>| bank.map_or(0, |bank| bank as u8);
        let mut info = FlashInfoData {
            manuf_id,
            device_id,
            total_size: FLASH_SIZE,
            sector_size: SECTOR_SIZE,
            bank_size: BANK_SIZE,
            active_bank: raw(self.active()),
            booted_bank: raw(self.booted),
            bank1_valid: u8::from(validate_bank_image(self.flash.bus(), FlashBank::First)),
            bank2_valid: u8::from(validate_bank_image(self.flash.bus(), FlashBank::Second)),
            ..FlashInfoData::zeroed()
        };
        self.read(FlashBank::First.base() + BANK_DATA.start, &mut info.bank1_header);
        self.read(FlashBank::Second.base() + BANK_DATA.start, &mut info.bank2_header);
        info
    }

    /// Reads bytes; the range is in the flash.
    pub fn read(&mut self, offset: u32, dst: &mut [u8]) {
        self.flash.bus().read_slice(offset, dst);
    }

    /// Writes a sector of the bank that neither runs nor is selected, and compares it. `on_wait` runs again and again
    /// while the chip is busy.
    ///
    /// # Errors
    ///
    /// [`FlashError`]; only [`FlashError::Chip`] leaves the sector changed.
    pub fn write_sector(&mut self, offset: u32, data: &Sector, on_wait: &mut dyn FnMut()) -> Result<(), FlashError> {
        check_sector_writable(offset, self.booted, self.active())?;
        let geometry = self.geometry?;
        Ok(self.flash.erase_and_program_sector(&geometry, offset, data, on_wait)?)
    }

    /// Selects the bank of the next start; `scratch` is overwritten. `on_wait` is that of
    /// [`BankedFlash::write_sector`].
    ///
    /// # Errors
    ///
    /// [`FlashError`]; only [`FlashError::Chip`] leaves the selector changed.
    pub fn switch_bank(
        &mut self,
        target: FlashBank,
        scratch: &mut Sector,
        on_wait: &mut dyn FnMut(),
    ) -> Result<(), FlashError> {
        if !validate_bank_image(self.flash.bus(), target) {
            return Err(FlashError::NoImage);
        }
        let geometry = self.geometry?;
        build_flag_sector(target, scratch);
        Ok(self.flash.erase_and_program_sector(&geometry, SELECTOR_OFFSET, scratch, on_wait)?)
    }

    /// Returns the bus for the tests to look at.
    #[cfg(test)]
    pub(crate) const fn bus(&mut self) -> &mut B {
        self.flash.bus()
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::boxed::Box;

    use pm8011_proto::flash::FlashBank;

    use super::{BankedFlash, FlashError};
    use crate::flash_cfi::FlashProtocol::{self, Amd, Intel};
    use crate::flash_cfi::Sector;
    use crate::flash_cfi::mock::{BOTTOM_BOOT, MockNor, Sectors};

    /// Returns whether the chip can be written.
    fn verdict(chip: MockNor) -> Result<(), FlashError> {
        BankedFlash::new(chip, None).writable_geometry().map(|_| ())
    }

    #[test]
    fn a_chip_whose_sectors_cross_the_banks_is_only_read() {
        const REFUSED: Result<(), FlashError> = Err(FlashError::UnsupportedGeometry);
        type Case<'a> = (&'a str, &'a [Sectors], Result<(), FlashError>);
        let cases: [Case<'_>; 9] = [
            ("boot sectors at the bottom", &BOTTOM_BOOT, Ok(())),
            ("sectors of 64 KiB", &[(128, 0x1_0000)], Ok(())),
            ("sectors of 4 KiB", &[(2048, 0x1000)], Ok(())),
            ("16 MiB", &[(256, 0x1_0000)], Ok(())),
            ("sectors of 128 KiB behind the banks", &[(128, 0x1_0000), (64, 0x2_0000)], Ok(())),
            ("sectors of 128 KiB", &[(64, 0x2_0000)], REFUSED),
            ("one sector of 128 KiB at the end", &[(126, 0x1_0000), (1, 0x2_0000)], REFUSED),
            ("4 MiB", &[(64, 0x1_0000)], REFUSED),
            ("sectors across the windows", &[(1, 0x8000), (127, 0x1_0000), (1, 0x8000)], REFUSED),
        ];
        for (name, sectors, expected) in cases {
            for protocol in [Amd, Intel] {
                assert_eq!(verdict(MockNor::with_sectors(protocol, sectors)), expected, "{name}, {protocol:?}");
            }
        }
        assert_eq!(verdict(MockNor::with_top_boot()), Ok(()));
    }

    #[test]
    fn a_chip_with_other_commands_is_only_read() {
        for (cmdset, expected) in [
            (0x0001, Ok(())),
            (0x0003, Ok(())),
            (0x0000, Err(FlashError::UnknownChip)),
            (0x0102, Err(FlashError::UnknownChip)),
        ] {
            let protocol = FlashProtocol::from_cmdset(cmdset).unwrap_or(Amd);
            let mut chip = MockNor::with_sectors(protocol, &BOTTOM_BOOT);
            chip.cfi.as_mut().unwrap().cmdset = cmdset;
            assert_eq!(verdict(chip), expected, "{cmdset:#x}");
        }
        for (ids, expected) in [((0x00c2, 0x22cb), Ok(())), ((0x0001, 0x227e), Err(FlashError::UnknownChip))] {
            let mut chip = MockNor::new();
            (chip.cfi, chip.ids) = (None, ids);
            assert_eq!(verdict(chip), expected, "no CFI, {ids:x?}");
        }
    }

    #[test]
    fn a_sector_and_the_selector_are_written_on_every_layout() {
        let one: &[u32] = &[0x7f_0000];
        let eight: &[u32] = &[0x7f_0000, 0x7f_2000, 0x7f_4000, 0x7f_6000, 0x7f_8000, 0x7f_a000, 0x7f_c000, 0x7f_e000];
        for (mut chip, erased) in [
            (MockNor::new(), one),
            (MockNor::with_top_boot(), eight),
            (MockNor::with_sectors(Intel, &[(128, 0x1_0000)]), one),
            (MockNor::with_sectors(Amd, &[(256, 0x1_0000)]), one),
        ] {
            chip.flash.fill(0x55);
            chip.put_image(FlashBank::Second);
            chip.flash[0x40_0000] = 1;
            let mut flash = BankedFlash::new(chip, None);
            let mut sector: Box<Sector> = Box::new([0; 0x1_0000]);
            for (index, byte) in sector.iter_mut().enumerate() {
                *byte = (index % 251) as u8;
            }
            let data = sector.clone();
            assert_eq!(flash.write_sector(0x7f_0000, &data, &mut || ()), Ok(()));
            assert_eq!(flash.bus().erased, erased);
            assert!(flash.bus().flash[0x7f_0000..0x80_0000] == data[..], "the sector differs");
            assert_eq!(flash.bus().flash[0x7e_ffff], 0x55);

            assert_eq!(flash.switch_bank(FlashBank::Second, &mut sector, &mut || ()), Ok(()));
            assert_eq!((flash.bus().flash[0x40_0000], flash.bus().flash[0x40_ffff]), (2, 0xfc));
            assert_eq!(flash.bus().erased.last(), Some(&0x40_0000));
            assert_eq!(flash.info().active_bank, 2);
        }
    }

    #[test]
    fn the_bank_of_the_ila_is_believed_before_the_selector() {
        for (handoff, selector, booted) in [
            (Some(FlashBank::First), 2, 1),
            (Some(FlashBank::Second), 0xff, 2),
            (None, 1, 1),
            (None, 2, 2),
            (None, 0xff, 0),
        ] {
            let mut bus = MockNor::new();
            bus.flash[0x40_0000] = selector;
            let info = BankedFlash::new(bus, handoff).info();
            assert_eq!(info.booted_bank, booted, "{handoff:?} {selector}");
        }
    }
}
