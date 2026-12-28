//! The bring-up of the DDR2.
//!
//! The sequence is that of the ILA (`0xbfc07fd0`), described in `docs/firmware-architecture.md`. The register values
//! come from [`crate::dmc`] and [`crate::ddr_phy`]. Success is claimed only for memory that passed the self-test of the
//! controller, was filled by the DMA engine and returned the pattern to the CPU.

use core::fmt;
use core::ptr;

use pm8011_pac::ddr::{
    BIST_ENABLE, BIST_PASSED, BIST_SIZE_FULL, BIST_SIZE_MASK, BIST_START, CONTROLLER_START, DISABLE_018, PHY_DISABLE,
    STATUS_CLEAR_ALL, STATUS_DLL_UNLOCKED, STATUS_ERRORS, STATUS_READY, extension, word,
};
use pm8011_pac::mbic::CoreId;
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::spc::{DDR_CLOCK_MASK, RESET_BEFORE_DDR};
use pm8011_pac::{addr, periph};

use crate::ddr_phy::DdrPhyConfig;
use crate::dmc::{DmcConfig, DmcError};
use crate::overrides::{INITSTRING_MAGIC, KEY_DDR, TABLE_OFFSET, for_each_register_write};
use crate::spd::{DdrTimingPlan, SPD_SIZE, SpdDdr2};
use crate::transfer::Device;
use crate::twi::{self, TwiError};
use crate::{dqs, exception, flash, mbic, time};

/// The pause between two steps, `+0x1b0` of the configuration of the ILA.
const SETTLE_US: u32 = 10;
/// The pause from the start of the controller to the first test.
const START_US: u32 = 5_000;
/// The time limit of the self-test; the ILA waits as long.
const SELF_TEST_TIMEOUT_US: u32 = 125_000;
/// The part of the correction table that is read; the stock one has 0x208 bytes.
const CORRECTIONS_SIZE: usize = 0x400;
/// How much of the module is filled and checked: what the linker script reserves.
const USED_MIB: u32 = 256;
/// The distance between the words that are read back.
const VERIFY_STEP: u32 = 0x8_0000;
/// The word that fills the memory; not zero, so that memory that reads as zero is no success.
const FILL_PATTERN: u32 = 0x5aa5_c33c;

/// Why there is no DDR2.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DdrError {
    /// The board has no memory module, or none answers.
    NoDimm,
    /// The SPD of the module was not read.
    Spd(TwiError),
    /// The controller has no setting for the module.
    Config(DmcError),
    /// The self-test did not end in time; the value is the status.
    SelfTestTimeout(u32),
    /// The DLL has no lock; the value is the status.
    DllUnlocked(u32),
    /// The training found no delay at which a lane works.
    NoWindow {
        /// The set of delays, 0 or 1.
        set: usize,
        /// The lane; 8 is the one for ECC.
        lane: usize,
    },
    /// The training found no delay at which all lanes work, or the self-test fails after it.
    Training,
    /// The DMA engine did not finish the fill.
    FillTimeout,
    /// The memory does not return what was written.
    Verify {
        /// The physical address.
        address: u32,
        /// The word that was read.
        read: u32,
    },
}

impl fmt::Display for DdrError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoDimm => write!(f, "no memory module"),
            Self::Spd(error) => write!(f, "the SPD was not read: {error}"),
            Self::Config(error) => write!(f, "{error}"),
            Self::SelfTestTimeout(status) => write!(f, "the self-test did not end, status {status:#010x}"),
            Self::DllUnlocked(status) => write!(f, "the DLL is not locked, status {status:#010x}"),
            Self::NoWindow { set, lane } => write!(f, "no delay works for lane {lane} of set {set}"),
            Self::Training => write!(f, "the training found no working delays"),
            Self::FillTimeout => write!(f, "the fill did not end"),
            Self::Verify { address, read } => write!(f, "wrong data {read:#010x} at {address:#010x}"),
        }
    }
}

impl core::error::Error for DdrError {}

/// Reads the SPD of the module at the place the `boot_cfg` names.
///
/// # Errors
///
/// [`DdrError::NoDimm`] when the `boot_cfg` has no module or nothing answers there; otherwise [`DdrError::Spd`].
pub fn read_spd(module: Option<Device>) -> Result<[u8; SPD_SIZE], DdrError> {
    twi::read_spd(module.ok_or(DdrError::NoDimm)?).map_err(|error| match error {
        TwiError::NoAcknowledge => DdrError::NoDimm,
        error => DdrError::Spd(error),
    })
}

/// Brings the DDR2 up, fills it and checks it; returns the size in MiB that is usable.
///
/// The delays of the PHY are those of the ILA. Only when the self-test fails with them, [`train_dqs`] looks for others:
/// the stock firmware skips its training as well, because its `initstring` has no parameters for it.
///
/// # Errors
///
/// The step that failed; the DDR2 must not be used then.
pub fn init_ddr2(spd: &SpdDdr2, plan: &DdrTimingPlan) -> Result<u32, DdrError> {
    let config = DmcConfig::from_spd(spd, plan).map_err(DdrError::Config)?;
    reset();
    let clock = plan.clock as u32;
    periph::spc().ddr_clock.modify(|value| (value & !DDR_CLOCK_MASK) | clock);
    load_controller(&config);
    load_phy(&DdrPhyConfig::from_spd(spd, plan));
    correct_for_board();

    let controller = periph::ddr_controller();
    controller.words[word::START].modify(|value| value | CONTROLLER_START);
    time::udelay(SETTLE_US);
    let running = config.after_start();
    controller.words[word::TERMINATION].write(running.words()[word::TERMINATION]);
    controller.extension[extension::TERMINATION_148].write(running.extension()[extension::TERMINATION_148]);
    time::udelay(START_US);

    exception::install_ddr_training_trap();
    let tested = self_test().and_then(|passed| if passed { Ok(()) } else { train_dqs() });
    exception::install_vectors();
    tested?;

    let size_mib = spd.size_mib().min(USED_MIB);
    fill_and_verify(size_mib << 20)?;
    Ok(size_mib)
}

/// Turns the unused DDR2 interface off, as the ILA does in the ZMR mode.
pub fn disable() {
    reset();
    periph::ddr_phy().parameters_000[0].modify(|value| value | PHY_DISABLE);
    periph::ddr_controller().words[word::SETUP_018].modify(|value| value | DISABLE_018);
}

/// Releases the blocks from reset and stops the controller.
fn reset() {
    periph::spc().reset.write(RESET_BEFORE_DDR);
    time::udelay(SETTLE_US);
    periph::ddr_controller().words[word::START].modify(|value| value & !CONTROLLER_START);
}

/// Writes the parameters of the controller in the order of the ILA (`0xbfc0ac04`); the controller stays stopped.
fn load_controller(config: &DmcConfig) {
    let controller = periph::ddr_controller();
    for (index, (register, value)) in controller.words.iter().zip(config.words()).enumerate() {
        if index == word::AFTER_MODE_138 {
            controller.extension[extension::MODE_138].write(config.mode_138_during_load());
        }
        register.write(*value);
    }
    for (register, value) in controller.extension.iter().zip(config.extension()) {
        register.write(*value);
    }
}

/// Writes the parameters and the delays of the PHY.
fn load_phy(config: &DdrPhyConfig) {
    let phy = periph::ddr_phy();
    let low = phy.parameters_000.iter().chain(&phy.parameters_014);
    let high = phy.parameters_020.iter().chain(&phy.parameters_0a0);
    for (register, value) in low.chain(high).zip(config.parameters) {
        register.write(value);
    }
    write_delays(&config.lane_delays);
}

/// Applies the corrections of the board from the flash, if there is a valid table; other registers are left alone.
///
/// The ILA looks for records with the revision of the module as the key too. The stock table has none for the DDR2,
/// and small keys belong to the SAS there, so only [`KEY_DDR`] is used.
fn correct_for_board() {
    let mut magic = [0; 8];
    flash::read(flash::BOOT_CFG, &mut magic);
    if !magic.starts_with(&INITSTRING_MAGIC) {
        return;
    }
    let mut table = [0; CORRECTIONS_SIZE];
    flash::read(flash::BOOT_CFG + TABLE_OFFSET, &mut table);
    for_each_register_write(&table, KEY_DDR, &mut |write| {
        if let Some(register) = periph::ddr_parameter(write.address) {
            register.write(write.value);
        }
    });
}

/// Runs the self-test of the controller (`0xbfc0838c`) and returns whether the memory passed; its data is lost.
///
/// An error is a fault that no other delay repairs.
fn self_test() -> Result<bool, DdrError> {
    let controller = periph::ddr_controller();
    let words = &controller.words;
    clear_status();
    controller.bist_0a4.write(0);
    controller.bist_0a8.write(0);
    time::udelay(SETTLE_US);
    let before = words[word::BIST].read() & !BIST_START;
    words[word::BIST].write(before | BIST_ENABLE);
    time::udelay(SETTLE_US);
    words[word::BIST_SIZE].modify(|value| (value & !BIST_SIZE_MASK) | BIST_SIZE_FULL);
    time::udelay(SETTLE_US);
    words[word::BIST].write(before | BIST_ENABLE | BIST_START);
    time::udelay(SETTLE_US);

    let ended = time::wait_until(SELF_TEST_TIMEOUT_US, || words[word::STATUS].read() & STATUS_READY != 0);
    let status = words[word::STATUS].read();
    let passed = words[word::BIST_RESULT].read() & BIST_PASSED != 0;
    words[word::BIST].write(before);
    clear_status();
    if status & STATUS_DLL_UNLOCKED != 0 {
        return Err(DdrError::DllUnlocked(status));
    }
    if !ended {
        return Err(DdrError::SelfTestTimeout(status));
    }
    Ok(passed && status & STATUS_ERRORS == 0)
}

/// Clears the status; the same register has a timing parameter, which stays.
fn clear_status() {
    periph::ddr_controller().words[word::STATUS_CLEAR].modify(|value| value | STATUS_CLEAR_ALL);
}

/// Finds the delays of the DQS lanes with the self-test (`0xbfc091b4`): first one shift for all lanes, so that the test
/// passes at all, then the middle of the window of each lane.
///
/// The first step is not in the ILA. The controller runs with loaded parameters, and its memory has no data.
///
/// # Errors
///
/// The fault, with the delays as they were.
pub fn train_dqs() -> Result<(), DdrError> {
    let before = delay_registers().map(|set| set.each_ref().map(ReadWrite::read));
    let trained = without_interrupts(|| find_delays(&before));
    if trained.is_err() {
        write_delays(&before);
        time::udelay(SETTLE_US);
    }
    trained
}

/// Runs a function while no core gets the requests of another one or the interrupts 0 to 31, as the ILA does during the
/// training.
fn without_interrupts<T>(run: impl FnOnce() -> T) -> T {
    let masked = [CoreId::Iop, CoreId::Aap1, CoreId::Aap2].map(|core| {
        let mbic = periph::mbic_of(core);
        [&mbic.ipi_request, &mbic.irq_enable[0]].map(|register| (register, register.read()))
    });
    for (register, _) in masked.as_flattened() {
        register.write(0);
    }
    let result = run();
    for (register, value) in masked.as_flattened() {
        register.write(*value);
    }
    result
}

/// The values of the delay registers: two sets of nine lanes.
type Delays = [[u32; 9]; 2];

/// Searches from the given delays on and leaves the best ones in the PHY.
fn find_delays(before: &Delays) -> Result<(), DdrError> {
    let shift_all = |shift| before.map(|set| set.map(|delay| dqs::shifted(delay, phy_state(), shift)));
    let common = dqs::search(|shift| {
        write_delays(&shift_all(shift));
        time::udelay(SETTLE_US);
        self_test()
    })?;
    let start = shift_all(common.ok_or(DdrError::Training)?.centre());
    write_delays(&start);

    let mut trained = start;
    for (set, registers) in delay_registers().into_iter().enumerate() {
        for (lane, register) in registers.iter().enumerate() {
            let own = start[set][lane];
            let window = dqs::search(|shift| {
                register.write(dqs::shifted(own, phy_state(), shift));
                time::udelay(SETTLE_US);
                self_test()
            });
            register.write(own);
            time::udelay(SETTLE_US);
            let centre = window?.ok_or(DdrError::NoWindow { set, lane })?.centre();
            let state = phy_state();
            trained[set][lane] = dqs::trained(dqs::delay(own, state) + centre, state, dqs::SKEW[set][lane]);
        }
    }
    write_delays(&trained);
    time::udelay(SETTLE_US);
    if self_test()? { Ok(()) } else { Err(DdrError::Training) }
}

/// Returns the state of the PHY, on which the meaning of a delay depends.
fn phy_state() -> u32 {
    periph::ddr_phy().state.read()
}

/// Returns the delay registers: two sets of nine lanes.
fn delay_registers() -> [&'static [ReadWrite<u32>; 9]; 2] {
    let phy = periph::ddr_phy();
    [&phy.lane_delay_0b4, &phy.lane_delay_0d8]
}

fn write_delays(delays: &Delays) {
    for (registers, delays) in delay_registers().into_iter().zip(delays) {
        for (register, delay) in registers.iter().zip(delays) {
            register.write(*delay);
        }
    }
}

/// Writes all of the memory, which also makes its ECC valid, and reads samples back past the cache.
fn fill_and_verify(length: u32) -> Result<(), DdrError> {
    if !mbic::dma_fill(addr::DDR2_PHYS, length, FILL_PATTERN) {
        return Err(DdrError::FillTimeout);
    }
    // The first and the last word of every chunk.
    let samples = (0..length).step_by(VERIFY_STEP as usize).flat_map(|chunk| [chunk, chunk + VERIFY_STEP - 4]);
    for offset in samples {
        let address = addr::DDR2_PHYS + offset;
        let read = read_uncached(address);
        if read != FILL_PATTERN {
            return Err(DdrError::Verify { address, read });
        }
    }
    Ok(())
}

/// Reads a word of the DDR2 through kseg1, which maps the first 512 MiB; the address wraps around there.
#[allow(unsafe_code)]
fn read_uncached(address: u32) -> u32 {
    let mapped = addr::DDR2_UNCACHED + (address & 0x1fff_fffc);
    // SAFETY: the address is aligned and in kseg1, and the caller passes addresses of the DDR2, where a read has no
    // side effect. `link.x` places nothing in the DDR2, so no reference to it exists.
    unsafe { ptr::read_volatile(mapped as usize as *const u32) }
}
