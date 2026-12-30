//! The setup of the SAS block: the analog parameters, the tables, the transports and the microcode.

use pm8011_boot::arch::mips;
use pm8011_boot::flash;
use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::{KEY_SAS, TABLE_OFFSET, for_each_streamed_register_write};
use pm8011_pac::addr::{GSM_DEVICE_OFFSET, GSM_IOST, GSM_IOST_CACHED, GSM_IOST_SIZE};
use pm8011_pac::pcie::{QueueId, QueueOp, queue_axi_lo};
use pm8011_pac::periph;
use pm8011_pac::sas::{
    PHY_HOLD, PHY_RATES_SHIFT, PHY_RESET, PhyId, PhyRegisters, PortId, WCS_BUSY, WCS_MODE_LOAD, WCS_MODE_RUN,
};
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::flash::FlashBank;
use pm8011_proto::flash_wcs::{FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FlashWcsError, extract_flash_wcs};
#[cfg(feature = "embedded-wcs")]
use pm8011_proto::sas::WCS_SIZE;

use super::cells::{IOST_HARDWARE_SIZE, ITCT_WORDS, cells, iost_entry, zero_cells};
use super::dump::log_hex_words;
use super::{COMMAND_TIMEOUT_US, Pm8011SasHw, start_of, wait};
use crate::hw::memory::{GSM_IDENTIFY, GSM_ITCT, SasBuffers};
use crate::sas::SasBootConfig;
use crate::sas::boot_config::rx_credit_registers;
use crate::sas::frame::{IDENTIFY_SIZE, identify};
use crate::sas::iost::IOST_COUNT;
use crate::sas::itct::ITCT_COUNT;
use crate::sas::phy::SasHwError;
use crate::sas::wcs::{WcsError, WcsImage};

/// The place of the microcode in the payload. The owner of the board can fill it with the debugger before the start
/// (`docs/recovery-runbook.md`); the zeros here mean that the host has to load it. It takes 2 KiB of the image, so only
/// a build for the debugger has it.
#[cfg(feature = "embedded-wcs")]
// SAFETY: no other symbol of the program has this name, and the section is part of `.data` in the linker script.
#[unsafe(no_mangle)]
#[unsafe(link_section = ".data.wcs")]
static PM8011_WCS: [u8; WCS_SIZE] = [0; WCS_SIZE];

/// PHY SSPA setup word (`P+0x20a0`) written during transport init (`aap2.mem` `0x80341874`, `0x80342344`).
const SSPA_SETUP_20A0: u32 = 0x0020_0000;

/// Where the microcode loaded at startup came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::hw) enum WcsSource {
    /// Supplied in the ELF `.data.wcs` symbol (`--features embedded-wcs`, debugger use).
    #[cfg(feature = "embedded-wcs")]
    Embedded,
    /// Read and CRC-32-verified from the active flash bank at `bank_base + FLASH_WCS_OFFSET`.
    Flash(u32),
}

/// Why startup microcode could not be loaded automatically.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(in crate::hw) enum StartupWcsError {
    /// Table validation failed (ASIC revision, length, or empty table).
    Wcs(WcsError),
    /// Flash WCS package at `offset` failed validation.
    Flash { offset: u32, error: FlashWcsError },
}

impl StartupWcsError {
    /// Appends the specific error reason to a console line.
    pub(in crate::hw) fn describe(&self, line: &mut LineBuf) {
        match *self {
            Self::Wcs(error) => error.describe(line),
            Self::Flash { offset, error } => {
                let reason = match error {
                    FlashWcsError::NotPresent => "not present",
                    FlashWcsError::BadHeader => "bad header",
                    FlashWcsError::MissingRevision => "missing revision",
                    FlashWcsError::BadChecksum => "bad CRC-32",
                };
                line.put_str("flash WCS at 0x").put_hex_u32(offset).put_str(": ").put_str(reason);
            }
        }
    }
}

/// Checks and returns startup microcode: first from the debugger's `PM8011_WCS` (when built with `embedded-wcs`),
/// then from the flash-resident `PM8011WC` package in the running bank.
///
/// # Errors
///
/// Returns the specific [`StartupWcsError`] describing why neither source supplied a valid table.
pub(in crate::hw) fn supplied_wcs(
    revision: Option<AsicRevision>,
    booted_bank: Option<FlashBank>,
) -> Result<(WcsImage, WcsSource), StartupWcsError> {
    #[cfg(feature = "embedded-wcs")]
    {
        // SAFETY: the pointer comes from a static. The read is volatile, so the zeros of the program are not taken for it.
        let supplied = unsafe { (&raw const PM8011_WCS).read_volatile() };
        if let Ok(image) = WcsImage::parse(&supplied, revision) {
            return Ok((image, WcsSource::Embedded));
        }
    }

    let rev_num = match revision {
        Some(AsicRevision::RevB) => 1u8,
        Some(AsicRevision::RevC) => 2u8,
        Some(AsicRevision::RevA) | None => return Err(StartupWcsError::Wcs(WcsError::Revision)),
    };
    let bank_base = booted_bank.map_or(0, FlashBank::base);
    let flash_offset = bank_base + FLASH_WCS_OFFSET;
    let mut pkg = [0u8; FLASH_WCS_PACKAGE_SIZE];
    flash::read(flash_offset, &mut pkg);
    match extract_flash_wcs(&pkg, rev_num) {
        Ok(table) => WcsImage::parse(table, revision)
            .map(|image| (image, WcsSource::Flash(flash_offset)))
            .map_err(StartupWcsError::Wcs),
        Err(error) => Err(StartupWcsError::Flash { offset: flash_offset, error }),
    }
}

impl Pm8011SasHw {
    /// Sets the block up and starts the sequencers; the PHYs stay in reset. The queues of the GSM are set up already.
    /// The analog parameters come from the `boot_cfg` at the offset in the flash and from the table of the SEEPROM, and
    /// `boot_cfg` has the others.
    ///
    /// The order is that of the stock firmware (`aap2.mem` `0x803424f4..0x803425e8`), and it decides who wins: the
    /// overrides of the `boot_cfg` (`0x80352e24`) come before the table of the flash, and that of the SEEPROM is last
    /// (`0x80321094`).
    ///
    /// # Errors
    ///
    /// [`SasHwError::Timeout`] when the memory of the IOST does not keep what is written to it, or when that of a
    /// sequencer does not take the microcode. The setup can be repeated.
    pub(in crate::hw) fn set_up(
        buffers: &SasBuffers,
        wcs: &WcsImage,
        sas_address: u64,
        boot_cfg_offset: u32,
        seeprom_initstring: Option<&[u8]>,
        boot_cfg: &SasBootConfig,
        rx_buffer_depth: u16,
    ) -> Result<(), SasHwError> {
        let logs = &buffers.logs.0;
        // The device writes to the logs: no dirty line may fall on them later.
        mips::dcache_writeback_invalidate_range(start_of(logs), size_of_val(logs) as u32);
        if let Some(overrides) = &boot_cfg.sspl_overrides {
            for phy in PhyId::ALL {
                let registers = periph::sas_phy(phy);
                registers.setup_1004.write(overrides.setup_1004);
                registers.snw_window.write(overrides.setup_107c);
            }
        }
        for phy in PhyId::ALL {
            let registers = periph::sas_phy(phy);
            registers.sspa_status2.write(0x1_0000);
            registers.setup_1070.modify(|setup| setup | 1);
        }
        let table = boot_cfg_offset + TABLE_OFFSET;
        apply_initstring(&mut |offset, dst| flash::read(table + offset, dst));
        if let Some(table) = seeprom_initstring {
            apply_initstring(&mut |offset, dst| read_table(table, offset, dst));
        }

        let (global, hsst) = (periph::sas(), periph::hsst());
        global.setup.write(0x1000_0000);
        clear(GSM_ITCT, ITCT_COUNT * ITCT_WORDS);
        for index in 0..IOST_COUNT as u16 {
            if let Some(cells) = periph::iost_entry(index) {
                zero_cells(cells);
            }
        }
        mips::dcache_writeback_invalidate_range(GSM_IOST_CACHED, GSM_IOST_SIZE);
        check_iost_memory()?;
        for phy in PhyId::ALL {
            let registers = periph::sas_phy(phy);
            // All rates and both resets, `0x7280` (`aap2.mem` `0x80341d20`). `start_phy` ends `PHY_HOLD`.
            registers.control.modify(|control| control | (0x7 << PHY_RATES_SHIFT) | PHY_HOLD | PHY_RESET);
            registers.setup_1004.modify(|setup| setup | 0x0100_0008);
            registers.sspa_setup_209c.modify(|setup| setup | 0x1fe0_0000);
        }
        hsst.queue_040.write(queue_axi_lo(QueueId::sas_send(PortId::ALL[0]), QueueOp::Free) >> 3);
        hsst.itct_base.write(device_index(GSM_ITCT));
        hsst.iost_base.write(device_index(GSM_IOST));
        for port in &hsst.phy_port {
            port.write(0);
        }
        global.setup_008.write(0x0020_0020);
        global.setup_0b8.write(0x1_0000);
        global.setup_010.modify(|setup| (setup & !0x00ff_0000) | 0x0032_0000);
        let (rx_credit_layout, rx_credit_count) = rx_credit_registers(rx_buffer_depth, PhyId::ALL.len() as u16);
        for phy in PhyId::ALL {
            set_transport_up(phy, sas_address, boot_cfg, rx_credit_layout, rx_credit_count);
        }
        global.setup.write(0);
        for phy in PhyId::ALL {
            load_wcs(periph::sas_phy(phy), wcs)?;
        }
        Ok(())
    }
}

/// Writes the records of a table for the analog part of the PHYs. The filter of the addresses is in the PAC.
///
/// `read_at` is a trait object, so that the tables of the flash and of the SEEPROM share one copy of the walk.
fn apply_initstring(read_at: &mut dyn FnMut(u32, &mut [u8])) {
    for_each_streamed_register_write(read_at, KEY_SAS, &mut |write| {
        if let Some(register) = periph::sas_parameter(write.address) {
            register.write(write.value);
        }
    });
}

/// Reads a piece of a table in the memory. A piece that is not whole is all zeros: a header of zeros ends the table,
/// and a pair of zeros names no register.
fn read_table(table: &[u8], offset: u32, dst: &mut [u8]) {
    match table.get(offset as usize..).and_then(|rest| rest.get(..dst.len())) {
        Some(piece) => dst.copy_from_slice(piece),
        None => dst.fill(0),
    }
}

/// Sets up the transport of a PHY and the frame it introduces itself with.
fn set_transport_up(
    phy: PhyId,
    sas_address: u64,
    boot_cfg: &SasBootConfig,
    rx_credit_layout: u32,
    rx_credit_count: u32,
) {
    let frame_offset = GSM_IDENTIFY + u32::from(phy.number()) * IDENTIFY_SIZE as u32;
    for (cell, word) in cells(frame_offset, IDENTIFY_SIZE / 4).iter().zip(words(&identify(sas_address, phy))) {
        cell.write(word);
    }
    let registers = periph::sas_phy(phy);
    registers.transport_setup_304c.modify(|setup| setup | 0x101b);
    registers.transport_setup_3010.write(u32::MAX);
    registers.transport_setup_3014.write(9);
    registers.identify_address.write(device_index(frame_offset));
    registers.sas_address_lo.write(sas_address as u32);
    registers.sas_address_hi.write((sas_address >> 32) as u32);
    registers.transport_setup_3004.write(0x7_0000);
    registers.descriptor_layout.write(rx_credit_layout);
    registers.descriptor_count.write(rx_credit_count);
    registers.transport_setup_3054.write(4);
    registers.transport_setup_302c.write(1);
    registers.transport_setup_3034.write(0x00ff_ffff);
    registers.transport_setup_30b8.write(u32::from(boot_cfg.transport_30b8));
    registers.sspa_setup_209c.modify(|setup| setup | 0x5_0000);
    registers.sspa_setup_20a0.write(SSPA_SETUP_20A0);
    registers.transport_setup_30bc.modify(|setup| setup | 0x8304_0080);
    registers.transport_setup_3058.write(0);
    registers.sata_itct.write(0);
    registers.transport_setup_30b4.write(0x19);
}

/// Loads the microcode of a PHY and starts its sequencer.
fn load_wcs(registers: &PhyRegisters, wcs: &WcsImage) -> Result<(), SasHwError> {
    let set_address = |address: u32| {
        registers.wcs_address.write(WCS_BUSY | address);
        wait("wcs addr", COMMAND_TIMEOUT_US, &mut || registers.wcs_address.read() & WCS_BUSY == 0)
    };
    registers.transport_control.write(0);
    registers.wcs_mode.write(WCS_MODE_LOAD);
    for (address, word) in (0..).zip(wcs.words()) {
        set_address(address)?;
        registers.wcs_data.write(WCS_BUSY | word);
        wait("wcs data", COMMAND_TIMEOUT_US, &mut || registers.wcs_data.read() & WCS_BUSY == 0)?;
    }
    registers.transport_control.write(0);
    set_address(0)?;
    registers.wcs_mode.write(WCS_MODE_RUN);
    Ok(())
}

/// Checks on the entry 0, which no command uses, that the memory of the IOST keeps what is written to it.
fn check_iost_memory() -> Result<(), SasHwError> {
    const PATTERN: [u32; 2] = [0xf00c_a55a, 0x1234_5678];
    let (address, cells) = iost_entry(0).ok_or(SasHwError::NoSlot)?;
    for (cell, &word) in cells.iter().zip(&PATTERN) {
        cell.write(word);
    }
    // The line leaves the cache, so the words are read from the memory.
    mips::dcache_writeback_invalidate_range(address, IOST_HARDWARE_SIZE);
    let readback = [cells[0].read(), cells[1].read()];
    zero_cells(&cells[..PATTERN.len()]);
    mips::dcache_writeback_invalidate_range(address, IOST_HARDWARE_SIZE);
    if readback == PATTERN {
        return Ok(());
    }
    log_hex_words("IOST fail ", 0, &readback);
    Err(SasHwError::Timeout("iost mem"))
}

fn clear(offset: u32, count: usize) {
    zero_cells(cells(offset, count));
}

/// Returns the address of an offset in the GSM as the devices take it, in units of 8 bytes.
const fn device_index(offset: u32) -> u32 {
    (GSM_DEVICE_OFFSET + offset) >> 3
}

/// Returns the little-endian words of whole bytes.
fn words(bytes: &[u8]) -> impl Iterator<Item = u32> {
    bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word))
}
