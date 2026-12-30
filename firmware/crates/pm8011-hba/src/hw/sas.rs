//! The SAS block behind [`SasHw`]: its setup, the PHYs, the microcode and the queues of the sequencer.
//!
//! Source: `re/registers/pm8011-sas-phy.md`, 5.7 to 5.12 and 7. Every wait has a limit. What the stock firmware does
//! and this module does not: the adaptation of the receiver (DFE).

// The place of the microcode is read as the debugger leaves it, and the lines of a buffer are dropped without a
// write-back.
#![allow(unsafe_code)]

use pm8011_boot::arch::mips;
use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::{KEY_SAS, TABLE_OFFSET, for_each_streamed_register_write};
use pm8011_boot::{flash, time};
use pm8011_pac::addr::{GSM_DEVICE_OFFSET, GSM_IOST, GSM_IOST_CACHED, GSM_IOST_SIZE, GSM_IOST_STRIDE};
use pm8011_pac::mmio::ReadWrite;
use pm8011_pac::pcie::{QUEUE_EMPTY, QueueId, QueueOp, SG_COMMAND_BUSY, queue_axi_lo};
use pm8011_pac::periph;
use pm8011_pac::sas::{
    BDMA_IN_FLIGHT, BDMA_PAUSE, EVENT_ACCEPT_CLEAR, EVENT_DFE, EVENT_HOTPLUG_TIMEOUT, EVENT_LINK_LOST, EVENT_SIGNAL,
    IOST_FLUSH, LINK_READY, PHY_HOLD, PHY_RATES_SHIFT, PHY_RESET, PhyId, PhyRegisters, PortId, SERDES_POWER_DOWN,
    SSPA_BROADCAST, SSPA_EXPANDER_EVENTS, SSPA_STATUS2_OTHER, WCS_BUSY, WCS_MODE_LOAD, WCS_MODE_RUN,
};
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::flash::FlashBank;
use pm8011_proto::flash_wcs::{FLASH_WCS_OFFSET, FLASH_WCS_PACKAGE_SIZE, FlashWcsError, extract_flash_wcs};
use pm8011_proto::sas::LinkRate;
#[cfg(feature = "embedded-wcs")]
use pm8011_proto::sas::WCS_SIZE;

use super::log;
use super::memory::{Aligned, GSM_IDENTIFY, GSM_ITCT, ListTables, NcqLogs, SMP_TX_BODY_SIZE, SasBuffers};
use crate::gsm_queues::{ELEMENT_MASK, QueuePlan, read_descriptor_queue, sas_element_offset};
use crate::sas::SasBootConfig;
use crate::sas::boot_config::rx_credit_registers;
use crate::sas::frame::{
    FrameHeader, FramePayload, IDENTIFY_SIZE, NCQ_LOG_SIZE, ReceivedFrame, RxFrameKind, Slot, identify,
};
use crate::sas::iost::{IOST_COUNT, IostEntry, IostTag, SPACE_MASK, SPACE_WORD, TRANSFERRED_WORD};
use crate::sas::itct::{ITCT_COUNT, ItctEntry, ItctTag, RECOVERY};
use crate::sas::phy::{LinkEvents, PhyCounters, SasHw, SasHwError, StuckSlot};
use crate::sas::sgl::{SglList, bst_entry};
use crate::sas::wcs::{WcsError, WcsImage};

/// The place of the microcode in the payload. The owner of the board can fill it with the debugger before the start
/// (`docs/recovery-runbook.md`); the zeros here mean that the host has to load it. It takes 2 KiB of the image, so only
/// a build for the debugger has it.
#[cfg(feature = "embedded-wcs")]
// SAFETY: no other symbol of the program has this name, and the section is part of `.data` in the linker script.
#[unsafe(no_mangle)]
#[unsafe(link_section = ".data.wcs")]
static PM8011_WCS: [u8; WCS_SIZE] = [0; WCS_SIZE];

/// The limit for a register to follow a command.
const COMMAND_TIMEOUT_US: u32 = 10_000;
/// The limit for the transfers of a PHY to end after it was stopped.
const STOP_TIMEOUT_US: u32 = 50_000;
/// The limit for the transfers of a PHY that go on after a pause.
const PAUSE_TIMEOUT_US: u32 = 5_000;
/// How long the link may stay up after a HARD_RESET.
const HARD_RESET_TIMEOUT_US: u32 = 10_000;
/// PHY SSPA setup word (`P+0x20a0`) written during transport init (`aap2.mem` `0x80341874`, `0x80342344`).
const SSPA_SETUP_20A0: u32 = 0x0020_0000;
/// The bit of `sequencer_index` that starts a read of a state machine and is set while it runs.
const SEQUENCER_READ: u32 = 1 << 8;
/// The number of slots in the ring of the frames to send.
const SEND_SLOTS: usize = 0x20;
/// The number of words in an entry of the ITCT.
const ITCT_WORDS: usize = size_of::<ItctEntry>() / 4;
/// The number of words in the slot of a data descriptor.
const DESCRIPTOR_WORDS: usize = 8;
/// The number of the word with the tag of the command in the slot of a data descriptor.
const DESCRIPTOR_TAG_WORD: usize = 6;
/// The size in bytes of the half of an IOST entry that the hardware reads and writes: one line of the data cache.
const IOST_HARDWARE_SIZE: u32 = size_of::<IostEntry>() as u32;

/// Where the microcode loaded at startup came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum WcsSource {
    /// Supplied in the ELF `.data.wcs` symbol (`--features embedded-wcs`, debugger use).
    #[cfg(feature = "embedded-wcs")]
    Embedded,
    /// Read and CRC-32-verified from the active flash bank at `bank_base + FLASH_WCS_OFFSET`.
    Flash(u32),
}

/// Why startup microcode could not be loaded automatically.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum StartupWcsError {
    /// Table validation failed (ASIC revision, length, or empty table).
    Wcs(WcsError),
    /// Flash WCS package at `offset` failed validation.
    Flash { offset: u32, error: FlashWcsError },
}

impl StartupWcsError {
    /// Appends the specific error reason to a console line.
    pub(super) fn describe(&self, line: &mut LineBuf) {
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
pub(super) fn supplied_wcs(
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

/// The SAS block and the memory in the DDR2 that it works with.
pub(super) struct Pm8011SasHw {
    plan: QueuePlan,
    lists: &'static mut ListTables,
    logs: &'static mut NcqLogs,
    smp_tx: &'static mut Aligned<[u8; SMP_TX_BODY_SIZE]>,
    asic_rev: u8,
}

impl Pm8011SasHw {
    /// Returns the block after [`Pm8011SasHw::set_up`] has succeeded with the same buffers.
    pub(super) const fn new(plan: QueuePlan, buffers: &'static mut SasBuffers, asic_rev: u8) -> Self {
        let SasBuffers { lists, logs, smp_tx } = buffers;
        Self { plan, lists, logs, smp_tx, asic_rev }
    }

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
    pub(super) fn set_up(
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
                registers.setup_107c.write(overrides.setup_107c);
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

    /// Returns the offset in the GSM of an element that a queue has given out. One that is not of this queue is logged
    /// and must not get into any queue: the hardware would write to memory that is not its own.
    fn element_offset(&self, queue: QueueId, element: u32) -> Option<u32> {
        let offset = sas_element_offset(&self.plan, queue, element);
        if offset.is_none() {
            log_pair("GSM: foreign element, q=0x", u32::from(queue.number()), " el=0x", element);
        }
        offset
    }
}

/// Logs two hexadecimal numbers with their labels.
#[inline(never)]
fn log_pair(first_label: &str, first: u32, second_label: &str, second: u32) {
    log::event(LineBuf::new().put_hex_field(first_label, first).put_hex_field(second_label, second));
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

impl SasHw for Pm8011SasHw {
    fn start_phy(&mut self, phy: PhyId, rates: u8) {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD | PHY_RESET);
        periph::serdes(phy).power.modify(|power| power & !SERDES_POWER_DOWN);
        registers.event_mask.write(0);
        registers.sspa_mask1.write(0);
        registers.sspa_setup_2024.write(0);
        registers.sspa_mask2.write(0);
        // The events from before the start.
        registers.event_status.write(0x8000_040c);
        registers.event_status.write(0x4000_0600);
        let rates = u32::from(rates & 0x7) << PHY_RATES_SHIFT;
        registers.control.modify(|control| (control & !(0x7 << PHY_RATES_SHIFT)) | rates);
        registers.event_mask.write(0x404);
        registers.event_mask.modify(|mask| mask | 0x4000_0600);
        registers.control.modify(|control| control & !PHY_HOLD);
    }

    fn restart_oob(&mut self, phy: PhyId, rates: u8) {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD);
        let rates = u32::from(rates & 0x7) << PHY_RATES_SHIFT;
        registers.control.modify(|control| (control & !(0x7 << PHY_RATES_SHIFT)) | rates);
        registers.event_status.write(0x404);
        registers.event_status.write(0x4000_0600);
        registers.control.modify(|control| control & !PHY_HOLD);
    }

    fn stop_phy(&mut self, phy: PhyId) -> Result<(), SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.control.modify(|control| control | PHY_HOLD);
        // The write is posted: without the barrier the state below may still be the one from before the reset.
        mips::sync();
        wait("phy stop", STOP_TIMEOUT_US, &mut || registers.bdma_state.read() & BDMA_IN_FLIGHT == 0)
    }

    fn poll_stop_phy(&mut self, phy: PhyId) -> bool {
        periph::sas_phy(phy).bdma_state.read() & BDMA_IN_FLIGHT == 0
    }

    fn is_bdma_idle(&mut self, phy: PhyId) -> bool {
        periph::sas_phy(phy).bdma_state.read() & BDMA_IN_FLIGHT == 0
    }

    fn pause_phy_bdma(&mut self, phy: PhyId) -> bool {
        let state = &periph::sas_phy(phy).bdma_state;
        state.modify(|value| value | BDMA_PAUSE);
        mips::sync();
        time::wait_until(PAUSE_TIMEOUT_US, || state.read() & BDMA_IN_FLIGHT == 0)
    }

    fn resume_phy_bdma(&mut self, phy: PhyId) {
        periph::sas_phy(phy).bdma_state.modify(|value| value & !BDMA_PAUSE);
        mips::sync();
    }

    fn send_hard_reset(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.sspa_send.modify(|send| send | 0x401);
        registers.sspa_send.modify(|send| send | 0x100);
        // The PHY is stopped next, whether the link has gone down or not.
        let _ = time::wait_until(HARD_RESET_TIMEOUT_US, || registers.link_status.read() & LINK_READY == 0);
    }

    fn take_link_events(&mut self, phy: PhyId) -> LinkEvents {
        let registers = periph::sas_phy(phy);
        // Nobody adapts the receiver, but its events are cleared as well: they are in the mask and would stay for ever.
        // Bit 31 does stay, up to the next `accept_link`: its meaning is not established, and the diagnosis shows it.
        let seen = registers.event_status.read() & (EVENT_LINK_LOST | EVENT_SIGNAL | EVENT_HOTPLUG_TIMEOUT | EVENT_DFE);
        if seen != 0 {
            registers.event_status.write(seen);
        }
        let sspa1 = registers.sspa_status1.read() & SSPA_EXPANDER_EVENTS;
        if sspa1 != 0 {
            registers.sspa_status1.write(sspa1);
        }
        let sspa2 = registers.sspa_status2.read() & (SSPA_BROADCAST | SSPA_STATUS2_OTHER);
        if sspa2 != 0 {
            registers.sspa_status2.write(sspa2);
        }
        LinkEvents {
            is_lost: seen & EVENT_LINK_LOST != 0,
            has_signal: seen & EVENT_SIGNAL != 0,
            has_broadcast: sspa2 & SSPA_BROADCAST != 0,
        }
    }

    fn poll_link_rate(&mut self, phy: PhyId) -> Option<LinkRate> {
        use pm8011_pac::sas::LinkRate as Negotiated;

        let registers = periph::sas_phy(phy);
        if registers.link_status.read() & LINK_READY == 0 {
            return None;
        }
        Some(match Negotiated::from_register(registers.link_rate.read())? {
            Negotiated::Gen1 => LinkRate::Gen1,
            Negotiated::Gen2 => LinkRate::Gen2,
            Negotiated::Gen3 => LinkRate::Gen3,
        })
    }

    fn accept_link(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.event_status.write(EVENT_ACCEPT_CLEAR);
        registers.link_timer.modify(|timer| (timer & 0xffff) | (0x12c << 16));
        // Both events that were cleared, not the loss of the link alone (in `aap2.mem` `0x80346e70..0x803470a4`).
        registers.event_mask.modify(|mask| (mask & !EVENT_HOTPLUG_TIMEOUT) | EVENT_ACCEPT_CLEAR);
        registers.sspa_mask2.write(0x9_0000);
        registers.control.modify(|control| control & !PHY_RESET);
    }

    fn enable_expander_events(&mut self, phy: PhyId) {
        if self.asic_rev >= 2 {
            let registers = periph::sas_phy(phy);
            registers.sspa_status1.write(SSPA_EXPANDER_EVENTS);
            registers.sspa_mask1.write(SSPA_EXPANDER_EVENTS);
        }
    }

    fn counters(&mut self, phy: PhyId) -> Result<PhyCounters, SasHwError> {
        let registers = periph::sas_phy(phy);
        registers.counter_latch.write(0);
        latch_counters(registers)?;
        Ok(PhyCounters {
            invalid_dwords: registers.invalid_dword_count.read(),
            disparity_errors: registers.disparity_error_count.read(),
            sync_losses: registers.loss_of_sync_count.read(),
            failed_resets: registers.reset_failed_count.read(),
        })
    }

    fn clear_counters(&mut self, phy: PhyId) {
        let registers = periph::sas_phy(phy);
        registers.counter_latch.write(2);
        // Counters that were not cleared are seen in the next `PHY_INFO`.
        let _ = latch_counters(registers);
    }

    fn install_itct(&mut self, tag: ItctTag, entry: &ItctEntry) {
        let place = itct_cells(tag);
        for (cell, word) in place.iter().zip(entry.words()).rev() {
            // The first word comes last: it makes the entry valid.
            cell.write(*word);
        }
        mips::sync();
    }

    fn remove_itct(&mut self, tag: ItctTag) {
        for cell in itct_cells(tag) {
            cell.write(0);
        }
        mips::sync();
    }

    fn bind_phy_port(&mut self, phy: PhyId, port: PortId, sata_itct: Option<ItctTag>) {
        let sata_tag = sata_itct.map_or(0, |tag| u32::from(tag.raw()));
        periph::sas_phy(phy).sata_itct.write(sata_tag);
        periph::hsst().phy_port[usize::from(phy.number())].write(1 << port.number());
        mips::sync();
    }

    fn unbind_phy_port(&mut self, phy: PhyId) {
        self.release_connection(phy);
        periph::hsst().phy_port[usize::from(phy.number())].write(0);
        periph::sas_phy(phy).sata_itct.write(0);
        mips::sync();
    }

    fn drain_port_queue(&mut self, port: PortId) {
        let queue = QueueId::sas_send(port);
        for _ in 0..SEND_SLOTS {
            let element = periph::gsm_queue(queue, QueueOp::Post).read();
            if element == QUEUE_EMPTY {
                break;
            }
            periph::gsm_queue(queue, QueueOp::Free).write(element);
        }
    }

    fn set_recovery(&mut self, tag: ItctTag, is_on: bool) {
        if let Some(cell) = itct_cells(tag).get(ItctEntry::QUEUE_WORD) {
            cell.write(if is_on { RECOVERY } else { 0 });
        }
        mips::sync();
    }

    fn release_connection(&mut self, phy: PhyId) {
        periph::sas_phy(phy).current_itct.write(1);
    }

    fn write_iost(&mut self, index: u16, entry: &IostEntry) -> Result<(), SasHwError> {
        let (address, cells) = iost_entry(index).ok_or(SasHwError::NoSlot)?;
        for (cell, &word) in cells.iter().zip(entry.words()) {
            cell.write(word);
        }
        // The second half is zeroed as well (`aap2.mem` `0x9c841918..0x9c841924`, `0x9c8605ac..0x9c8605b8`).
        zero_cells(&cells[entry.words().len()..]);
        mips::dcache_writeback_invalidate_range(address, GSM_IOST_STRIDE);
        Ok(())
    }

    fn take_iost(&mut self, index: u16) -> Result<u32, SasHwError> {
        let Some((address, cells)) = fresh_iost_entry(index) else { return Ok(0) };
        let transferred = cells[TRANSFERRED_WORD].read();
        cells[0].write(0);
        mips::dcache_writeback_invalidate_range(address, IOST_HARDWARE_SIZE);
        flush_iost(index)?;
        Ok(transferred)
    }

    fn write_list(&mut self, slot: u16, list: &SglList<'_>) -> Result<u16, SasHwError> {
        let ListTables { references, lists } = &mut *self.lists;
        let place = &mut lists.0[usize::from(slot)];
        for (place, word) in place.iter_mut().zip(list.words()) {
            *place = word;
        }
        let reference = &mut references.0[usize::from(slot)];
        *reference = bst_entry(start_of(place));
        mips::dcache_writeback_invalidate_range(start_of(place), size_of_val(place) as u32);
        mips::dcache_writeback_invalidate_range(start_of(reference), size_of_val(reference) as u32);
        let command = &periph::bdma().sg_command;
        command.write(SG_COMMAND_BUSY | u32::from(slot));
        wait("sgl ref", COMMAND_TIMEOUT_US, &mut || command.read() & SG_COMMAND_BUSY == 0)?;
        Ok(slot)
    }

    fn write_smp_body(&mut self, body: &[u8]) -> u32 {
        let len = body.len().min(SMP_TX_BODY_SIZE);
        self.smp_tx.0[..len].copy_from_slice(&body[..len]);
        mips::dcache_writeback_invalidate_range(start_of(&self.smp_tx.0), SMP_TX_BODY_SIZE as u32);
        let [address, _] = bst_entry(start_of(&self.smp_tx.0));
        address
    }

    fn send(&mut self, port: PortId, frame: &Slot) -> Result<(), SasHwError> {
        let queue = QueueId::sas_send(port);
        let element = periph::gsm_queue(queue, QueueOp::Free).read();
        if element == QUEUE_EMPTY {
            return Err(SasHwError::NoSlot);
        }
        let offset = self.element_offset(queue, element).ok_or(SasHwError::NoSlot)?;
        for (cell, word) in cells(offset, frame.bytes().len() / 4).iter().zip(frame.words()) {
            cell.write(word);
        }
        mips::sync();
        periph::gsm_queue(queue, QueueOp::Post).write(element);
        Ok(())
    }

    fn next_event(&mut self) -> Option<[u32; 4]> {
        for queue in QueueId::SAS_EVENTS {
            // A ring has no more elements than it is deep, so the loop ends even when none of them is ours.
            for _ in 0..self.plan.descriptor(queue).depth() {
                let element = periph::gsm_queue(queue, QueueOp::Post).read();
                if element == QUEUE_EMPTY {
                    break;
                }
                let Some(offset) = self.element_offset(queue, element) else { continue };
                let mut event = [0; 4];
                for (word, cell) in event.iter_mut().zip(cells(offset, 4)) {
                    *word = cell.read();
                }
                // The core does not wait for the data of a load by itself: the posted write below would overtake it on
                // the bus, and the sequencer would write the next event over this one.
                mips::complete_load(event[3]);
                periph::gsm_queue(queue, QueueOp::Free).write(element);
                return Some(event);
            }
        }
        None
    }

    fn take_frame(&mut self, header: u32, kind: RxFrameKind, frame: &mut ReceivedFrame) -> bool {
        // An address that is not ours must not get into the free list.
        let header = header & ELEMENT_MASK;
        let Some(offset) = self.element_offset(QueueId::SAS_HEADERS, header) else { return false };
        let head = cells(offset, 2);
        let parts = [head.first().map_or(0, ReadWrite::read), head.get(1).map_or(0, ReadWrite::read)];
        let parsed = FrameHeader::parse(parts, kind);
        let buf_offset = parsed.buffer.and_then(|buffer| self.element_offset(QueueId::SAS_BUFFERS, buffer));
        let mut last = parts[1];
        let (ok, source, dst) = if kind == RxFrameKind::SmpResponse {
            let smp_word = cells(offset + FrameHeader::SMP_HEADER_OFFSET, 1).first().map_or(0, ReadWrite::read);
            last = smp_word;
            match parsed.payload {
                FramePayload::Buffer => match buf_offset {
                    Some(src) => (true, Some(src), frame.start_smp(smp_word.to_le_bytes(), parsed.length)),
                    None => (false, None, &mut [][..]),
                },
                FramePayload::Inline | FramePayload::None => {
                    log_pair("SMP nobuf h0=0x", parts[0], " h1=0x", parts[1]);
                    let _ = frame.start_smp(smp_word.to_le_bytes(), 0);
                    (true, None, &mut [][..])
                }
            }
        } else {
            match parsed.payload {
                FramePayload::Inline => (true, Some(offset + FrameHeader::INLINE), frame.start(&parsed)),
                FramePayload::Buffer => match buf_offset {
                    Some(src) => (true, Some(src), frame.start(&parsed)),
                    None => (false, None, &mut [][..]),
                },
                FramePayload::None => {
                    let _ = frame.start(&parsed);
                    (true, None, &mut [][..])
                }
            }
        };
        if let Some(src) = source {
            let words = cells(src, dst.len().div_ceil(4));
            for (place, cell) in dst.chunks_mut(4).zip(words) {
                last = cell.read();
                place.copy_from_slice(&last.to_le_bytes()[..place.len()]);
            }
        }
        // As in `next_event`: the memory is given back only after it has been read. Whenever `hdr[1]` bit 31 is set,
        // the attached `0x7f` buffer is always returned to queue `0x7f` (even if bit 30 is 0 or the frame is IDENTIFY).
        mips::complete_load(last);
        if let Some(buffer) = parsed.buffer
            && buf_offset.is_some()
        {
            periph::gsm_queue(QueueId::SAS_BUFFERS, QueueOp::Free).write(buffer);
        }
        periph::gsm_queue(QueueId::SAS_HEADERS, QueueOp::Free).write(header);
        ok
    }

    fn log_address(&self, slot: u8) -> u32 {
        let Some(buf) = self.logs.0.get(usize::from(slot)) else { return 0 };
        let [address, _] = bst_entry(start_of(buf));
        address
    }

    fn read_log(&mut self, slot: u8, log: &mut [u8; NCQ_LOG_SIZE]) {
        let Some(source) = self.logs.0.get_mut(usize::from(slot)) else { return };
        // SAFETY: the lines hold nothing but the logs, and the CPU does not write to them after the setup.
        unsafe { mips::dcache_invalidate_range(start_of(source), NCQ_LOG_SIZE as u32) };
        // SAFETY: the pointer comes from a live reference. Volatile: the device has written the bytes, not the program.
        *log = unsafe { (&raw const *source).read_volatile() };
    }

    fn stuck_slot(&mut self, element: u32) -> Option<StuckSlot> {
        (0..=2).find_map(|space| {
            let offset = sas_element_offset(&self.plan, read_descriptor_queue(space)?, element)?;
            let tag = cells(offset, DESCRIPTOR_WORDS).get(DESCRIPTOR_TAG_WORD)?.read();
            // The slot is given back next.
            mips::complete_load(tag);
            Some(StuckSlot { space, iost: IostTag::from_raw(tag as u16) })
        })
    }

    fn free_stuck_slot(&mut self, element: u32, space: u8) {
        if let Some(queue) = read_descriptor_queue(space) {
            periph::gsm_queue(queue, QueueOp::Free).write(element);
        }
    }

    fn data_space(&mut self, index: u16) -> u8 {
        fresh_iost_entry(index).map_or(0, |(_, cells)| (cells[SPACE_WORD].read() & SPACE_MASK) as u8)
    }

    fn diagnose_timeout(&mut self, _port: PortId, phy: Option<PhyId>, itct: ItctTag, iost: IostTag) {
        // The command still belongs to the hardware, so its copy of the entry is not flushed.
        if let Some((_, cells)) = fresh_iost_entry(iost.index()) {
            log_entry("IOST ", iost.index(), cells, 4);
        }
        log_entry("ITCT ", itct.index(), itct_cells(itct), 5);
        let Some(phy) = phy else { return };
        let regs = periph::sas_phy(phy);
        let state =
            [regs.current_iost.read(), regs.current_itct.read(), regs.sspa_state.read(), regs.event_status.read()];
        log_hex_words("PHY", u32::from(phy.number()), &state);
        for base in [0u32, 3] {
            let mut sm = [0u32; 6];
            for i in 0..3u32 {
                let m = base + i;
                // `aap2.mem` `0x80347730..0x80347748`, `firmware.stp` `0x8087a590..0x8087a5ac`.
                regs.sequencer_index.write(m);
                regs.sequencer_index.write(SEQUENCER_READ | m);
                let _ = time::wait_until(COMMAND_TIMEOUT_US, || regs.sequencer_index.read() & SEQUENCER_READ == 0);
                sm[(i * 2) as usize] = regs.sequencer_data[0].read();
                sm[(i * 2 + 1) as usize] = regs.sequencer_data[1].read();
            }
            log_hex_words("SM", base, &sm);
        }
    }

    fn log_event(&mut self, line: &mut LineBuf) {
        log::event(line);
    }
}

/// Logs the first `count` words of an entry of the IOST or the ITCT.
fn log_entry(table: &str, index: u16, entry: &[ReadWrite<u32>], count: usize) {
    let mut words = [0u32; 5];
    let n = count.min(entry.len()).min(words.len());
    for i in 0..n {
        words[i] = entry[i].read();
    }
    log_hex_words(table, u32::from(index), &words[..n]);
}

/// Logs `<tag><id>: <w0> <w1> ...` in compact hex.
#[inline(never)]
fn log_hex_words(tag: &str, id: u32, words: &[u32]) {
    let mut line = LineBuf::new();
    line.put_dec_field(tag, id).put_byte(b':');
    for &word in words {
        line.put_hex_field(" ", word);
    }
    log::event(&mut line);
}

/// Waits for a register with a limit.
#[inline(never)]
fn wait(what: &'static str, timeout_us: u32, done: &mut dyn FnMut() -> bool) -> Result<(), SasHwError> {
    if time::wait_until(timeout_us, done) { Ok(()) } else { Err(SasHwError::Timeout(what)) }
}

/// Makes the counters of a PHY readable, or clears them after a 2 in the same register.
fn latch_counters(registers: &PhyRegisters) -> Result<(), SasHwError> {
    let latch = &registers.counter_latch;
    latch.write(1);
    wait("counters", COMMAND_TIMEOUT_US, &mut || latch.read() & 1 == 0)
}

/// Takes the copy of an entry out of the cache of the hardware. The entry in the memory is invalid already.
fn flush_iost(index: u16) -> Result<(), SasHwError> {
    let flush = &periph::hsst().iost_flush;
    wait_iost_flush(flush)?;
    flush.write(IOST_FLUSH | u32::from(index));
    wait_iost_flush(flush)
}

/// Waits until no flush of the IOST runs.
fn wait_iost_flush(flush: &ReadWrite<u32>) -> Result<(), SasHwError> {
    wait("iost flush", COMMAND_TIMEOUT_US, &mut || flush.read() & IOST_FLUSH == 0)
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

/// Returns words of the GSM; there are none for a range outside of it, which only broken elements have.
fn cells(offset: u32, count: usize) -> &'static [ReadWrite<u32>] {
    periph::gsm_range(offset, count).unwrap_or(&[])
}

fn itct_cells(tag: ItctTag) -> &'static [ReadWrite<u32>] {
    cells(GSM_ITCT + u32::from(tag.index()) * size_of::<ItctEntry>() as u32, ITCT_WORDS)
}

/// Returns the cached address and the words of an entry of the IOST, `None` for a number above the table.
fn iost_entry(index: u16) -> Option<(u32, &'static [ReadWrite<u32>; 16])> {
    let cells = periph::iost_entry(index)?;
    Some(((&raw const *cells) as usize as u32, cells))
}

/// Returns an entry as [`iost_entry`] does, after the cached copy of its hardware half is dropped: the next read gets
/// what the hardware has written.
fn fresh_iost_entry(index: u16) -> Option<(u32, &'static [ReadWrite<u32>; 16])> {
    let entry = iost_entry(index)?;
    // SAFETY: the line holds nothing but the entry, and every write of the CPU to it was written back at once.
    unsafe { mips::dcache_invalidate_range(entry.0, IOST_HARDWARE_SIZE) };
    Some(entry)
}

fn zero_cells(cells: &[ReadWrite<u32>]) {
    for cell in cells {
        cell.write(0);
    }
}

fn clear(offset: u32, count: usize) {
    zero_cells(cells(offset, count));
}

/// Returns the address of an offset in the GSM as the devices take it, in units of 8 bytes.
const fn device_index(offset: u32) -> u32 {
    (GSM_DEVICE_OFFSET + offset) >> 3
}

/// Returns the address of a buffer in the DDR2 as the CPU sees it.
fn start_of<T>(buffer: &T) -> u32 {
    (&raw const *buffer) as usize as u32
}

/// Returns the little-endian words of whole bytes.
fn words(bytes: &[u8]) -> impl Iterator<Item = u32> {
    bytes.as_chunks::<4>().0.iter().map(|word| u32::from_le_bytes(*word))
}
