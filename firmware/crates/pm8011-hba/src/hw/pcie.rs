//! The PCIe endpoint: the takeover of a link that works, or the start of the core from the `boot_cfg` in the flash.
//!
//! Source: `re/registers/pm8011-pcie-dma.md`, 3 and 5.1.

use core::fmt;

use pm8011_boot::handoff::Handoff;
use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::{KEY_PCIE, TABLE_OFFSET, for_each_streamed_register_write};
use pm8011_boot::{flash, time};
use pm8011_pac::pcie::{
    CONTROL_START_DONE, INBOUND_CLOSED, INBOUND_ENABLE, LTSSM_L0, LTSSM_MASK, LinkStatus, MSI_WINDOW, QUEUE_AXI_HI,
    QueueId, QueueOp, SERDES_LANES, SETUP_2A0, queue_axi_lo, serdes_lane,
};
use pm8011_pac::periph;
use pm8011_pac::spc::{RESET_PCIE, RESET_PCIE_FIRST};
use pm8011_proto::board::{PCI_DEVICE, PCI_VENDOR};
use pm8011_proto::flash::FlashBank;
use pm8011_proto::regs::CTCFG_BAR0;

use super::memory::GSM_CFG_TABLE;
use crate::bdma_desc::halves;
use crate::pcie_cfg::{PCIE_CONFIG_SIZE, PcieConfig, expansion_rom_axi_for_bank};

/// How long the link may take to come up.
const LINK_TIMEOUT_US: u32 = 1_000_000;
/// The pause between two steps of the reset.
const SETTLE_US: u32 = 10;
/// The attributes of BAR0 to BAR5: two memory BARs of 64 bits and one of I/O. The `boot_cfg` does not have them.
const BAR_ATTRIBUTES: [u32; 6] = [4, 0, 4, 0, 1, 0];
/// The bit of `control` that is clear during the reset of the core.
const CONTROL_RUN: u32 = 1;
/// The bit of `control` that is set during the reset of the core.
const CONTROL_HOLD: u32 = 1 << 1;
/// Another bit of `control` that the ILA clears at its initialization.
const CONTROL_BIT16: u32 = 1 << 16;
/// The support of the power state D1 in the power management capability.
const PM_D1_SUPPORT: u32 = 0x0200_0000;
/// The support of ASPM in the link capabilities.
const LINK_ASPM_SUPPORT: u32 = 0xc00;

/// How the endpoint was found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Start {
    /// The ILA had set it up; nothing was reset.
    Warm,
    /// It was in reset or had other IDs and was set up from the `boot_cfg`.
    Cold,
}

impl Start {
    /// Returns the name for the console.
    pub(super) const fn name(self) -> &'static str {
        match self {
            Self::Warm => "Warm",
            Self::Cold => "Cold",
        }
    }
}

/// Why there is no link to the host.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum PcieError {
    /// The flash has no `boot_cfg` to set the core up from.
    NoBootCfg,
    /// The link did not come up in time; the value is the state of the LTSSM.
    NoLink(u32),
}

impl PcieError {
    /// Appends the text of the error to a line.
    pub(super) fn describe(&self, line: &mut LineBuf) {
        match self {
            Self::NoBootCfg => line.put_str("no boot_cfg in the flash"),
            Self::NoLink(ltssm) => line.put_str("no link, LTSSM 0x").put_hex(*ltssm),
        };
    }
}

impl fmt::Display for PcieError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut line = LineBuf::new();
        self.describe(&mut line);
        f.write_str(line.as_str())
    }
}

impl core::error::Error for PcieError {}

/// Makes the endpoint work and waits for the link; `boot_cfg_offset` is the `boot_cfg` offset in flash, and
/// `booted_bank` selects the Expansion ROM bank before `CONTROL_RUN` on cold start (and immediately on warm start).
pub(super) fn bring_up(boot_cfg_offset: u32, booted_bank: Option<FlashBank>) -> Result<Start, PcieError> {
    let start = if is_set_up() {
        if let Some(bank) = booted_bank {
            select_expansion_rom_bank(bank);
        }
        Start::Warm
    } else {
        cold_start(boot_cfg_offset, booted_bank)?;
        Start::Cold
    };
    let dbi = periph::pcie_dbi();
    let ltssm = || dbi.ltssm.read() & LTSSM_MASK;
    let is_up = time::wait_until(LINK_TIMEOUT_US, || ltssm() == LTSSM_L0 && link().width != 0);
    if is_up { Ok(start) } else { Err(PcieError::NoLink(ltssm())) }
}

/// Returns the speed and the width of the link.
pub(super) fn link() -> LinkStatus {
    LinkStatus::from_register(periph::pcie_dbi().link_control_status.read())
}

/// Returns the current Expansion ROM AXI window address.
pub(super) fn expansion_rom_axi() -> u64 {
    let wrapper = periph::pcie_wrapper();
    (u64::from(wrapper.expansion_rom_axi.hi.read()) << 32) | u64::from(wrapper.expansion_rom_axi.lo.read())
}

/// Points the PCIe Expansion ROM window to the Option ROM inside `bank` and returns the resulting AXI address.
///
/// The stock ILA always leaves `expansion_rom_axi` pointing to bank 1 (`0x18_40340000`). Shifting it on both warm and
/// cold starts ensures BIOS/UEFI always reads the Option ROM of the currently executing bank.
fn select_expansion_rom_bank(bank: FlashBank) -> u64 {
    let wrapper = periph::pcie_wrapper();
    let updated = expansion_rom_axi_for_bank(expansion_rom_axi(), bank.base());
    let (lo, hi) = halves(updated);
    wrapper.expansion_rom_axi.lo.write(lo);
    wrapper.expansion_rom_axi.hi.write(hi);
    updated
}

/// Tells the host where the table is and connects its ports with the queue 9, as AAP1 does.
pub(super) fn open_ports() {
    let wrapper = periph::pcie_wrapper();
    // Inbound free, inbound post, outbound post, outbound free.
    let ports = [QueueOp::Free, QueueOp::Post, QueueOp::Complete, QueueOp::Free];
    for (queue, op) in wrapper.i2o_queues.iter().zip(ports) {
        queue.lo.write(queue_axi_lo(QueueId::HOST, op));
        queue.hi.write(QUEUE_AXI_HI);
    }
    let (msi_lo, msi_hi) = halves(MSI_WINDOW);
    wrapper.msi_window.lo.write(msi_lo);
    wrapper.msi_window.hi.write(msi_hi);
    wrapper.coalesce_delay.write(0);
    wrapper.coalesce_setup_3c4.write(0);

    wrapper.config_table_bar.write(CTCFG_BAR0);
    wrapper.config_table_offset.write(GSM_CFG_TABLE);
    // The MBIC masks the interrupt itself: the doorbell is polled.
    wrapper.doorbell_enable.write(u32::MAX);
    wrapper.inbound_control.modify(|control| control & !INBOUND_CLOSED);
    wrapper.inbound_control.modify(|control| control | INBOUND_ENABLE);
    wrapper.control.modify(|control| control | CONTROL_START_DONE);
    wrapper.setup_2a0.write(SETUP_2A0);
}

/// Returns whether the core is out of reset; the bits are 0 during it. A read of the DBI in reset is a bus error.
pub(super) fn is_out_of_reset() -> bool {
    periph::spc().reset.read() & RESET_PCIE == RESET_PCIE
}

/// Returns whether the core is out of reset and has the IDs of the boards; it is not touched in reset.
fn is_set_up() -> bool {
    is_out_of_reset() && periph::pcie_dbi().id.read() == id_word(PCI_DEVICE, PCI_VENDOR)
}

/// Returns the register value of a pair of IDs.
const fn id_word(device: u16, vendor: u16) -> u32 {
    ((device as u32) << 16) | vendor as u32
}

/// Resets the core and its SERDES and sets them up from the `boot_cfg` at an offset in the flash.
///
/// The capabilities stay as the reset leaves them: how the ILA chains them is not established.
fn cold_start(boot_cfg_offset: u32, booted_bank: Option<FlashBank>) -> Result<(), PcieError> {
    let mut boot_cfg = [0; PCIE_CONFIG_SIZE];
    flash::read(boot_cfg_offset, &mut boot_cfg);
    let config = PcieConfig::parse(&boot_cfg).ok_or(PcieError::NoBootCfg)?;

    let (spc, wrapper) = (periph::spc(), periph::pcie_wrapper());
    wrapper.control.modify(|control| (control & !CONTROL_RUN) | CONTROL_HOLD);
    spc.reset.modify(|reset| reset & !RESET_PCIE);
    time::udelay(SETTLE_US);
    set_serdes_up(boot_cfg_offset);
    spc.reset.modify(|reset| reset | RESET_PCIE_FIRST);
    time::udelay(SETTLE_US);
    spc.reset.modify(|reset| reset | RESET_PCIE);
    time::udelay(SETTLE_US);
    set_core_up(&config);
    set_windows_up(&config, booted_bank);
    wrapper.control.modify(|control| (control & !(CONTROL_HOLD | CONTROL_BIT16)) | CONTROL_RUN);
    Ok(())
}

/// Writes the records of the `boot_cfg` for the SERDES.
fn set_serdes_up(boot_cfg_offset: u32) {
    let base = boot_cfg_offset + TABLE_OFFSET;
    for_each_streamed_register_write(&mut |offset, dst| flash::read(base + offset, dst), KEY_PCIE, &mut |write| {
        let Some(register) = periph::pcie_serdes_parameter(write.address) else { return };
        register.write(write.value);
        let lanes = periph::pcie_serdes_parameter(SERDES_LANES);
        if let (Some(lane), Some(lanes)) = (serdes_lane(write.address), lanes) {
            let shift = 4 * lane;
            lanes.modify(|value| (value & !(0xf << shift)) | (((write.value >> 22) & 0xf) << shift));
        }
    });
}

/// Writes the IDs, the BARs and the capabilities of the configuration space.
fn set_core_up(config: &PcieConfig) {
    let dbi = periph::pcie_dbi();
    dbi.id.write(config.id);
    dbi.class_revision.write(config.class_revision);
    // The IDs in the flash may be of another board; the ILA leaves the right ones.
    let subsystem = match Handoff::read() {
        Ok(handoff) => id_word(handoff.subsys_device, handoff.subsys_vendor),
        Err(_) => config.subsystem,
    };
    dbi.subsystem.write(subsystem);
    for (bar, attributes) in dbi.bars.iter().zip(BAR_ATTRIBUTES) {
        bar.write(attributes);
    }
    for (register, mask) in dbi.bar_masks.iter().zip(config.bar_masks) {
        register.write(mask);
    }
    dbi.expansion_rom_mask.write(config.expansion_rom_mask);
    dbi.pm_capability.modify(|value| value & !PM_D1_SUPPORT);
    dbi.link_capabilities.modify(|value| value & !LINK_ASPM_SUPPORT);
    dbi.port_logic_70c.modify(|value| (value & !0xff) | 1);
}

/// Writes the address windows and the masks of the wrapper.
fn set_windows_up(config: &PcieConfig, booted_bank: Option<FlashBank>) {
    let wrapper = periph::pcie_wrapper();
    for (index, window) in config.outbound.iter().enumerate() {
        let ((axi_lo, axi_hi), (pci_lo, pci_hi)) = (halves(window.axi), halves(window.pci));
        let (mask_lo, mask_hi) = halves(window.mask);
        wrapper.outbound_axi_lo[index].write(axi_lo);
        wrapper.outbound_axi_hi[index].write(axi_hi);
        wrapper.outbound_pci_lo[index].write(pci_lo);
        wrapper.outbound_pci_hi[index].write(pci_hi);
        wrapper.outbound_attributes[index].write(window.attributes);
        // Last: bit 0 enables the window.
        wrapper.outbound_mask_hi[index].write(mask_hi);
        wrapper.outbound_mask_lo[index].write(mask_lo);
    }
    for (index, window) in config.inbound.iter().enumerate() {
        let (axi_lo, axi_hi) = halves(window.axi);
        wrapper.inbound_axi_lo[index].write(axi_lo);
        wrapper.inbound_axi_hi[index].write(axi_hi);
        wrapper.inbound_mask_hi[index].write(0);
        wrapper.inbound_mask_lo[index].write(window.mask);
    }
    let rom_axi = match booted_bank {
        Some(bank) => expansion_rom_axi_for_bank(config.expansion_rom.axi, bank.base()),
        None => config.expansion_rom.axi,
    };
    let (rom_lo, rom_hi) = halves(rom_axi);
    wrapper.expansion_rom_axi.lo.write(rom_lo);
    wrapper.expansion_rom_axi.hi.write(rom_hi);
    wrapper.expansion_rom_mask.write(config.expansion_rom.mask);

    wrapper.setup_018.write(0x119);
    wrapper.error2_mask.write(0xfff);
    wrapper.error3_mask.write(0xff7);
}
