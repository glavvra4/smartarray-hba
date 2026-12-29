//! The PM8011 behind the traits of [`crate::bus`], and the start of the controller on it.
//!
//! The program takes the PCIe wrapper, the queues of the GSM, the BDMA engine and the SAS block for itself: the stock
//! firmware of the other cores must not run.

mod bdma;
mod bus;
mod gsm;
pub mod log;
mod memory;
mod nor;
mod pcie;
mod sas;

use pm8011_boot::arch::mips;
use pm8011_boot::board::BoardProfile;
use pm8011_boot::console::Console;
use pm8011_boot::handoff::Handoff;
use pm8011_boot::line::LineBuf;
use pm8011_boot::overrides::INITSTRING_MAGIC;
use pm8011_boot::{dmc, flash};
use pm8011_pac::periph;
use pm8011_pac::spc::AsicRevision;
use pm8011_proto::cfg::{Capabilities, FwVersion};
use pm8011_proto::flash::FlashBank;
use pm8011_proto::regs::FwState;

use crate::bus::DmaEngine;
use crate::flash_bank::BankedFlash;
use crate::gsm_queues::{self, PlanError, QueuePlan};
use crate::identity::Identity;
use crate::run_hba_loop;
use crate::sas::deferred::{DeferredTransport, SasSetup};
use crate::sas::phy::SasHwError;
use crate::sas::transport::{SasMemory, SasTransport};
use crate::sas::wcs::WcsImage;
use crate::transport::Transport;

use bdma::Bdma;
use bus::PmBus;
use memory::{DmaMemory, SasBuffers};
use nor::Pm8011NorBus;
use sas::Pm8011SasHw;

/// The version of the firmware.
const FW_VERSION: FwVersion = FwVersion { major: 0, minor: 2, patch: 0 };
/// The name of the build.
const FW_BUILD: &str = "pm8011-hba 0.2.0";
/// The SAS address of a board whose own one is not known: a locally assigned one (NAA 3), the same on every board. Two
/// such boards must not be on one expander.
const LOCAL_SAS_ADDRESS: u64 = 0x3000_0000_8011_0001;
/// The PHYs of a board whose profile does not tell which are wired: all of them, as [`SasTransport::new`] takes it.
const ALL_PHYS: u32 = 0xff;

/// Brings the host interface up and runs the controller. The DDR2 works, the console and the exceptions are set up.
///
/// A failure is printed and does not stop the start: the host then sees the state or the error of its first commit.
pub fn run(console: &mut Console) -> ! {
    // The ILA has left its data in the GSM, and the setup of the queues may reset it: everything is read before.
    let handoff = Handoff::read().ok();
    let booted_bank = nor::effective_booted_bank(handoff.as_ref());
    let sas_wwn = handoff.as_ref().and_then(Handoff::read_sas_wwn);
    let boot_cfg_offset = find_boot_cfg(console, handoff.as_ref());
    match pcie::bring_up(boot_cfg_offset, booted_bank) {
        Ok(start) => {
            let link = pcie::link();
            let mut line = LineBuf::new();
            line.put_str("PCIe    : ").put_str(start.name()).put_str(" start, speed ");
            line.put_u32_dec(link.speed).put_str(", x").put_u32_dec(link.width);
            console.write_line(&mut line);
            if let Some(bank) = booted_bank {
                let rom_axi = pcie::expansion_rom_axi();
                let mut line = LineBuf::new();
                line.put_str("ExpROM  : bank ").put_u32_dec(u32::from(bank as u8));
                line.put_str(", AXI 0x").put_hex_u64(rom_axi);
                console.write_line(&mut line);
            }
        }
        Err(error) => print_error(console, "PCIe    : ", |line| error.describe(line)),
    }
    periph::pcie_wrapper().scratchpad.write(FwState::Booting.to_raw());

    let identity = identity(handoff.as_ref(), sas_wwn);
    let (vendor, device) = (identity.subsys_vendor, identity.subsys_device);
    let mut line = LineBuf::new();
    line.put_str("Subsys  : ").put_hex_u16(vendor).put_byte(b':').put_hex_u16(device);
    line.put_str(", DDR2 ").put_u32_dec(identity.ddr_size_mib).put_str(" MiB");
    console.write_line(&mut line);
    let mut line = LineBuf::new();
    match sas_wwn {
        Some(wwn) => line.put_str("WWN     : ").put_hex_u64(wwn).put_str(" (handoff)"),
        None => line.put_str("WWN     : none"),
    };
    console.write_line(&mut line);

    let Some((DmaMemory { staging, bounce, msi_word, sas }, commands)) = memory::take() else {
        console.write_line(LineBuf::new().put_str("HBA     : started twice"));
        mips::halt()
    };
    let flash = BankedFlash::new(Pm8011NorBus::new(), booted_bank);
    print_flash(console, &flash);
    let plan = queue_plan(console, boot_cfg_offset);
    match &plan {
        Ok(plan) => {
            let start = gsm::init_queues(plan).name();
            let mut line = LineBuf::new();
            line.put_str("GSM     : ").put_str(start).put_str(" start, the queues are set up");
            console.write_line(&mut line);
        }
        Err(error) => print_error(console, "GSM     : ", |line| error.describe(line)),
    }
    let mut bdma = Bdma::new(bounce, msi_word, &sas.lists);
    match bdma.quiesce().and_then(|()| bdma.self_test()) {
        Ok(()) => console.write_line(LineBuf::new().put_str("BDMA    : DDR2 to DDR2 ok")),
        Err(error) => {
            let (control, state) = bdma.diagnostics();
            print_error(console, "BDMA    : self-test: ", |line| {
                error.describe(line);
                line.put_str(" (ctrl 0x").put_hex_u32(control).put_str(", state 0x").put_hex_u32(state).put_byte(b')');
            });
        }
    }
    let transport = match plan {
        Ok(plan) => {
            let address = if identity.sas_wwn == 0 { LOCAL_SAS_ADDRESS } else { identity.sas_wwn };
            let phys = identity.phy_present_mask as u8;
            let parts = SasParts { plan, buffers: sas, commands, address, phys, boot_cfg_offset };
            start_sas(console, parts, identity.asic_rev, booted_bank)
        }
        // The queues of the GSM carry the frames.
        Err(_) => DeferredTransport::Missing,
    };
    console.write_line(LineBuf::new().put_str("HBA     : the host interface is open"));
    run_hba_loop(PmBus::new(bdma), transport, flash, identity, &mut staging.0)
}

/// Prints a line of a text and what `describe` appends to it.
fn print_error(console: &mut Console, text: &str, describe: impl FnOnce(&mut LineBuf)) {
    let mut line = LineBuf::new();
    line.put_str(text);
    describe(&mut line);
    console.write_line(&mut line);
}

/// Returns the offset in the flash of the `boot_cfg` and prints it: the one that the ILA has used, or that of the first
/// image when the handoff names none or there is none at its place.
fn find_boot_cfg(console: &mut Console, handoff: Option<&Handoff>) -> u32 {
    let has_signature = |offset: &u32| {
        let mut start = [0; 8];
        flash::read(*offset, &mut start);
        start.starts_with(&INITSTRING_MAGIC)
    };
    let (offset, source) = match handoff.and_then(Handoff::boot_cfg_offset).filter(has_signature) {
        Some(offset) => (offset, "handoff"),
        None => (flash::BOOT_CFG, "default"),
    };
    let mut line = LineBuf::new();
    line.put_str("BootCfg : flash 0x").put_hex_u32(offset).put_str(" (").put_str(source).put_byte(b')');
    console.write_line(&mut line);
    offset
}

/// Prints what the flash is and, when it cannot be written, why.
fn print_flash(console: &mut Console, flash: &BankedFlash<Pm8011NorBus>) {
    let (manuf, device) = flash.chip_id();
    let mut line = LineBuf::new();
    line.put_str("Flash   : id ").put_hex_u16(manuf).put_byte(b':').put_hex_u16(device);
    match flash.cfi() {
        Some(cfi) => {
            line.put_str(", CFI cmdset 0x").put_hex_u16(cfi.cmdset()).put_str(", ");
            line.put_u32_dec(cfi.size_bytes() / 1024).put_str(" KiB, ");
            line.put_u32_dec(cfi.regions().len() as u32).put_str(" erase regions")
        }
        None => line.put_str(", no CFI"),
    };
    console.write_line(&mut line);
    if let Err(error) = flash.writable_geometry() {
        print_error(console, "Flash   : read only, ", |line| error.describe(line));
    }
}

/// Returns the plan of the queues from the `boot_cfg` of the board. Without a usable one it prints the reason and
/// returns the stock plan.
fn queue_plan(console: &mut Console, boot_cfg_offset: u32) -> Result<QueuePlan, PlanError> {
    let mut boot_cfg = [0; gsm_queues::BOOT_CFG_SIZE];
    flash::read(boot_cfg_offset, &mut boot_cfg);
    QueuePlan::from_boot_cfg(&boot_cfg).or_else(|error| {
        print_error(console, "GSM     : stock depths, not the boot_cfg: ", |line| error.describe(line));
        QueuePlan::stock()
    })
}

/// What the SAS stack is built of when the microcode is there.
struct SasParts {
    plan: QueuePlan,
    buffers: &'static mut SasBuffers,
    commands: &'static mut SasMemory,
    address: u64,
    /// The PHYs that are wired on the board, one bit for each.
    phys: u8,
    /// The offset in the flash of the `boot_cfg` with the analog parameters of the PHYs.
    boot_cfg_offset: u32,
}

impl SasSetup for SasParts {
    type Transport = SasTransport<'static, Pm8011SasHw>;

    /// Prints the result as well: the log is where the owner of the board looks for the reason.
    fn set_up(&mut self, wcs: &WcsImage) -> Result<(), SasHwError> {
        let mut console = Console::attach();
        console.write_line(LineBuf::new().put_str("SAS     : microcode with CRC-32 ").put_hex_u32(wcs.crc32()));
        let result = Pm8011SasHw::set_up(self.buffers, wcs, self.address, self.boot_cfg_offset);
        match result {
            Ok(()) => {
                let mut line = LineBuf::new();
                line.put_str("SAS     : address ").put_hex_u64(self.address).put_str(", the PHYs start");
                console.write_line(&mut line);
            }
            Err(error) => print_error(&mut console, "SAS     : off, no disks: ", |line| error.describe(line)),
        }
        result
    }

    fn into_transport(self) -> Self::Transport {
        SasTransport::new(Pm8011SasHw::new(self.plan, self.buffers), self.commands, self.phys)
    }
}

/// Starts the SAS stack with microcode from the debugger or the flash WCS package. Without one the host still has the
/// commands to the controller itself, and it can load the microcode later via `LOAD_WCS`.
fn start_sas(
    console: &mut Console,
    parts: SasParts,
    asic_rev: u32,
    booted_bank: Option<FlashBank>,
) -> DeferredTransport<SasParts> {
    let mut transport = DeferredTransport::Waiting(parts);
    match sas::supplied_wcs(AsicRevision::from_register(asic_rev), booted_bank) {
        Ok((wcs, source)) => {
            let mut line = LineBuf::new();
            match source {
                #[cfg(feature = "embedded-wcs")]
                sas::WcsSource::Embedded => line.put_str("SAS     : microcode from ELF"),
                sas::WcsSource::Flash(off) => line.put_str("SAS     : microcode from flash 0x").put_hex_u32(off),
            };
            console.write_line(&mut line);
            // The setup has printed an error, and the host can try again.
            let _ = transport.load_wcs(&wcs);
        }
        Err(error) => print_error(console, "SAS     : waits for LOAD_WCS, no disks: ", |line| error.describe(line)),
    }
    transport
}

/// Reads what the chip knows about itself; the SAS address is the one of the handoff.
///
/// The PCIe core may still be in reset when its start has failed. It is not touched then, and the handoff names the
/// board.
fn identity(handoff: Option<&Handoff>, sas_wwn: Option<u64>) -> Identity {
    let (subsys_vendor, subsys_device) = if pcie::is_out_of_reset() {
        let subsystem = periph::pcie_dbi().subsystem.read();
        (subsystem as u16, (subsystem >> 16) as u16)
    } else {
        handoff.map_or((0, 0), |handoff| (handoff.subsys_vendor, handoff.subsys_device))
    };
    let board = BoardProfile::from_subsys(subsys_vendor, subsys_device);
    let phys = board.internal_phys.zip(board.external_phys).map(|(internal, external)| internal + external);
    Identity {
        fw_version: FW_VERSION,
        fw_build: FW_BUILD,
        asic_rev: periph::spc().asic_revision.read(),
        ddr_size_mib: dmc::size_mib(&periph::ddr_controller().words.each_ref().map(|word| word.read())),
        subsys_vendor,
        subsys_device,
        phy_present_mask: phys.filter(|count| *count != 0).map_or(ALL_PHYS, |count| (1 << count) - 1),
        sas_wwn: sas_wwn.unwrap_or(0),
        capabilities: Capabilities::DMA_64BIT
            .union(Capabilities::MSIX)
            .union(Capabilities::AEN)
            .union(Capabilities::ECHO_DMA)
            .union(Capabilities::LOG_RING)
            .union(Capabilities::FLASH_OPS)
            .union(Capabilities::EMERGENCY_BANK_SWITCH),
    }
}
