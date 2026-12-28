//! The `ila-boot` sequence: the program is in the place of the ILA and sets the chip up from the reset.

use pm8011_boot::board::{BoardProfile, DdrPolicy};
use pm8011_boot::boot_cfg::DEFAULT_MODULE;
use pm8011_boot::console::Console;
use pm8011_boot::hexdump::HexDump;
use pm8011_boot::post::{self, PostCode};
use pm8011_boot::spd::{DdrTimingPlan, SpdDdr2};
use pm8011_boot::transfer::Device;
use pm8011_boot::{ddr, exception, mbic, twi};
use pm8011_pac::twi::Port;
use pm8011_pac::uart::BAUD_57600_DIV;

use super::{FLASH_SOURCE, board_in_flash, idle, report_board, report_chip, report_pcie, report_timers, report_uarts};

/// Boots the board; `_start` calls it on core 2 with a stack and initialized statics.
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
extern "C" fn rust_boot_main() -> ! {
    post::init();
    post::show(PostCode::Gpio);

    mbic::init();
    exception::install_vectors();
    post::show(PostCode::Mbic);

    let buses = [Port::Twi0, Port::Twi1].map(|port| (port, twi::init(port)));
    post::show(PostCode::Twi);

    let mut console = Console::init(BAUD_57600_DIV);
    post::show(PostCode::Uart);
    console.line(format_args!("\n=== pm8011-boot (Rust bare-metal / PM8011 MIPS32r2 LE) ==="));
    console.line(format_args!("Hello from Rust"));
    report_uarts(&mut console);
    report_chip(&mut console);
    let board = board_in_flash();
    report_board(&mut console, &board, FLASH_SOURCE);
    if !board.boot_block_is_replaceable() {
        console.line(format_args!("WARNING : this board should keep the boot block of HPE and run ila-payload"));
    }
    report_pcie(&mut console);
    for (port, bus) in buses {
        match bus {
            Ok(()) => console.line(format_args!("{port:?}    : state {:#010x}", twi::state(port))),
            Err(error) => console.line(format_args!("{port:?}    : {error}")),
        }
    }
    let module = find_memory_module(&mut console);

    post::show(PostCode::Ddr);
    match bring_up_ddr2(&mut console, module) {
        Some(size) => console.line(format_args!("DDR2    : {size} MiB ready")),
        None => fall_back_to_sram(&mut console, &board),
    }

    report_timers(&mut console);
    post::show(PostCode::Running);
    console.line(format_args!("BOOT OK - idle shell / heartbeat"));
    idle(&mut console)
}

/// Prints the header of the SEEPROM and returns the place of the memory module; without a header the ILA has a default.
fn find_memory_module(console: &mut Console) -> Option<Device> {
    match twi::read_seeprom_header() {
        Ok(header) => {
            console.line(format_args!("SEEPROM : boot_cfg header, CRC-16 ok\n{}", HexDump(header.bytes())));
            header.memory_module()
        }
        Err(error) => {
            console.line(format_args!("SEEPROM : {error}; the defaults of the ILA are used"));
            Some(DEFAULT_MODULE)
        }
    }
}

/// Reads the SPD and initializes the DDR2 by it; prints what stops that and returns the size in MiB.
fn bring_up_ddr2(console: &mut Console, module: Option<Device>) -> Option<u32> {
    let bytes = match ddr::read_spd(module) {
        Ok(bytes) => bytes,
        Err(error) => {
            console.line(format_args!("SPD     : {error}"));
            return None;
        }
    };
    let parsed = SpdDdr2::parse(&bytes).and_then(|spd| Ok((spd, DdrTimingPlan::new(&spd)?)));
    let (spd, plan) = match parsed {
        Ok(parsed) => parsed,
        Err(error) => {
            console.line(format_args!("SPD     : {error}\n{}", HexDump(&bytes)));
            return None;
        }
    };
    let (size, clock, cl) = (spd.size_mib(), plan.clock, plan.cl);
    console.line(format_args!("SPD     : {size} MiB, {clock:?}, CL {cl}, ECC {}", spd.ecc));
    match ddr::init_ddr2(&spd, &plan) {
        Ok(size) => Some(size),
        Err(error) => {
            console.line(format_args!("DDR2    : {error}"));
            None
        }
    }
}

/// Turns the DDR2 interface off and prints what the policy of the board says about that.
fn fall_back_to_sram(console: &mut Console, board: &BoardProfile) {
    ddr::disable();
    match board.ddr_policy {
        DdrPolicy::OptionalZmrFallback => {}
        DdrPolicy::ExpectedWithZmrFallback => {
            console.line(format_args!("WARNING : {} is sold with a memory module, and none works", board.name));
        }
    }
    console.line(format_args!("DDR2    : off, running from SRAM (ZMR)"));
}
