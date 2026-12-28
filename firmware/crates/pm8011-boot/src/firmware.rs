//! The program of core 2: what both builds report, the idle loop and the panic handler.
//!
//! The sequence from the first Rust instruction on is in the module of the build: `boot` in place of the ILA, `payload`
//! after it. The reset vector is in `start`; the entry of a payload is a macro of the library.

#[cfg(not(feature = "ila-payload"))]
mod boot;
#[cfg(feature = "ila-payload")]
mod payload;
#[cfg(not(feature = "ila-payload"))]
mod start;

use core::panic::PanicInfo;

use pm8011_boot::arch::mips;
use pm8011_boot::board::{BOOT_CFG_SIZE, BoardProfile, FormFactor, detect_board};
use pm8011_boot::cache::CacheGeometry;
use pm8011_boot::console::Console;
use pm8011_boot::stopwatch::{COUNT_HZ, Stopwatch};
use pm8011_boot::{exception, flash, time};
use pm8011_pac::pcie::{LINK_UP, LTSSM_MASK};
use pm8011_pac::spc::{AsicRevision, RESET_PCIE, STRAP_UART_CONSOLE};
use pm8011_pac::{mbic, periph};

/// The seconds between two lines of the idle loop.
const HEARTBEAT_S: u32 = 5;

/// Where [`board_in_flash`] looks, for the console.
const FLASH_SOURCE: &str = "the boot_cfg in the flash";

/// Recognizes the board by the `boot_cfg` of the first image in the flash.
fn board_in_flash() -> BoardProfile {
    let mut boot_cfg = [0; BOOT_CFG_SIZE];
    flash::read(flash::BOOT_CFG, &mut boot_cfg);
    detect_board(Some(&boot_cfg))
}

/// Prints the state of the console itself.
fn report_uarts(console: &mut Console) {
    let [uart0_stuck, uart1_stuck] = console.stuck();
    console.line(format_args!("UART    : 57600 8N1, stuck: UART0 {uart0_stuck}, UART1 {uart1_stuck}"));
}

/// Prints the identity of the core and of the chip.
fn report_chip(console: &mut Console) {
    let config1 = mips::read_config1();
    let core = periph::mbic().core_id.read() & mbic::CORE_ID_MASK;
    console.line(format_args!("PRId    : {:#010x}, core {core}", mips::read_prid()));
    for (name, geometry) in [("I$", CacheGeometry::instruction(config1)), ("D$", CacheGeometry::data(config1))] {
        match geometry {
            Some(cache) => {
                let CacheGeometry { line, sets, ways } = cache;
                let kib = cache.size() / 1024;
                console.line(format_args!("{name}      : {kib} KiB, {ways} ways, {sets} sets, {line} B lines"));
            }
            None => console.line(format_args!("{name}      : none")),
        }
    }

    let spc = periph::spc();
    let revision = spc.asic_revision.read();
    let letter = match AsicRevision::from_register(revision) {
        Some(AsicRevision::RevA) => "A",
        Some(AsicRevision::RevB) => "B",
        Some(AsicRevision::RevC) => "C",
        None => "unknown",
    };
    console.line(format_args!("ASIC    : revision {letter} ({revision:#010x})"));
    let straps = spc.straps.read();
    let uart_strap = straps & STRAP_UART_CONSOLE != 0;
    console.line(format_args!("Straps  : {straps:#010x}, UART console {uart_strap}"));
}

/// Prints the profile of the board and what it was recognized by.
fn report_board(console: &mut Console, board: &BoardProfile, source: &str) {
    console.line(format_args!("Board   : {}, by {source}", board.name));
    console.line(format_args!("Subsys  : {:04x}:{:04x}", board.subsys_vendor, board.subsys_device));
    let form = board.form_factor.map_or("unknown", FormFactor::as_str);
    console.line(format_args!("Form    : {form}, POST LEDs {}", board.has_post_leds));
    if let (Some(internal), Some(external)) = (board.internal_phys, board.external_phys) {
        console.line(format_args!("PHYs    : {internal} internal, {external} external"));
    } else {
        console.line(format_args!("PHYs    : wiring not known"));
    }
    console.line(format_args!("DDR pol.: {}", board.ddr_policy.as_str()));
}

/// Prints the state of the PCIe link, unless the block is in reset: its registers may not answer then.
fn report_pcie(console: &mut Console) {
    let reset = periph::spc().reset.read();
    if reset & RESET_PCIE != RESET_PCIE {
        console.line(format_args!("PCIe    : in reset (SPC reset {reset:#010x})"));
        return;
    }
    let dbi = periph::pcie_dbi();
    let ltssm = dbi.ltssm.read() & LTSSM_MASK;
    let up = dbi.link_state.read() & LINK_UP != 0;
    console.line(format_args!("PCIe    : LTSSM {ltssm:#04x}, link up {up}"));
}

/// Checks the high-resolution timer against `CP0 Count` and the timer interrupt, and prints the outcome.
fn report_timers(console: &mut Console) {
    time::init_hr_timer();
    let advance = time::hr_timer_advance(10_000);
    let verdict = if (99_000..=101_000).contains(&advance) { "ok" } else { "WRONG" };
    console.line(format_args!("HR timer: {advance} ticks in 10 ms, expected 100000: {verdict}"));
    let served = if time::timer_interrupt_works() { "ok" } else { "NO INTERRUPT" };
    console.line(format_args!("IRQ     : CP0 Compare: {served}"));
}

/// Echoes UART0 and prints the uptime every [`HEARTBEAT_S`] seconds.
fn idle(console: &mut Console) -> ! {
    let period = u64::from(HEARTBEAT_S) * u64::from(COUNT_HZ);
    let mut uptime = Stopwatch::start(mips::read_count());
    let mut beats = 0_u32;
    loop {
        console.echo();
        if uptime.advance(mips::read_count()) >= u64::from(beats + 1) * period {
            beats += 1;
            console.line(format_args!("heartbeat {beats}: {} s", u64::from(beats) * u64::from(HEARTBEAT_S)));
        }
    }
}

/// Reports the panic on the LEDs, the console and to the host, then halts.
#[panic_handler]
fn panic(info: &PanicInfo<'_>) -> ! {
    exception::stop_on_panic(info)
}
