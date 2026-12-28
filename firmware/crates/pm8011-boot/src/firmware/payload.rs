//! The `ila-payload` sequence: the stock ILA has set the chip up and stays in the flash.
//!
//! The program leaves alone what it shares with the ILA and with the stock firmware of the other cores: the DDR2, the
//! address windows, the PCIe block and the two-wire buses. It takes the console and what belongs to its own core.

use pm8011_boot::arch::mips;
use pm8011_boot::arch::payload::EntryContext;
use pm8011_boot::board::BoardProfile;
use pm8011_boot::console::Console;
use pm8011_boot::handoff::Handoff;
use pm8011_boot::post::{self, PostCode};
use pm8011_boot::{exception, mbic};
use pm8011_pac::periph;
use pm8011_pac::uart::BAUD_57600_DIV;

use super::{FLASH_SOURCE, board_in_flash, idle, report_board, report_chip, report_pcie, report_timers, report_uarts};

pm8011_boot::payload_entry!();

/// Runs the diagnostics; `_payload_start` calls it on core 2 with a stack and a cleared `.bss`.
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
extern "C" fn rust_payload_main(entry: &EntryContext) -> ! {
    let ila_vectors = mips::read_ebase();
    mbic::mask_all_irqs();
    exception::install_vectors();
    post::show(PostCode::Mbic);

    // The setup of the ILA again: it waits a limited time for the text of the ILA and turns the UART interrupts off.
    let mut console = Console::init(BAUD_57600_DIV);
    post::show(PostCode::Uart);
    console.line(format_args!("\n=== pm8011-boot [ila-payload] ==="));
    console.line(format_args!("Hello from Rust"));
    let EntryContext { ra, sp, gp, status } = *entry;
    console.line(format_args!("Entry   : ra {ra:#010x}, sp {sp:#010x}, gp {gp:#010x}"));
    console.line(format_args!("Entry   : Status {status:#010x}, EBase {ila_vectors:#010x}"));
    let (board, source) = read_handoff(&mut console);
    report_uarts(&mut console);
    report_chip(&mut console);
    report_board(&mut console, &board, source);
    report_pcie(&mut console);
    console.line(format_args!("DDR2    : in use as the ILA set it up"));

    report_timers(&mut console);
    post::show(PostCode::Running);
    console.line(format_args!("PAYLOAD OK - idle shell / heartbeat"));
    idle(&mut console)
}

/// Prints what the ILA left in the SRAM and returns the board with what it was recognized by.
///
/// The IDs of the ILA come first: they are the ones the host sees, while those in the flash may be of another board.
fn read_handoff(console: &mut Console) -> (BoardProfile, &'static str) {
    let mode = periph::boot_mailbox().mode.read();
    let name = match mode {
        0 => "FFR",
        2 => "ZMR",
        _ => "unknown",
    };
    console.line(format_args!("ILA     : mode {mode} ({name})"));
    match Handoff::read() {
        Ok(Handoff { subsys_vendor, subsys_device, initstring, bank }) => {
            console.line(format_args!("ILA     : handoff magic ok, initstring {initstring:#010x}, bank {bank}"));
            (BoardProfile::from_subsys(subsys_vendor, subsys_device), "the ILA handoff")
        }
        Err(error) => {
            console.line(format_args!("ILA     : {error}"));
            (board_in_flash(), FLASH_SOURCE)
        }
    }
}
