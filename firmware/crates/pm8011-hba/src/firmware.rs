//! The start of the program on core 2; the entry, the exceptions and the console are those of `pm8011-boot`.

use core::panic::PanicInfo;

use pm8011_boot::arch::payload::EntryContext;
use pm8011_boot::console::Console;
use pm8011_boot::line::LineBuf;
use pm8011_boot::post::{self, PostCode};
use pm8011_boot::{exception, mbic};
use pm8011_hba::hw;
use pm8011_pac::uart::BAUD_57600_DIV;

pm8011_boot::payload_entry!();

/// Sets the core and the console up and runs the controller; `_payload_start` calls it with a stack and a cleared
/// `.bss`.
#[allow(unsafe_code)]
#[unsafe(no_mangle)]
extern "C" fn rust_payload_main(entry: &EntryContext) -> ! {
    mbic::mask_all_irqs();
    exception::install_vectors();
    hw::log::init();
    post::show(PostCode::Mbic);

    let mut console = Console::init(BAUD_57600_DIV);
    post::show(PostCode::Uart);
    console.write_line(LineBuf::new().put_str("\n=== pm8011-hba ==="));
    let mut line = LineBuf::new();
    line.put_str("Entry   : ra 0x").put_hex_u32(entry.ra).put_str(", Status 0x").put_hex_u32(entry.status);
    console.write_line(&mut line);
    post::show(PostCode::Running);
    hw::run(&mut console)
}

#[panic_handler]
fn panic(info: &PanicInfo<'_>) -> ! {
    exception::stop_on_panic(info)
}
