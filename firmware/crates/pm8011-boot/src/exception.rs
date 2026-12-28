//! The exception vectors in the RAM and the handler behind them.

// The vectors are code that is written to memory, assembly calls the handler, and the address of the notifier becomes
// a function again.
#![allow(unsafe_code)]

use core::mem::{self, offset_of};
use core::panic::PanicInfo;
use core::ptr;
use core::sync::atomic::{AtomicPtr, AtomicU32, Ordering};

use pm8011_pac::addr;

use crate::arch::mips;
use crate::cause;
use crate::console::{self, Console};
use crate::line::LineBuf;
use crate::mbic::{self, IrqOutcome};
use crate::post::{self, PostCode};

/// Why the program stops for good.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fatal {
    /// A panic.
    Panic,
    /// An exception of the CPU.
    Exception,
}

/// Learns that the program stops, before the report goes to the console. It does not print and does not panic.
pub type FatalNotifier = fn(Fatal);

/// The [`FatalNotifier`], null when there is none.
static NOTIFIER: AtomicPtr<()> = AtomicPtr::new(ptr::null_mut());

/// Sets the function that [`stop_on_panic`] and the handler of the exceptions call once before they report.
pub fn set_fatal_notifier(notifier: FatalNotifier) {
    NOTIFIER.store(notifier as *mut (), Ordering::Relaxed);
}

/// Calls the notifier. It is taken out first: a fault inside it still gets a report.
fn notify(fatal: Fatal) {
    let notifier = NOTIFIER.swap(ptr::null_mut(), Ordering::Relaxed);
    // The notifier works with the memory of the sink, and a fault inside the sink means that the memory is lost.
    if notifier.is_null() || console::is_in_sink() {
        return;
    }
    // SAFETY: a pointer that is not null comes from `set_fatal_notifier`, which takes a `FatalNotifier`.
    let notifier = unsafe { mem::transmute::<*mut (), FatalNotifier>(notifier) };
    notifier(fatal);
}

/// The state of the interrupted code, as `_exception_entry` of [`crate::arch::trap`] saves it.
#[repr(C)]
pub struct ExceptionFrame {
    /// The general registers by number; `$0`, `$k0` and `$k1` are saved as 0.
    pub registers: [u32; 32],
    /// The high word of the multiplier.
    pub hi: u32,
    /// The low word of the multiplier.
    pub lo: u32,
    /// `CP0 Status`; restored on return.
    pub status: u32,
    /// `CP0 Cause`.
    pub cause: u32,
    /// `CP0 EPC`; restored on return.
    pub epc: u32,
    /// `CP0 BadVAddr`.
    pub badvaddr: u32,
    /// `CP0 ErrorEPC`, valid for a cache error.
    pub error_epc: u32,
}

// The offsets the assembly uses, less the 16 bytes for the arguments.
const _: () = assert!(offset_of!(ExceptionFrame, hi) == 144 - 16);
const _: () = assert!(offset_of!(ExceptionFrame, status) == 152 - 16);
const _: () = assert!(offset_of!(ExceptionFrame, epc) == 160 - 16);
const _: () = assert!(offset_of!(ExceptionFrame, error_epc) == 168 - 16);

/// The code of a vector: four instructions.
type Stub = [u32; 4];

unsafe extern "C" {
    /// Jumps to `_exception_entry` from any address.
    static exception_trampoline: Stub;
    /// The first of the vectors: memory in kseg0, aligned to 4 KiB, that the linker script keeps for them.
    static mut _exception_vectors: Stub;
}

/// Returns to the interrupted instruction: `eret`, then `nop`.
const RETURN_STUB: Stub = [0x4200_0018, 0, 0, 0];

/// The general exception vector.
const GENERAL_VECTOR: u32 = 0x180;
/// The offsets of the vectors: TLB refill, cache error, general, interrupt with `Cause.IV`.
const VECTORS: [u32; 4] = [0x000, 0x100, GENERAL_VECTOR, 0x200];

/// Returns the cached address of the memory for the vectors.
fn vectors() -> u32 {
    (&raw const _exception_vectors) as usize as u32
}

/// Installs the handler at all vectors and takes the exceptions from there; interrupts stay disabled.
pub fn install_vectors() {
    // SAFETY: the symbol is four instructions of the program, which nobody changes.
    let stub = unsafe { exception_trampoline };
    for vector in VECTORS {
        write_vector(vector, &stub);
    }
    use_vectors(vectors());
}

/// Makes exceptions return at once, as the ILA does while the DDR2 is trained: bus errors are normal then.
///
/// The vectors are fetched uncached. [`install_vectors`] ends the state.
pub fn install_ddr_training_trap() {
    write_vector(GENERAL_VECTOR, &RETURN_STUB);
    use_vectors(vectors() + addr::UNCACHED_OFFSET);
}

/// Writes the code of a vector past the caches and drops what they had of it.
fn write_vector(vector: u32, stub: &Stub) {
    let cached = vectors() + vector;
    let length = size_of::<Stub>() as u32;
    // First the data cache: a dirty line would overwrite the vector later.
    mips::dcache_writeback_invalidate_range(cached, length);
    for (address, word) in (cached + addr::UNCACHED_OFFSET..).step_by(4).zip(stub) {
        // SAFETY: the linker script keeps this memory for the vectors; the address is aligned to a word.
        unsafe { ptr::write_volatile(address as usize as *mut u32, *word) };
    }
    mips::sync();
    mips::icache_invalidate_range(cached, length);
}

/// Sets the base of the vectors and leaves the exception level of the reset, with all interrupts masked.
fn use_vectors(base: u32) {
    // SAFETY: `EBase` changes under `BEV`, as the architecture demands; the vectors at `base` are written. All
    // interrupts are off: `Status` ends as 0. The register set of an exception is the one of the code.
    unsafe {
        mips::write_status(mips::STATUS_BEV);
        mips::write_ebase(base);
        mips::write_cause(0);
        mips::write_intctl(0);
        mips::write_srsctl(0);
        mips::write_status(0);
    }
}

/// Serves an interrupt or stops the core with a report; called by `_exception_entry`.
#[unsafe(no_mangle)]
pub extern "C" fn exception_handler(frame: &mut ExceptionFrame) {
    if cause::code(frame.cause) != cause::CODE_INTERRUPT {
        stop(frame);
    }
    match mbic::dispatch(frame.cause) {
        IrqOutcome::Handled => {}
        // The source is unknown and would interrupt again at once.
        IrqOutcome::NotMine => frame.status &= !mips::STATUS_IE,
    }
}

/// Reports a panic on the LEDs, the console and to the host, then halts: the body of the panic handler of a program.
pub fn stop_on_panic(info: &PanicInfo<'_>) -> ! {
    mips::disable_interrupts();
    post::show(PostCode::Panic);
    notify(Fatal::Panic);
    let mut console = Console::attach();
    console.write_line(&mut LineBuf::new());
    let mut line = LineBuf::new();
    line.put_str("PANIC: ");
    // The message has a text only when it takes no arguments; the place of the panic tells the rest.
    line.put_str(info.message().as_str().unwrap_or("no text"));
    console.write_line(&mut line);
    if let Some(location) = info.location() {
        // The numbers go first: a long path is cut.
        let mut line = LineBuf::new();
        line.put_str("  line ").put_u32_dec(location.line()).put_str(" of ").put_str(location.file());
        console.write_line(&mut line);
    }
    // Last: the access may fail when the PCIe block is in reset.
    post::report_fatal(PostCode::Panic);
    mips::halt()
}

/// Reports the exception and halts. A second exception on the way only halts.
fn stop(frame: &ExceptionFrame) -> ! {
    static REPORTED: AtomicU32 = AtomicU32::new(0);

    if REPORTED.swap(1, Ordering::Relaxed) == 0 {
        post::show(PostCode::Exception);
        notify(Fatal::Exception);
        let mut console = Console::attach();
        let code = cause::code(frame.cause);
        console.write_line(&mut LineBuf::new());
        console.write_line(
            LineBuf::new().put_str("EXCEPTION ").put_u32_dec(code).put_str(": ").put_str(cause::name(code)),
        );
        let rows: [&[(&str, u32)]; 4] = [
            &[("  Cause    0x", frame.cause), ("  Status   0x", frame.status)],
            &[("  EPC      0x", frame.epc), ("  BadVAddr 0x", frame.badvaddr)],
            &[("  ErrorEPC 0x", frame.error_epc)],
            &[("  ra       0x", frame.registers[31]), ("  sp       0x", frame.registers[29])],
        ];
        for row in rows {
            let mut line = LineBuf::new();
            for (name, value) in row {
                line.put_str(name).put_hex_u32(*value);
            }
            console.write_line(&mut line);
        }
        // Last: the access may fail when the PCIe block is in reset.
        post::report_fatal(PostCode::Exception);
    }
    mips::halt()
}
