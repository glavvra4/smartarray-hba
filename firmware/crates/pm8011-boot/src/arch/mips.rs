//! Single instructions of the core: CP0 registers, barriers, interrupts and cache operations.

// Every function wraps inline assembly. The compiler may give an operand `$at`, the scratch register of the assembler:
// `.set noat` tells the assembler that this is meant.
#![allow(unsafe_code)]

use core::arch::asm;

use crate::cache::{CacheGeometry, lines};

/// The bit of `Status` that enables interrupts.
pub const STATUS_IE: u32 = 1;
/// The bits of `Status` that let the hardware lines 2 to 7 interrupt.
pub const STATUS_IM_HARDWARE: u32 = 0xfc00;
/// The bit of `Status` that takes exceptions from the boot vectors in the flash.
pub const STATUS_BEV: u32 = 1 << 22;
/// The bit of `Config` to `Config2` that reports the next register.
const CONFIG_MORE: u32 = 1 << 31;
/// The bit of `Config3` that reports an external interrupt controller.
const CONFIG3_VEIC: u32 = 1 << 6;

/// The `cache` operation Hit Invalidate I.
const HIT_INVALIDATE_I: u32 = 0x10;
/// The `cache` operation Hit Invalidate D.
const HIT_INVALIDATE_D: u32 = 0x11;
/// The `cache` operation Hit Writeback Invalidate D.
const HIT_WRITEBACK_INVALIDATE_D: u32 = 0x15;

macro_rules! cp0_read {
    ($($(#[$doc:meta])* $name:ident = $register:literal, $select:literal;)+) => {
        $(
            $(#[$doc])*
            #[inline]
            pub fn $name() -> u32 {
                let value: u32;
                // SAFETY: reading the register changes nothing; the code always runs in kernel mode.
                unsafe {
                    asm!(
                        ".set push",
                        ".set noat",
                        concat!("mfc0 {}, $", $register, ", ", $select),
                        ".set pop",
                        out(reg) value,
                        options(nostack),
                    );
                }
                value
            }
        )+
    };
}

macro_rules! cp0_write {
    ($($(#[$doc:meta])* $name:ident = $register:literal, $select:literal;)+) => {
        $(
            $(#[$doc])*
            ///
            /// # Safety
            ///
            /// The value keeps the code running: exceptions still reach a handler, and no interrupt is let through
            /// that has none.
            #[inline]
            pub unsafe fn $name(value: u32) {
                // SAFETY: the caller guarantees the value; `ehb` puts it into effect for what follows.
                unsafe {
                    asm!(
                        ".set push",
                        ".set noat",
                        concat!("mtc0 {}, $", $register, ", ", $select),
                        "ehb",
                        ".set pop",
                        in(reg) value,
                        options(nostack),
                    );
                }
            }
        )+
    };
}

cp0_read! {
    /// Reads `BadVAddr`, the address that caused an address or TLB error.
    read_badvaddr = 8, 0;
    /// Reads `Count`, which runs at half of the CPU clock.
    read_count = 9, 0;
    /// Reads `Status`.
    read_status = 12, 0;
    /// Reads `Cause`.
    read_cause = 13, 0;
    /// Reads `EPC`, the address where an exception returns.
    read_epc = 14, 0;
    /// Reads `PRId`, the identity of the processor.
    read_prid = 15, 0;
    /// Reads `EBase`, the base of the exception vectors with the number of the CPU.
    read_ebase = 15, 1;
    /// Reads `Config`.
    read_config = 16, 0;
    /// Reads `Config1`, the geometry of the caches and the TLB.
    read_config1 = 16, 1;
    /// Reads `Config2`.
    read_config2 = 16, 2;
    /// Reads `Config3`; it exists only when `Config2` says so.
    read_config3 = 16, 3;
}

cp0_write! {
    /// Writes `Status`.
    write_status = 12, 0;
    /// Writes `IntCtl`, the spacing of the vectors.
    write_intctl = 12, 1;
    /// Writes `SRSCtl`, the shadow register sets.
    write_srsctl = 12, 2;
    /// Writes `Cause`.
    write_cause = 13, 0;
    /// Writes `EBase`; `Status.BEV` is set meanwhile.
    write_ebase = 15, 1;
}

/// Writes `Compare`, which also clears a pending timer interrupt.
#[inline]
pub fn write_compare(value: u32) {
    // SAFETY: the register only decides when the timer interrupt becomes pending.
    unsafe {
        asm!(
            ".set push",
            ".set noat",
            "mtc0 {}, $11",
            "ehb",
            ".set pop",
            in(reg) value,
            options(nostack),
        );
    }
}

/// Returns whether `Status` and `Cause` hold the priority of an external interrupt controller instead of line masks.
pub fn has_external_interrupt_controller() -> bool {
    read_config() & CONFIG_MORE != 0
        && read_config1() & CONFIG_MORE != 0
        && read_config2() & CONFIG_MORE != 0
        && read_config3() & CONFIG3_VEIC != 0
}

/// Disables interrupts.
#[inline]
pub fn disable_interrupts() {
    // SAFETY: the code is right without interrupts.
    unsafe { asm!("di", "ehb", options(nostack)) };
}

/// Enables the interrupts that `Status` lets through.
///
/// # Safety
///
/// The exception vectors are installed.
#[inline]
pub unsafe fn enable_interrupts() {
    // SAFETY: the caller guarantees that an interrupt reaches its handler.
    unsafe { asm!("ei", "ehb", options(nostack)) };
}

/// Clears the execution hazards of the CP0 writes before it.
#[inline]
pub fn ehb() {
    // SAFETY: the instruction is only a barrier.
    unsafe { asm!("ehb", options(nostack)) };
}

/// Completes the memory accesses before it.
#[inline]
pub fn sync() {
    // SAFETY: the instruction is only a barrier.
    unsafe { asm!("sync", options(nostack)) };
}

/// Forces the load that produced `value` to retire and orders later memory accesses after it.
#[inline]
pub fn complete_load(value: u32) {
    // Without `nomem`, `readonly` and `pure` the compiler moves no access to memory across the barrier.
    // SAFETY: the branch only creates a dependency on `value` before `sync` orders later accesses.
    unsafe {
        asm!(
            ".set push",
            ".set noat",
            ".set noreorder",
            "beq {0}, $zero, 1f",
            "nop",
            "1:",
            "sync",
            ".set pop",
            in(reg) value,
            options(nostack),
        );
    }
}

/// Sleeps until an interrupt.
#[inline]
pub fn wait() {
    // SAFETY: the instruction changes no state of the program.
    unsafe { asm!("wait", options(nostack)) };
}

/// Stops the core for good.
pub fn halt() -> ! {
    disable_interrupts();
    loop {
        wait();
    }
}

/// Applies a `cache` operation to the line of an address.
///
/// # Safety
///
/// The operation loses no data that somebody needs.
#[inline]
unsafe fn cache<const OPERATION: u32>(address: u32) {
    // SAFETY: the caller guarantees that the operation is harmless.
    unsafe {
        asm!(
            ".set push",
            ".set noat",
            "cache {}, 0({})",
            ".set pop",
            const OPERATION,
            in(reg) address,
            options(nostack),
        );
    }
}

/// Writes the lines of a cached range back to memory and drops them from the data cache.
#[inline(never)]
pub fn dcache_writeback_invalidate_range(start: u32, length: u32) {
    if let Some(geometry) = CacheGeometry::data(read_config1()) {
        for address in lines(start, length, geometry.line) {
            // SAFETY: dirty lines are written back.
            unsafe { cache::<HIT_WRITEBACK_INVALIDATE_D>(address) };
        }
    }
    sync();
}

/// Drops the lines of a cached range from the data cache without writing them back.
///
/// # Safety
///
/// The range starts and ends at a line, or nobody needs what the CPU wrote to its first and last line.
#[inline(never)]
pub unsafe fn dcache_invalidate_range(start: u32, length: u32) {
    if let Some(geometry) = CacheGeometry::data(read_config1()) {
        for address in lines(start, length, geometry.line) {
            // SAFETY: the caller gives up the data of the lines.
            unsafe { cache::<HIT_INVALIDATE_D>(address) };
        }
    }
    sync();
}

/// Drops the lines of a cached range from the instruction cache.
pub fn icache_invalidate_range(start: u32, length: u32) {
    if let Some(geometry) = CacheGeometry::instruction(read_config1()) {
        for address in lines(start, length, geometry.line) {
            // SAFETY: the instruction cache has no data of its own.
            unsafe { cache::<HIT_INVALIDATE_I>(address) };
        }
    }
    sync();
    ehb();
}
