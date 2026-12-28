//! The entry of a program that the ILA calls (`0xbfc018b0`) or a debugger jumps to.
//!
//! The clocks, the caches, the TLB, the address windows and the DDR2 stay as the ILA set them up: the code already runs
//! from this DDR2. The ILA writes the data cache back before the call; a debugger has to do it, and to invalidate the
//! instruction cache.
//!
//! The entry is a macro and not a function of the library: it refers to symbols that only a payload has, so any other
//! program with this library would not link.

use core::mem::offset_of;

use pm8011_pac::{addr, mbic};

/// The registers at the entry: they tell who made the call. `_payload_start` puts them on the new stack.
#[repr(C)]
pub struct EntryContext {
    /// The return address; the ILA leaves `0xbfc018b8`.
    pub ra: u32,
    /// The stack pointer.
    pub sp: u32,
    /// The global pointer.
    pub gp: u32,
    /// `CP0 Status`.
    pub status: u32,
}

/// The numbers the assembly of [`payload_entry!`](crate::payload_entry) needs.
pub struct EntryLayout;

impl EntryLayout {
    /// The register with the number of the core.
    pub const CORE_ID: u32 = addr::MBIC_LOCAL;
    /// The mask of the number.
    pub const CORE_ID_MASK: u32 = mbic::CORE_ID_MASK;
    /// The core that runs the program.
    pub const BOOT_CORE: u32 = mbic::CoreId::Aap1 as u32;
    /// The stack `_payload_start` takes: 16 bytes for the arguments, which the caller owns in O32, and the context.
    pub const FRAME: usize = 16 + size_of::<EntryContext>();
    /// The place of [`EntryContext::ra`] in the frame.
    pub const RA: usize = 16 + offset_of!(EntryContext, ra);
    /// The place of [`EntryContext::sp`] in the frame.
    pub const SP: usize = 16 + offset_of!(EntryContext, sp);
    /// The place of [`EntryContext::gp`] in the frame.
    pub const GP: usize = 16 + offset_of!(EntryContext, gp);
    /// The place of [`EntryContext::status`] in the frame.
    pub const STATUS: usize = 16 + offset_of!(EntryContext, status);
}

// O32 aligns the stack to 8 bytes.
const _: () = assert!(EntryLayout::FRAME & 7 == 0);

/// Defines `_payload_start`, the first code of a program that is linked with `link-payload.x`.
///
/// It clears `.bss`, takes the stack of the linker script and calls
/// `extern "C" fn rust_payload_main(entry: &EntryContext) -> !`, which the program defines with `no_mangle`. The crate
/// that uses the macro needs the feature `asm_experimental_arch`.
#[macro_export]
macro_rules! payload_entry {
    () => {
        // The module is assembly; nothing else can run before the stack exists.
        #[allow(unsafe_code)]
        mod payload_entry {
            use $crate::arch::payload::EntryLayout;

            // The assembler gets `.set mips32r2` explicitly: not every pass over module-level assembly knows the
            // target features.
            ::core::arch::global_asm!(
                r#"
    .section .text.payload, "ax", @progbits
    .set push
    .set mips32r2
    .set noreorder

    .globl  _payload_start
    .type   _payload_start, @function
_payload_start:
    mfc0    $t4, $12                    # Status, before `di` changes it
    di
    ehb
    li      $t0, {core_id}
    lw      $t0, 0($t0)
    andi    $t0, $t0, {core_id_mask}
    li      $t1, {boot_core}
    bne     $t0, $t1, 3f                # the memory below belongs to the boot core
    nop

    lui     $t1, %hi(__sbss)
    addiu   $t1, $t1, %lo(__sbss)
    lui     $t2, %hi(__ebss)
    addiu   $t2, $t2, %lo(__ebss)
    beq     $t1, $t2, 2f
    nop
1:  addiu   $t1, $t1, 4
    bne     $t1, $t2, 1b
    sw      $zero, -4($t1)
2:
    lui     $t0, %hi(_stack_top - {frame})
    addiu   $t0, $t0, %lo(_stack_top - {frame})
    sw      $ra, {ra}($t0)
    sw      $sp, {sp}($t0)
    sw      $gp, {gp}($t0)
    sw      $t4, {status}($t0)
    move    $sp, $t0
    move    $gp, $zero
    move    $fp, $zero
    jal     rust_payload_main
    addiu   $a0, $sp, 16                # the context
3:  wait
    b       3b
    nop

    .set pop
    .text
    "#,
                core_id = const EntryLayout::CORE_ID,
                core_id_mask = const EntryLayout::CORE_ID_MASK,
                boot_core = const EntryLayout::BOOT_CORE,
                frame = const EntryLayout::FRAME,
                ra = const EntryLayout::RA,
                sp = const EntryLayout::SP,
                gp = const EntryLayout::GP,
                status = const EntryLayout::STATUS,
            );
        }
    };
}
