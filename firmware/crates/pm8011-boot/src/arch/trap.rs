//! The exception entry, which `crate::exception` puts behind the vectors.

// The module is assembly: it saves the registers before any other code runs.
#![allow(unsafe_code)]

use core::arch::global_asm;

// The assembler gets `.set mips32r2` explicitly: not every pass over module-level assembly knows the target features.
global_asm!(
    r#"
    # The code that `exception::install_vectors` copies to the vectors: it does not depend on its address.
    .section .text.exception, "ax", @progbits
    .set push
    .set mips32r2
    .set noreorder
    .set noat

    .balign 4
    .globl  exception_trampoline
exception_trampoline:
    lui     $k0, %hi(_exception_entry)
    addiu   $k0, $k0, %lo(_exception_entry)
    jr      $k0
    nop

    # Saves an `ExceptionFrame` at 16($sp) of a stack of its own, so a broken $sp does no harm. An exception inside
    # the handler starts at the same top again; `exception_handler` notices that and stops.
    .globl  _exception_entry
    .type   _exception_entry, @function
_exception_entry:
    lui     $k0, %hi(_exception_stack_top - 176)
    addiu   $k0, $k0, %lo(_exception_stack_top - 176)
    sw      $zero, 16($k0)
    sw      $1, 20($k0)
    sw      $2, 24($k0)
    sw      $3, 28($k0)
    sw      $4, 32($k0)
    sw      $5, 36($k0)
    sw      $6, 40($k0)
    sw      $7, 44($k0)
    sw      $8, 48($k0)
    sw      $9, 52($k0)
    sw      $10, 56($k0)
    sw      $11, 60($k0)
    sw      $12, 64($k0)
    sw      $13, 68($k0)
    sw      $14, 72($k0)
    sw      $15, 76($k0)
    sw      $16, 80($k0)
    sw      $17, 84($k0)
    sw      $18, 88($k0)
    sw      $19, 92($k0)
    sw      $20, 96($k0)
    sw      $21, 100($k0)
    sw      $22, 104($k0)
    sw      $23, 108($k0)
    sw      $24, 112($k0)
    sw      $25, 116($k0)
    sw      $zero, 120($k0)
    sw      $zero, 124($k0)
    sw      $28, 128($k0)
    sw      $29, 132($k0)
    sw      $30, 136($k0)
    sw      $31, 140($k0)
    mfhi    $t0
    sw      $t0, 144($k0)
    mflo    $t0
    sw      $t0, 148($k0)
    mfc0    $t0, $12                    # Status
    sw      $t0, 152($k0)
    mfc0    $t0, $13                    # Cause
    sw      $t0, 156($k0)
    mfc0    $t0, $14                    # EPC
    sw      $t0, 160($k0)
    mfc0    $t0, $8                     # BadVAddr
    sw      $t0, 164($k0)
    mfc0    $t0, $30                    # ErrorEPC
    sw      $t0, 168($k0)
    move    $sp, $k0
    jal     exception_handler
    addiu   $a0, $sp, 16

    lw      $t0, 144($sp)
    mthi    $t0
    lw      $t0, 148($sp)
    mtlo    $t0
    lw      $t0, 152($sp)
    mtc0    $t0, $12
    lw      $t0, 160($sp)
    mtc0    $t0, $14
    ehb
    lw      $1, 20($sp)
    lw      $2, 24($sp)
    lw      $3, 28($sp)
    lw      $4, 32($sp)
    lw      $5, 36($sp)
    lw      $6, 40($sp)
    lw      $7, 44($sp)
    lw      $8, 48($sp)
    lw      $9, 52($sp)
    lw      $10, 56($sp)
    lw      $11, 60($sp)
    lw      $12, 64($sp)
    lw      $13, 68($sp)
    lw      $14, 72($sp)
    lw      $15, 76($sp)
    lw      $16, 80($sp)
    lw      $17, 84($sp)
    lw      $18, 88($sp)
    lw      $19, 92($sp)
    lw      $20, 96($sp)
    lw      $21, 100($sp)
    lw      $22, 104($sp)
    lw      $23, 108($sp)
    lw      $24, 112($sp)
    lw      $25, 116($sp)
    lw      $28, 128($sp)
    lw      $30, 136($sp)
    lw      $31, 140($sp)
    lw      $29, 132($sp)
    eret
    nop

    .set pop
    .text
    "#,
);
