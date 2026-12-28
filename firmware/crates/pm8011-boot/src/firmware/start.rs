//! The reset vector and the start of the cores in place of the ILA.
//!
//! The order follows the ILA (`re/registers/pm8011-memory-uart-boot.md`, 2 and 8). All cores start at `0xbfc0_0000`:
//! core 2 goes on to `rust_boot_main`, the others answer the mailbox and sleep. Unlike the ILA, the boot vectors at
//! `0x200..0x480` are occupied, so an early exception ends with a POST code and not with a silent restart.

// The module is assembly; nothing else can run before the stack exists.
#![allow(unsafe_code)]

use core::arch::global_asm;
use core::mem::offset_of;

use pm8011_boot::post::PostCode;
use pm8011_pac::pcie::WrapperRegisters;
use pm8011_pac::{addr, gpio, mailbox, mbic};

// The assembler gets `.set mips32r2` explicitly: not every pass over module-level assembly knows the target features.
global_asm!(
    r#"
    .section .text.boot, "ax", @progbits
    .set push
    .set mips32r2
    .set noreorder
    .set noat

    .globl  _start
    .type   _start, @function
_start:
    mfc0    $k0, $12
    ext     $k0, $k0, 19, 1             # Status.NMI
    bnez    $k0, _nmi_handler
    nop
    b       _boot
    nop

    .org    0x200                       # TLB refill
    b       _early_exception
    nop
    .org    0x280
    b       _early_exception
    nop
    .org    0x300                       # cache error
    b       _early_exception
    nop
    .org    0x380                       # everything else
    b       _early_exception
    nop
    .org    0x400                       # interrupt with Cause.IV
    b       _early_exception
    nop
    .org    0x480                       # EJTAG debug
    b       _early_exception
    nop

_nmi_handler:
    li      $k0, {mbic}
    lw      $k0, {nmi_vector}($k0)
    beqz    $k0, 1f
    nop
    jr      $k0
    nop
1:  wait
    b       1b
    nop

_early_exception:
    li      $t0, {gpio}
    lw      $t2, {gpio_mode}($t0)
    li      $t1, {led_outputs}
    ins     $t2, $t1, 0, 16
    sw      $t2, {gpio_mode}($t0)
    li      $t1, {early_exception}
    xori    $t2, $t1, 0xff
    sw      $t2, {gpio_clear}($t0)
    sw      $t1, {gpio_set}($t0)
    li      $t0, {pcie_wrapper}
    li      $t1, {early_exception_scratchpad}
    sw      $t1, {scratchpad}($t0)
1:  wait
    b       1b
    nop

_boot:
    li      $t0, 0x00400002             # BEV, EXL
    mtc0    $t0, $12
    ehb
    mtc0    $zero, $18                  # WatchLo
    li      $t0, 7
    mtc0    $t0, $19                    # WatchHi: clears the latched bits
    mtc0    $zero, $13                  # Cause
    mtc0    $zero, $9                   # Count
    li      $t0, -1
    mtc0    $t0, $11                    # Compare
    ehb

    li      $t0, {mbic}
    lw      $t0, 0($t0)
    andi    $t0, $t0, {core_id_mask}
    li      $t1, {boot_core}
    bne     $t0, $t1, _secondary_park
    nop

    # kseg0 becomes cached, under the condition of the ILA.
    mfc0    $t0, $15
    ext     $t0, $t0, 16, 8             # PRId: the company
    beqz    $t0, 1f
    nop
    mfc0    $t0, $16
    li      $t1, 3
    ins     $t0, $t1, 0, 3              # Config.K0
    mtc0    $t0, $16
    ehb
1:
    # Invalidate every line of both caches: a zero tag by index.
    mfc0    $t0, $16, 1
    mtc0    $zero, $28, 0               # TagLo, TagHi of the I-cache
    mtc0    $zero, $29, 0
    mtc0    $zero, $28, 2               # TagLo, TagHi of the D-cache
    mtc0    $zero, $29, 2
    ehb
    ext     $t1, $t0, 19, 3             # IL
    beqz    $t1, 2f
    nop
    li      $t2, 2
    sllv    $t1, $t2, $t1               # the line
    ext     $t3, $t0, 22, 3             # IS
    li      $t4, 64
    sllv    $t3, $t4, $t3               # the sets
    ext     $t4, $t0, 16, 3             # IA
    addiu   $t4, $t4, 1
    mul     $t3, $t3, $t4
    mul     $t3, $t3, $t1               # the size
    lui     $t5, 0x8000
    addu    $t3, $t3, $t5
1:  cache   8, 0($t5)                   # Index Store Tag I
    addu    $t5, $t5, $t1
    bne     $t5, $t3, 1b
    nop
2:
    ext     $t1, $t0, 10, 3             # DL
    beqz    $t1, 2f
    nop
    li      $t2, 2
    sllv    $t1, $t2, $t1
    ext     $t3, $t0, 13, 3             # DS
    li      $t4, 64
    sllv    $t3, $t4, $t3
    ext     $t4, $t0, 7, 3              # DA
    addiu   $t4, $t4, 1
    mul     $t3, $t3, $t4
    mul     $t3, $t3, $t1
    lui     $t5, 0x8000
    addu    $t3, $t3, $t5
1:  cache   9, 0($t5)                   # Index Store Tag D
    addu    $t5, $t5, $t1
    bne     $t5, $t3, 1b
    nop
2:
    sync
    ehb

    # Clear the TLB, if there is one: every entry invalid, each with an address of its own.
    mfc0    $t0, $16
    ext     $t0, $t0, 7, 3              # Config.MT
    li      $t1, 1
    bne     $t0, $t1, 2f
    nop
    mfc0    $t0, $16, 1
    ext     $t0, $t0, 25, 6             # the last entry
    mtc0    $zero, $2                   # EntryLo0
    mtc0    $zero, $3                   # EntryLo1
    mtc0    $zero, $5                   # PageMask
    mtc0    $zero, $6                   # Wired
    sll     $t2, $t0, 14
    lui     $t1, 0x8000
    or      $t1, $t1, $t2
1:  mtc0    $t1, $10                    # EntryHi
    mtc0    $t0, $0                     # Index
    ehb
    tlbwi
    addiu   $t1, $t1, -0x4000
    bnez    $t0, 1b
    addiu   $t0, $t0, -1
    ehb
2:
    lui     $t0, %hi(__sidata)
    addiu   $t0, $t0, %lo(__sidata)
    lui     $t1, %hi(__sdata)
    addiu   $t1, $t1, %lo(__sdata)
    lui     $t2, %hi(__edata)
    addiu   $t2, $t2, %lo(__edata)
    beq     $t1, $t2, 2f
    nop
1:  lw      $t3, 0($t0)
    addiu   $t0, $t0, 4
    addiu   $t1, $t1, 4
    bne     $t1, $t2, 1b
    sw      $t3, -4($t1)
2:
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
    lui     $sp, %hi(_stack_top - 16)   # O32: the caller owns 16 bytes for the arguments
    addiu   $sp, $sp, %lo(_stack_top - 16)
    move    $gp, $zero
    move    $fp, $zero
    jal     rust_boot_main
    nop
1:  wait
    b       1b
    nop

    # $t0 is the number of the core. Cores 0 and 4 answer the mailbox; another number has no words in it.
    # Until the end of the handshake the core polls: with interrupts masked `wait` would not return.
_secondary_park:
    andi    $t1, $t0, 0x3fb
    bnez    $t1, 3f
    nop
    li      $t2, {park_command}
    sll     $t1, $t0, 1
    subu    $t2, $t2, $t1               # the command word; the answer is the word before it
    li      $t4, {command_start}
1:  lw      $t3, 0($t2)
    bne     $t3, $t4, 1b
    nop
    li      $t3, {answer_started}
    sw      $t3, -4($t2)
    sync
    li      $t4, {command_continue}
2:  lw      $t3, 0($t2)
    bne     $t3, $t4, 2b
    nop
    li      $t3, {answer_running}
    sw      $t3, -4($t2)
    sync
3:  wait
    b       3b
    nop

    .set pop
    .text
    "#,
    mbic = const addr::MBIC_LOCAL,
    nmi_vector = const offset_of!(mbic::RegisterBlock, nmi_vector),
    core_id_mask = const mbic::CORE_ID_MASK,
    boot_core = const mbic::CoreId::Aap1 as u32,
    gpio = const addr::GPIO,
    gpio_mode = const offset_of!(gpio::RegisterBlock, mode),
    gpio_set = const offset_of!(gpio::RegisterBlock, set),
    gpio_clear = const offset_of!(gpio::RegisterBlock, clear),
    led_outputs = const gpio::LED_MODE_OUTPUT,
    early_exception = const PostCode::EarlyException as u32,
    early_exception_scratchpad = const PostCode::EarlyException.scratchpad(),
    pcie_wrapper = const addr::PCIE_WRAPPER,
    scratchpad = const offset_of!(WrapperRegisters, scratchpad),
    park_command = const SECONDARY_MAILBOX + offset_of!(mailbox::Mailbox, iop_command) as u32,
    command_start = const mailbox::COMMAND_START,
    command_continue = const mailbox::COMMAND_CONTINUE,
    answer_started = const mailbox::ANSWER_STARTED,
    answer_running = const mailbox::ANSWER_RUNNING,
);

/// The start-up mailbox as cores 0 and 4 see it: the shared SRAM is at `0xbfc0_0000` for them.
const SECONDARY_MAILBOX: u32 = 0xbfc0_0400;
