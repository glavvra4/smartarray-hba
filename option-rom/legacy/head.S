/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * PM8011-HBA 16-bit Legacy BIOS Option ROM entry points & low-level helpers.
 *
 * Includes:
 *  - PCI Option ROM header (55 AA), PCIR (103c:323a), $PnP Expansion Header
 *  - POST init_entry, BBS BCV entry, and zero-clobber chaining INT 13h ISR
 *  - Self-contained 16->32->16-bit Protected Mode MMIO thunk (stack GDT,
 *    clean 64 KiB limit restore on exit)
 *  - BAR4 32-bit I/O, PCI BIOS (INT 1Ah), BDA/IVT/far-copy, INT 10h output
 *
 * Calls between this file and the C code follow -mregparm=3 (see Makefile):
 * the first three arguments are in EAX, EDX and ECX, the rest is on the stack
 * and stays there for the caller to remove. An argument narrower than 32 bits
 * has undefined upper bits. The result is in EAX; EBX, ESI, EDI, EBP, DS, ES
 * and DF = 0 are preserved. C functions are called with calll and helpers
 * return with retl; the upper half of ESP is always zero.
 *
 * Sections: .init.text is gone after POST (see rom.ld), so only code that runs
 * inside pm8011_rom_init() may be there. Everything else is in .rom.head or .text.
 */

	.code16

/* Must match pm8011_bios.h */
.equ PM8011_BIOS_STATE_OFF,	0x0040
.equ PM8011_BIOS_STACK_TOP,	0x3000
.equ PM8011_SCRATCH_CALLER_SP,	0x0000
.equ PM8011_SCRATCH_CALLER_SS,	0x0002
.equ PM8011_SCRATCH_ORIG_OFF,	0x0004
.equ PM8011_SCRATCH_ORIG_SEG,	0x0006
.equ PM8011_SCRATCH_FIRST_DRV,	0x0008
.equ PM8011_SCRATCH_NUM_DRV,	0x0009
.equ PM8011_SCRATCH_ORIG_INT15,	0x0010
.equ ROM_SIZE_BLOCKS,		0x0002	/* ROM header: size in 512-byte blocks */
.equ BDA_EBDA_SEG,		0x000e
.equ BDA_BASE_MEM_KB,		0x0013

/* =========================================================================
 * Option ROM Header, PCIR, and $PnP Expansion Header
 * ========================================================================= */
	.section .rom.head, "ax"
	.global rom_header
rom_header:
	.byte 0x55, 0xaa		/* 0x00: Option ROM signature */
	.byte 0x00			/* 0x02: Size in 512B blocks (fixrom.py) */
	jmp rom_init_entry		/* 0x03: POST init entry */

	.org 0x18
	.word pcir_header		/* 0x18: Offset to PCIR */
	.word pnp_header		/* 0x1A: Offset to $PnP */
	.word 0x0000, 0x0000		/* 0x1C..0x1F: Pad to 0x20 */

	/* 0x20: PCI Data Structure (24 bytes, PCI Firmware Spec 3.0) */
	.org 0x20
pcir_header:
	.ascii "PCIR"			/* +0x00: Signature */
	.word 0x103c			/* +0x04: Vendor ID (HPE) */
	.word 0x323a			/* +0x06: Device ID (PM8011) */
	.word 0x0000			/* +0x08: VPD / Device List pointer */
	.word 24			/* +0x0A: Structure length */
	.byte 0x00			/* +0x0C: Structure revision */
	.byte 0x00, 0x07, 0x01		/* +0x0D: Class (ProgIF=0, Sub=07 SAS, Base=01) */
	.word 0x0000			/* +0x10: Image length in 512B blocks (fixrom.py) */
	.word 0x0001			/* +0x12: Code revision */
	.byte 0x00			/* +0x14: Code type (x86 PC-AT) */
	.byte 0x80			/* +0x15: Indicator (last image) */
	.word 0x0000			/* +0x16: Reserved */

	/* 0x40: $PnP Expansion Header (32 bytes, 16-byte aligned, BBS 1.01) */
	.org 0x40
	.global pnp_header
pnp_header:
	.ascii "$PnP"			/* +0x00: Signature */
	.byte 0x01			/* +0x04: Structure revision */
	.byte 0x02			/* +0x05: Length in 16-byte paragraphs (32 B) */
	.word 0x0000			/* +0x06: Next header offset */
	.byte 0x00			/* +0x08: Reserved */
	.byte 0x00			/* +0x09: Checksum (patched by fixrom.py) */
	.long 0x103c323a		/* +0x0A: Device identifier (LE bytes 3a 32 3c 10) */
	.word pnp_mfg_str		/* +0x0E: Manufacturer string offset */
	.word pnp_prod_str		/* +0x10: Product string offset */
	.byte 0x01, 0x07, 0x00		/* +0x12: Device type (Base=01, Sub=07 SAS, ProgIF=00) */
	.byte 0xe4			/* +0x15: Device indicators (IPL/BCV/DDIM/shadow) */
	.word rom_bcv_entry		/* +0x16: Boot Connection Vector (BCV) */
	.word 0x0000			/* +0x18: Disconnect Vector (DV) */
	.word 0x0000			/* +0x1A: Bootstrap Entry Vector (BEV) */
	.word 0x0000			/* +0x1C: Reserved */
	.word 0x0000			/* +0x1E: Static Resource Info Vector */

	.section .rodata.cs, "a"
	.global pnp_mfg_str
pnp_mfg_str:
	.asciz "PM8011"
	.global pnp_prod_str
pnp_prod_str:
	.asciz "PM8011 Open HBA (SAS/SATA)"

	/* Writable only during POST init_entry; read-only via %cs: afterward */
	.section .data.rom, "aw"
	.global g_state_seg
g_state_seg:
	.word 0x0000
	.global g_init_done
g_init_done:				/* 1 = POST init has run and .init.* is given up */
	.byte 0x00

/* =========================================================================
 * Option ROM Entry Points: POST init_entry, BBS BCV, INT 13h ISR
 * ========================================================================= */
	.section .rom.head, "ax"

/*
 * PCI Option ROM POST initialization entry.
 * On entry: AX = PCI Bus/Device/Function (BDF).
 * Returns:  AX = 0x0120 (BBS 1.01 DDIM: IPL + INT 13h block device attached)
 *           when num_drives > 0, or AX = 0x0000 when 0/skipped;
 *           all other registers preserved.
 *
 * The first call gives up the init part of the ROM (DDIM runtime shrink). A later
 * call must not enter it, because the memory may belong to another ROM by then.
 */
	.global rom_init_entry
rom_init_entry:
	pushal
	pushw %ds
	pushw %es
	pushfw
	cld

	xorw %dx, %dx			/* the AX to return */
	cmpb $0, %cs:g_init_done
	jne .Linit_return

	/* Ensure A20 is enabled so MMIO above 1 MiB (BAR0) is reachable */
	call bios_enable_a20_raw

	/* Align DS = ES = SS (caller's stack segment) for early stack-only probe */
	movw %ss, %dx
	movw %dx, %ds
	movw %dx, %es
	movzwl %sp, %esp

	calll pm8011_rom_init		/* bdf is in AX since the entry */

	/* BBS 1.01 DDIM status */
	xorw %dx, %dx
	testb %al, %al
	jz 1f
	movw $0x0120, %dx
1:
	/*
	 * Shrink the ROM to its runtime part. In write-protected shadow RAM the flag
	 * does not stick, and then neither the size nor the checksum may change.
	 */
	movb $1, %cs:g_init_done
	cmpb $0, %cs:g_init_done
	je .Linit_return
	movb $__runtime_blocks, %cs:ROM_SIZE_BLOCKS

	/* rom.ld keeps the last byte of the runtime part free for its 8-bit checksum */
	xorw %si, %si
	movw $__runtime_end - 1, %cx
	xorb %al, %al
2:
	subb %cs:(%si), %al
	incw %si
	loop 2b
	movb %al, %cs:(%si)

.Linit_return:
	/* Patch saved AX inside pushal frame ([sp+34]) */
	movw %sp, %bp
	movw %dx, 34(%bp)

	popfw
	popw %es
	popw %ds
	popal
	lretw

	.section .init.text, "ax"

/*
 * Switch onto the reserved state_seg private stack and run pm8011_init_controller.
 *
 * uint8_t bios_run_on_state_stack(uint16_t state_seg, uint16_t bdf,
 *                                 uint32_t bar0, uint32_t ctmem,
 *                                 uint16_t bar4, uint8_t has_bar4)
 */
	.global bios_run_on_state_stack
bios_run_on_state_stack:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	pushl %edi
	pushw %ds
	pushw %es

	/* Read stack arguments before switching SS:ESP; EDX (bdf) and ECX (bar0) stay */
	movl 8(%bp), %ebx		/* ctmem */
	movzwl 12(%bp), %esi		/* bar4 */
	movzbl 16(%bp), %edi		/* has_bar4 */

	/* Save caller SS:SP in state_seg scratch */
	movw %ax, %ds
	movw %sp, PM8011_SCRATCH_CALLER_SP
	movw %ss, PM8011_SCRATCH_CALLER_SS

	/* Switch to private stack in state_seg (SS == DS == ES == state_seg) */
	cli
	movw %ax, %ss
	movl $PM8011_BIOS_STACK_TOP, %esp
	movw %ax, %es
	sti
	cld

	/* Call pm8011_init_controller(st, bdf, bar0, ctmem, bar4, has_bar4) */
	pushl %edi			/* has_bar4 */
	pushl %esi			/* bar4 */
	pushl %ebx			/* ctmem */
	movl $PM8011_BIOS_STATE_OFF, %eax	/* st */
	calll pm8011_init_controller

	/* Restore caller stack; the arguments above go with the private one */
	cli
	movw PM8011_SCRATCH_CALLER_SS, %ss
	movzwl PM8011_SCRATCH_CALLER_SP, %esp
	sti

	popw %es
	popw %ds
	popl %edi
	popl %esi
	popl %ebx
	popl %ebp
	retl

	.section .text, "ax"

/*
 * BBS Boot Connection Vector (BCV) entry.
 * Hooks IVT INT 13h and increments BDA 0x40:0x75 if drives were discovered.
 * Returns: AX = 0x0000 via retf; all other registers preserved.
 */
	.global rom_bcv_entry
rom_bcv_entry:
	pushal
	pushw %ds
	pushw %es
	pushfw

	movw %cs:g_state_seg, %ax
	testw %ax, %ax
	jz .Lbcv_done

	/* pm8011_rom_bcv() does nothing when the state holds no drives */
	movw %ax, %ds

	/* Switch to private stack in state_seg */
	cli
	movw %sp, PM8011_SCRATCH_CALLER_SP
	movw %ss, PM8011_SCRATCH_CALLER_SS
	movw %ax, %ss
	movl $PM8011_BIOS_STACK_TOP, %esp
	movw %ax, %es
	sti
	cld

	movl $PM8011_BIOS_STATE_OFF, %eax	/* st */
	calll pm8011_rom_bcv

	cli
	movw PM8011_SCRATCH_CALLER_SS, %ss
	movzwl PM8011_SCRATCH_CALLER_SP, %esp
	sti

.Lbcv_done:
	popfw
	popw %es
	popw %ds
	popal
	xorw %ax, %ax
	lretw

/*
 * INT 13h Interrupt Service Routine.
 *
 * Fast path: if DL is outside [first_drive, first_drive + num_drives),
 * chains directly to orig_int13 with all registers, flags, and stack intact.
 *
 * Our drives: switches to private stack in state_seg, builds struct bios_regs,
 * enables interrupts (for BDA timer tick), calls int13_dispatch(), updates
 * caller registers & IRET CF, and returns via iretw.
 */
	.global int13_isr
int13_isr:
	pushfw
	cli				/* a chained "pushf; lcall" enters with IF = 1 */
	pushw %ds
	pushw %ax

	movw %cs:g_state_seg, %ax
	testw %ax, %ax
	jz .Lchain_uninit

	movw %ax, %ds
	movb PM8011_SCRATCH_FIRST_DRV, %al
	cmpb %al, %dl
	jb .Lchain
	/* Compare DL - first with the count: first + count may overflow 8 bits */
	negb %al
	addb %dl, %al
	cmpb PM8011_SCRATCH_NUM_DRV, %al
	jae .Lchain

	/* --- Drive belongs to PM8011-HBA --- */
	/* Caller stack: [+0]=orig_ax, [+2]=orig_ds, [+4]=pushfw, [+6]=IP, [+8]=CS, [+10]=IRET_FLAGS */
	movw %sp, PM8011_SCRATCH_CALLER_SP
	movw %ss, PM8011_SCRATCH_CALLER_SS

	/* Switch to private stack in state_seg */
	movw %ds, %ax
	movw %ax, %ss
	movl $PM8011_BIOS_STACK_TOP, %esp

	/* Save full 32-bit GPRs (preserving high 16 bits for 32-bit callers) + ES */
	pushal
	pushw %es

	/* Allocate struct bios_regs (20 bytes) at (%bp) */
	subl $20, %esp
	movl %esp, %ebp

	/* Populate bios_regs */
	movw %bx, 2(%bp)		/* r->bx */
	movw %cx, 4(%bp)		/* r->cx */
	movw %dx, 6(%bp)		/* r->dx */
	movw %si, 8(%bp)		/* r->si */
	movw %di, 10(%bp)		/* r->di */
	movw 30(%bp), %ax		/* saved caller BP from pushal */
	movw %ax, 12(%bp)		/* r->bp */
	movw 20(%bp), %ax		/* saved caller ES */
	movw %ax, 16(%bp)		/* r->es */

	/* Fetch orig_ax, orig_ds, and IRET_FLAGS from caller stack */
	movw PM8011_SCRATCH_CALLER_SS, %es
	movw PM8011_SCRATCH_CALLER_SP, %si
	movw %es:0(%si), %ax
	movw %ax, 0(%bp)		/* r->ax */
	movw %es:2(%si), %ax
	movw %ax, 14(%bp)		/* r->ds */
	movw %es:10(%si), %ax
	movw %ax, 18(%bp)		/* r->flags */

	/* Prepare C environment: ES = DS = SS = state_seg, DF = 0, IF = 1 */
	movw %ds, %ax
	movw %ax, %es
	cld
	sti

	movl $PM8011_BIOS_STATE_OFF, %eax	/* arg1: struct pm8011_bios_state *st */
	movl %ebp, %edx				/* arg2: struct bios_regs *r */
	calll int13_dispatch

	cli

	/* Write back r->ax, r->ds, r->flags to caller stack */
	movw PM8011_SCRATCH_CALLER_SS, %es
	movw PM8011_SCRATCH_CALLER_SP, %si
	movw 0(%bp), %ax
	movw %ax, %es:0(%si)		/* caller orig_ax slot */
	movw 14(%bp), %ax
	movw %ax, %es:2(%si)		/* caller orig_ds slot */
	movw 18(%bp), %ax
	movw %ax, %es:10(%si)		/* caller IRET_FLAGS */

	/* Patch low 16 bits of saved GPRs and ES from bios_regs */
	movw 16(%bp), %ax
	movw %ax, 20(%bp)		/* ES */
	movw 10(%bp), %ax
	movw %ax, 22(%bp)		/* DI */
	movw 8(%bp), %ax
	movw %ax, 26(%bp)		/* SI */
	movw 12(%bp), %ax
	movw %ax, 30(%bp)		/* BP */
	movw 2(%bp), %ax
	movw %ax, 38(%bp)		/* BX */
	movw 6(%bp), %ax
	movw %ax, 42(%bp)		/* DX */
	movw 4(%bp), %ax
	movw %ax, 46(%bp)		/* CX */
	movw 0(%bp), %ax
	movw %ax, 50(%bp)		/* AX */

	/* Tear down bios_regs and restore ES + 32-bit GPRs */
	addl $20, %esp
	popw %es
	popal

	/* Restore caller stack without touching any GPR */
	movw PM8011_SCRATCH_CALLER_SS, %ss
	movw PM8011_SCRATCH_CALLER_SP, %sp

	/* Pop updated AX and DS, discard pushfw, return to caller */
	popw %ax
	popw %ds
	addw $2, %sp
	iretw

.Lchain:
	/*
	 * Rearrange caller stack so lretw jumps to orig_int13_seg:orig_int13_off
	 * with all GPRs, DS, FLAGS, and IRET frame 100% untouched.
	 * Entry stack: [sp+0]=orig_ax, [sp+2]=orig_ds, [sp+4]=orig_flags
	 * After sub $4, sp and push bp:
	 *   [bp+0]=saved_bp, [bp+2]=new_flags, [bp+4]=new_ds, [bp+6]=new_ax,
	 *   [bp+8]=orig_off, [bp+10]=orig_seg  (where orig_ax was [bp+6],
	 *   orig_ds was [bp+8], orig_flags was [bp+10]).
	 */
	subw $4, %sp
	pushw %bp
	movw %sp, %bp
	movw 10(%bp), %ax		/* orig_flags */
	movw %ax, 2(%bp)
	movw 8(%bp), %ax		/* orig_ds */
	movw %ax, 4(%bp)
	movw PM8011_SCRATCH_ORIG_OFF, %ax
	movw %ax, 8(%bp)
	movw PM8011_SCRATCH_ORIG_SEG, %ax
	movw %ax, 10(%bp)
	popw %bp
	popfw
	popw %ds
	popw %ax
	lretw

.Lchain_uninit:
	popw %ax
	popw %ds
	popfw
	iretw

/*
 * INT 12h (Get Memory Size) for a BIOS that answers from its own copy:
 * AX = BDA 40:13, all other registers and the caller's flags preserved.
 */
	.global int12_isr
int12_isr:
	pushw %ds
	pushw $0x0040
	popw %ds
	movw BDA_BASE_MEM_KB, %ax
	popw %ds
	iretw

/*
 * INT 15h for a BIOS that answers AH = C1h (Return EBDA Segment) from its own
 * copy: ES = BDA 40:0E, CF = 0. Every other function goes to the original
 * handler with all registers, flags and the IRET frame untouched.
 */
	.global int15_isr
int15_isr:
	pushl %eax			/* room for the address of the original handler */
	pushfw
	cmpb $0xc1, %ah
	je 1f

	pushw %bp
	movw %sp, %bp			/* [bp+2] = flags, [bp+4] = the room */
	pushw %ds
	pushl %eax
	movw %cs:g_state_seg, %ds
	movl PM8011_SCRATCH_ORIG_INT15, %eax
	movl %eax, 4(%bp)
	popl %eax
	popw %ds
	popw %bp
	popfw
	lretw
1:
	popfw
	popl %eax
	pushw $0x0040
	popw %es
	movw %es:BDA_EBDA_SEG, %es
	pushw %bp
	movw %sp, %bp
	andb $0xfe, 6(%bp)		/* CF in the caller's IRET flags */
	popw %bp
	iretw

/* =========================================================================
 * Self-Contained 16->32->16-bit Protected Mode MMIO Thunk
 *
 * Immune to bootloader/BIOS Unreal Mode segment-limit clobbering and
 * restores pristine 64 KiB real-mode limits (selector 0x10) on exit.
 * ========================================================================= */

/* uint32_t pm8011_mmio_read32(uint32_t phys_addr) */
	.global pm8011_mmio_read32
pm8011_mmio_read32:
	pushl %ebx
	pushl %esi
	xorw %si, %si			/* 0 = read */
	jmp 1f

/* void pm8011_mmio_write32(uint32_t phys_addr, uint32_t val) */
	.global pm8011_mmio_write32
pm8011_mmio_write32:
	pushl %ebx
	pushl %esi
	movw $1, %si			/* 1 = write */
1:
	movl %eax, %ebx			/* phys_addr */
	movl %edx, %ecx			/* val, unused by a read */
	call pm8011_mmio_core
	popl %esi
	popl %ebx
	retl

/*
 * Internal PM MMIO core (near 16-bit call).
 * Input:  EBX = 32-bit physical address, ECX = write value, SI = 0(read)/1(write)
 * Output: EAX = read value (or 0xFFFFFFFF if already in protected/VM86 mode)
 */
pm8011_mmio_core:
	/* Defensive check: do not run lgdt if CR0.PE is already set (e.g. VM86) */
	movl %cr0, %eax
	testb $1, %al
	jnz .Lmmio_fail

	/* With A20 off an address with bit 20 set would reach another device */
	testl $0x00100000, %ebx
	jz 5f
	call bios_enable_a20_raw
5:
	pushfl
	cli
	pushw %ds
	pushw %es
	pushl %ebp
	subl $36, %esp
	movw %sp, %bp

	/* Save caller's full 32-bit GDTR at ss:[bp+0..5] */
	data32 sgdt 0(%bp)

	/* Build minimal 3-entry GDT on stack at ss:[bp+12..35] */
	/* Entry 0 (0x00): Null descriptor */
	movl $0x00000000, 12(%bp)
	movl $0x00000000, 16(%bp)
	/* Entry 1 (0x08): 4 GiB flat 32-bit R/W data (base=0, limit=0xFFFFF, G=1, D=1) */
	movl $0x0000ffff, 20(%bp)
	movl $0x00cf9200, 24(%bp)
	/* Entry 2 (0x10): 64 KiB 16-bit R/W data (base=0, limit=0xFFFF, G=0, D=0) */
	movl $0x0000ffff, 28(%bp)
	movl $0x00009200, 32(%bp)

	/* Compute linear base of stack GDT: (SS << 4) + (BP + 12) */
	xorl %eax, %eax
	movw %ss, %ax
	shll $4, %eax
	movzwl %bp, %edx
	addl $12, %edx
	addl %edx, %eax
	movw $23, 6(%bp)		/* GDT limit = 3*8 - 1 */
	movl %eax, 8(%bp)		/* GDT linear base */

	data32 lgdt 6(%bp)

	/* Set CR0.PE = 1 */
	movl %cr0, %eax
	orl $1, %eax
	movl %eax, %cr0
	jmp 1f
1:
	/* Load 4 GiB flat data selector into DS */
	movw $0x08, %ax
	movw %ax, %ds

	/* Perform 32-bit MMIO access via DS:EBX */
	testw %si, %si
	jnz 2f
	addr32 movl (%ebx), %eax
	jmp 3f
2:
	addr32 movl %ecx, (%ebx)
3:
	/* Reload DS with 64 KiB 16-bit real-mode-compatible descriptor */
	movw $0x10, %dx
	movw %dx, %ds

	/* Clear CR0.PE = 0 */
	movl %cr0, %edx
	andl $~1, %edx
	movl %edx, %cr0
	jmp 4f
4:
	/* Restore caller's GDTR, stack, ES, DS, and EFLAGS */
	data32 lgdt 0(%bp)
	addl $36, %esp
	popl %ebp
	popw %es
	popw %ds
	popfl
	ret

.Lmmio_fail:
	movl $0xffffffff, %eax
	ret

/* =========================================================================
 * A20 Gate Helper (POST init_entry and every MMIO access that needs A20)
 * Preserves all registers and flags.
 * ========================================================================= */
bios_enable_a20_raw:
	pushfw
	pushal
	pushw %ds
	pushw %es
	call .La20_test
	jnz .La20_done

	/* Try BIOS INT 15h AX=0x2401 (Enable A20) */
	movw $0x2401, %ax
	int $0x15
	call .La20_test
	jnz .La20_done

	/* Fallback: Fast A20 gate (port 0x92, set bit 1, clear bit 0 reset) */
	inb $0x92, %al
	orb $0x02, %al
	andb $0xfe, %al
	outb %al, $0x92

.La20_done:
	popw %es
	popw %ds
	popal
	popfw
	ret

/* Returns ZF=0 if A20 is enabled, ZF=1 if disabled. Preserves memory. */
.La20_test:
	pushfw
	cli
	xorw %ax, %ax
	movw %ax, %ds
	notw %ax
	movw %ax, %es
	movb %ds:0x0500, %al
	cmpb %es:0x0510, %al
	jne .La20_enabled
	notb %al
	movb %al, %ds:0x0500
	cmpb %es:0x0510, %al
	/* Restore original byte at 0x0000:0x0500 without clobbering ZF */
	pushfw
	notb %al
	movb %al, %ds:0x0500
	popfw
	jne .La20_enabled
	popfw
	xorw %ax, %ax			/* ZF = 1 (disabled) */
	ret
.La20_enabled:
	popfw
	movw $1, %ax
	testw %ax, %ax			/* ZF = 0 (enabled) */
	ret

/* =========================================================================
 * PIT Channel 0 (ports 0x43 and 0x40)
 *
 * The timer interrupt of the BIOS may read the same channel, so nothing may come
 * between a command and the reads of its result.
 * ========================================================================= */

/* uint16_t bios_pit0_read(void) -- the current count */
	.global bios_pit0_read
bios_pit0_read:
	pushfw
	cli
	xorb %al, %al			/* latch the count of channel 0 */
	outb %al, $0x43
	inb $0x40, %al
	movb %al, %cl
	inb $0x40, %al
	movb %al, %ah
	movb %cl, %al
	popfw
	movzwl %ax, %eax
	retl

/* uint8_t bios_pit0_status(void) -- the status byte of the 8254 read-back command */
	.global bios_pit0_status
bios_pit0_status:
	pushfw
	cli
	movb $0xe2, %al			/* read-back: status only, channel 0 */
	outb %al, $0x43
	inb $0x40, %al
	popfw
	movzbl %al, %eax
	retl

/* =========================================================================
 * BAR4 32-bit I/O Port Access (Zero PM switches on INT 13h hot path!)
 * ========================================================================= */

/* uint32_t bios_io_in32(uint16_t port) */
	.global bios_io_in32
bios_io_in32:
	movw %ax, %dx
	inl %dx, %eax
	retl

/* void bios_io_out32(uint16_t port, uint32_t val) */
	.global bios_io_out32
bios_io_out32:
	xchgl %eax, %edx
	outl %eax, %dx
	retl

/* =========================================================================
 * PCI BIOS (INT 1Ah) Configuration Space Access
 * ========================================================================= */

/*
 * PCI BIOS call (near 16-bit call). The function number is a word on the stack
 * and is removed on return.
 * Input:  AX = BDF, DX = register, ECX = value of a write
 * Output: EAX = 0 and ECX = value of a read, or EAX = -1
 */
pci_bios_call:
	pushl %ebx
	pushl %edi
	pushw %ds
	pushw %es
	movw %ax, %bx
	movw %dx, %di
	/* 12 bytes saved above and the 2-byte return address */
	movw 14(%esp), %ax
	int $0x1a
	popw %es			/* pops and cld leave CF alone */
	popw %ds
	popl %edi
	popl %ebx
	cld
	jc 1f
	testb %ah, %ah
	jnz 1f
	xorl %eax, %eax
	retw $2
1:
	movl $-1, %eax
	retw $2

	.section .init.text, "ax"

/* int bios_pci_read32(uint16_t bdf, uint16_t reg, uint32_t *out) */
	.global bios_pci_read32
bios_pci_read32:
	pushl %ecx			/* out */
	pushw $0xb10a			/* PCI BIOS: Read Config Dword */
	call pci_bios_call
	popl %edx
	testl %eax, %eax
	jnz 1f
	movl %ecx, (%edx)
1:
	retl

	.section .text, "ax"

/* int bios_pci_read16(uint16_t bdf, uint16_t reg, uint16_t *out) */
	.global bios_pci_read16
bios_pci_read16:
	pushl %ecx			/* out */
	pushw $0xb109			/* PCI BIOS: Read Config Word */
	call pci_bios_call
	popl %edx
	testl %eax, %eax
	jnz 1f
	movw %cx, (%edx)
1:
	retl

/* int bios_pci_write16(uint16_t bdf, uint16_t reg, uint16_t val) */
	.global bios_pci_write16
bios_pci_write16:
	pushw $0xb10c			/* PCI BIOS: Write Config Word */
	call pci_bios_call
	retl

/* =========================================================================
 * BIOS Video Output (INT 10h AH=0x0E), POST only
 * ========================================================================= */
	.section .init.text, "ax"

/* void bios_putc(char c) -- preserves every register, which bios_puts_cs relies on */
	.global bios_putc
bios_putc:
	pushal
	pushw %ds
	pushw %es
	movb $0x0e, %ah
	movw $0x0007, %bx		/* page 0, light grey */
	int $0x10
	popw %es
	popw %ds
	popal
	cld
	retl

/* void bios_puts_cs(const char *cs_str) */
	.global bios_puts_cs
bios_puts_cs:
	pushl %esi
	movw %ax, %si
1:
	movb %cs:(%si), %al
	testb %al, %al
	jz 2f
	incw %si
	calll bios_putc
	jmp 1b
2:
	popl %esi
	retl

/* =========================================================================
 * Far Memory Copy, BDA, IVT, and Scratch Helpers
 * ========================================================================= */
	.section .text, "ax"

/*
 * void bios_copy_from_far(void *dst, uint16_t src_seg, uint16_t src_off, uint16_t len)
 * Copies len bytes from src_seg:src_off into current DS:dst.
 */
	.global bios_copy_from_far
bios_copy_from_far:
	pushl %esi
	pushl %edi
	pushw %ds
	pushw %es
	cld
	pushw %ds
	popw %es
	movw %ax, %di			/* dst (in caller DS == state_seg) */
	movw %cx, %si			/* src_off */
	movw 16(%esp), %cx		/* len: above 12 saved bytes and the return address */
	movw %dx, %ds			/* src_seg */
	rep movsb
	popw %es
	popw %ds
	popl %edi
	popl %esi
	retl

/*
 * void bios_copy_to_far(uint16_t dst_seg, uint16_t dst_off, const void *src, uint16_t len)
 * Copies len bytes from current DS:src into dst_seg:dst_off.
 */
	.global bios_copy_to_far
bios_copy_to_far:
	pushl %esi
	pushl %edi
	pushw %es
	cld
	movw %ax, %es			/* dst_seg */
	movw %dx, %di			/* dst_off */
	movw %cx, %si			/* src (in caller DS == state_seg) */
	movw 14(%esp), %cx		/* len: above 10 saved bytes and the return address */
	rep movsb
	popw %es
	popl %edi
	popl %esi
	retl

	.section .init.text, "ax"

/*
 * void bios_move_seg_kb(uint16_t dst_seg, uint16_t src_seg, uint8_t kb)
 * Moves kb (>= 1) KiB from src_seg:0 to dst_seg:0. Both segments are multiples
 * of 1 KiB, so ranges that overlap are at least 1 KiB apart: no single 1 KiB
 * step overlaps itself, and only the order of the steps matters.
 */
	.global bios_move_seg_kb
bios_move_seg_kb:
	pushl %ebx
	pushl %esi
	pushl %edi
	pushw %ds
	pushw %es
	cld
	movw $0x0040, %bx		/* 1 KiB in paragraphs */
	xorb %ch, %ch			/* CX = steps left */
	cmpw %dx, %ax
	jbe 1f

	/* The destination is higher: start with the last KiB and go down */
	movw %cx, %si
	decw %si
	shlw $6, %si
	addw %si, %ax
	addw %si, %dx
	negw %bx
1:
	movw %ax, %es
	movw %dx, %ds
	xorw %si, %si
	xorw %di, %di
	pushw %cx
	movw $512, %cx
	rep movsw
	popw %cx
	addw %bx, %ax
	addw %bx, %dx
	loop 1b

	popw %es
	popw %ds
	popl %edi
	popl %esi
	popl %ebx
	retl

	.section .text, "ax"

/* uint8_t bios_bda_read8(uint16_t off) */
	.global bios_bda_read8
bios_bda_read8:
	movw %ax, %dx
	movw $0x0040, %ax
	/* falls through */

/* uint8_t bios_far_read8(uint16_t seg, uint16_t off) */
	.global bios_far_read8
bios_far_read8:
	pushw %es
	movw %ax, %es
	movzwl %dx, %edx
	movzbl %es:(%edx), %eax
	popw %es
	retl

/* void bios_bda_write8(uint16_t off, uint8_t val) */
	.global bios_bda_write8
bios_bda_write8:
	pushw %es
	pushw $0x0040
	popw %es
	movzwl %ax, %eax
	movb %dl, %es:(%eax)
	popw %es
	retl

	.section .init.text, "ax"

/* uint16_t bios_bda_read16(uint16_t off) */
	.global bios_bda_read16
bios_bda_read16:
	pushw %es
	pushw $0x0040
	popw %es
	movzwl %ax, %eax
	movzwl %es:(%eax), %eax
	popw %es
	retl

/* void bios_bda_write16(uint16_t off, uint16_t val) */
	.global bios_bda_write16
bios_bda_write16:
	pushw %es
	pushw $0x0040
	popw %es
	movzwl %ax, %eax
	movw %dx, %es:(%eax)
	popw %es
	retl

	.section .text, "ax"

/* uint32_t bios_bda_ticks32(void) */
	.global bios_bda_ticks32
bios_bda_ticks32:
	pushw %es
	pushw $0x0040
	popw %es
	movl %es:0x006c, %eax
	popw %es
	retl

/*
 * void bios_ivt_read(uint8_t vec, uint16_t *off, uint16_t *seg)
 * One 32-bit access reads both halves, so no interrupt comes between them.
 */
	.global bios_ivt_read
bios_ivt_read:
	pushw %es
	pushw $0
	popw %es
	movzbl %al, %eax
	movl %es:(,%eax,4), %eax
	movw %ax, (%edx)
	shrl $16, %eax
	movw %ax, (%ecx)
	popw %es
	retl

/* void bios_ivt_write(uint8_t vec, uint16_t off, uint16_t seg) */
	.global bios_ivt_write
bios_ivt_write:
	pushw %es
	pushw $0
	popw %es
	movzbl %al, %eax
	shll $16, %ecx
	movw %dx, %cx
	movl %ecx, %es:(,%eax,4)
	popw %es
	retl

/* void bios_scratch_write16(uint16_t off, uint16_t val) */
	.global bios_scratch_write16
bios_scratch_write16:
	movzwl %ax, %eax
	movw %dx, (%eax)
	retl

/* void bios_scratch_write8(uint16_t off, uint8_t val) */
	.global bios_scratch_write8
bios_scratch_write8:
	movzwl %ax, %eax
	movb %dl, (%eax)
	retl

/* uint16_t bios_get_cs(void) */
	.global bios_get_cs
bios_get_cs:
	xorl %eax, %eax
	movw %cs, %ax
	retl

/* uint16_t bios_get_int13_isr_off(void) */
	.global bios_get_int13_isr_off
bios_get_int13_isr_off:
	movl $int13_isr, %eax
	retl

	.section .init.text, "ax"

/* uint16_t bios_get_int12_isr_off(void) */
	.global bios_get_int12_isr_off
bios_get_int12_isr_off:
	movl $int12_isr, %eax
	retl

/* uint16_t bios_get_int15_isr_off(void) */
	.global bios_get_int15_isr_off
bios_get_int15_isr_off:
	movl $int15_isr, %eax
	retl

/* uint16_t bios_int12_mem_kb(void) */
	.global bios_int12_mem_kb
bios_int12_mem_kb:
	int $0x12
	retl

/* uint16_t bios_int15_ebda_seg(void) -- 0 when the BIOS does not support AH = C1h */
	.global bios_int15_ebda_seg
bios_int15_ebda_seg:
	pushw %ds
	pushw %es
	movb $0xc1, %ah
	stc				/* stays set when a BIOS ignores the function */
	int $0x15
	movw %es, %ax			/* mov and pop leave CF alone */
	popw %es
	popw %ds
	jnc 1f
	xorw %ax, %ax
1:
	cld
	retl

/* uint16_t bios_get_state_seg(void) */
	.global bios_get_state_seg
bios_get_state_seg:
	xorl %eax, %eax
	movw %cs:g_state_seg, %ax
	retl

/*
 * void bios_set_state_seg(uint16_t seg) -- ONLY valid during POST init_entry
 *
 * The BIOS may verify the 8-bit checksum of the shadowed ROM after POST init, so
 * the last byte of the ROM takes the difference. It is computed from what the
 * memory holds after the store: a write-protected ROM gives a difference of 0.
 * This is the checksum of the whole image; rom_init_entry replaces it by that of the
 * runtime part when it shrinks the ROM.
 */
	.global bios_set_state_seg
bios_set_state_seg:
	pushl %ebx
	movw %cs:g_state_seg, %cx	/* old value */
	movw %ax, %cs:g_state_seg
	movw %cs:g_state_seg, %dx	/* stored value */
	addb %ch, %cl
	subb %dl, %cl
	subb %dh, %cl
	movzbw %cs:ROM_SIZE_BLOCKS, %bx
	shlw $9, %bx
	decw %bx
	addb %cl, %cs:(%bx)
	popl %ebx
	retl
