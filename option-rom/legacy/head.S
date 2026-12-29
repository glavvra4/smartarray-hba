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

/* =========================================================================
 * Option ROM Header, PCIR, and $PnP Expansion Header
 * ========================================================================= */
	.section .rom.head, "ax"
	.global rom_header
rom_header:
	.byte 0x55, 0xaa		/* 0x00: Option ROM signature */
	.byte 0x00			/* 0x02: Size in 512B blocks (fixrom.py) */
	jmp rom_init_entry		/* 0x03: POST init entry (3 bytes) */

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
	.byte 0x00, 0x04, 0x01		/* +0x0D: Class (ProgIF=0, Sub=04 RAID, Base=01) */
	.word 0x0000			/* +0x10: Image length in 512B blocks (fixrom.py) */
	.word 0x0001			/* +0x12: Code revision */
	.byte 0x00			/* +0x14: Code type (x86 PC-AT) */
	.byte 0x80			/* +0x15: Indicator (last image) */
	.word 0x0000			/* +0x16: Reserved */

	/* 0x40: $PnP Expansion Header (32 bytes, 16-byte aligned, BBS 1.01) */
	.org 0x40
pnp_header:
	.ascii "$PnP"			/* +0x00: Signature */
	.byte 0x01			/* +0x04: Structure revision */
	.byte 0x02			/* +0x05: Length in 16-byte paragraphs (32 B) */
	.word 0x0000			/* +0x06: Next header offset */
	.byte 0x00			/* +0x08: Reserved */
	.byte 0x00			/* +0x09: Checksum (patched by fixrom.py) */
	.long 0x323a103c		/* +0x0A: Device identifier */
	.word pnp_mfg_str		/* +0x0E: Manufacturer string offset */
	.word pnp_prod_str		/* +0x10: Product string offset */
	.byte 0x01, 0x04, 0x00		/* +0x12: Device type (Base=01, Sub=04, ProgIF=00) */
	.byte 0xe4			/* +0x15: Device indicators (IPL/BCV/DDIM/shadow) */
	.word rom_bcv_entry		/* +0x16: Boot Connection Vector (BCV) */
	.word 0x0000			/* +0x18: Disconnect Vector (DV) */
	.word 0x0000			/* +0x1A: Bootstrap Entry Vector (BEV) */
	.word 0x0000			/* +0x1C: Reserved */
	.word 0x0000			/* +0x1E: Static Resource Info Vector */

	.section .rodata.cs, "a"
pnp_mfg_str:
	.asciz "PM8011"
pnp_prod_str:
	.asciz "PM8011 Open HBA (SAS/SATA)"

	/* Writable only during POST init_entry; read-only via %cs: afterward */
	.section .data.rom, "aw"
	.global g_state_seg
g_state_seg:
	.word 0x0000

/* =========================================================================
 * Option ROM Entry Points: POST init_entry, BBS BCV, INT 13h ISR
 * ========================================================================= */
	.section .text, "ax"

/*
 * PCI Option ROM POST initialization entry.
 * On entry: AX = PCI Bus/Device/Function (BDF).
 * Returns:  AX = 0x0120 (BBS 1.01 DDIM: IPL + INT 13h block device attached)
 *           when num_drives > 0, or AX = 0x0000 when 0/skipped;
 *           all other registers preserved.
 */
rom_init_entry:
	pushal
	pushw %ds
	pushw %es
	pushfw
	cld

	/* Save BDF (AX) in BX before A20 check */
	movzwl %ax, %ebx

	/* Ensure A20 is enabled so MMIO above 1 MiB (BAR0) is reachable */
	call bios_enable_a20_raw

	/* Align DS = ES = SS (caller's stack segment) for early stack-only probe */
	movw %ss, %ax
	movw %ax, %ds
	movw %ax, %es
	movzwl %sp, %esp

	pushl %ebx
	calll pm8011_rom_init
	addl $4, %esp

	/* Patch saved AX inside pushal frame ([sp+34]) with BBS 1.01 DDIM status */
	xorw %dx, %dx
	testb %al, %al
	jz 1f
	movw $0x0120, %dx
1:
	movw %sp, %bp
	movw %dx, 34(%bp)

	popfw
	popw %es
	popw %ds
	popal
	lretw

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

	/* Read arguments from caller stack before switching SS:ESP */
	movw 8(%bp), %ax		/* state_seg */
	movzwl 12(%bp), %ebx		/* bdf */
	movl 16(%bp), %ecx		/* bar0 */
	movl 20(%bp), %edx		/* ctmem */
	movzwl 24(%bp), %esi		/* bar4 */
	movzbl 28(%bp), %edi		/* has_bar4 */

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
	pushl %edx			/* ctmem */
	pushl %ecx			/* bar0 */
	pushl %ebx			/* bdf */
	pushl $PM8011_BIOS_STATE_OFF	/* st */
	calll pm8011_init_controller
	addl $24, %esp
	movzbl %al, %eax

	/* Restore caller stack */
	cli
	movw PM8011_SCRATCH_CALLER_SS, %ss
	movzwl PM8011_SCRATCH_CALLER_SP, %esp
	sti

	popw %es
	popw %ds
	popl %edi
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/*
 * BBS Boot Connection Vector (BCV) entry.
 * Hooks IVT INT 13h and increments BDA 0x40:0x75 if drives were discovered.
 * Returns: AX = 0x0000 via retf; all other registers preserved.
 */
rom_bcv_entry:
	pushal
	pushw %ds
	pushw %es
	pushfw

	movw %cs:g_state_seg, %ax
	testw %ax, %ax
	jz .Lbcv_done

	movw %ax, %ds
	cmpb $0, PM8011_SCRATCH_NUM_DRV
	je .Lbcv_done

	/* Switch to private stack in state_seg */
	cli
	movw %sp, PM8011_SCRATCH_CALLER_SP
	movw %ss, PM8011_SCRATCH_CALLER_SS
	movw %ax, %ss
	movl $PM8011_BIOS_STACK_TOP, %esp
	movw %ax, %es
	sti
	cld

	pushl $PM8011_BIOS_STATE_OFF
	calll pm8011_rom_bcv
	addl $4, %esp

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
	pushw %ds
	pushw %ax

	movw %cs:g_state_seg, %ax
	testw %ax, %ax
	jz .Lchain_uninit

	movw %ax, %ds
	movb PM8011_SCRATCH_FIRST_DRV, %al
	cmpb %al, %dl
	jb .Lchain
	addb PM8011_SCRATCH_NUM_DRV, %al
	cmpb %al, %dl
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

	pushl %ebp			/* arg2: struct bios_regs *r */
	pushl $PM8011_BIOS_STATE_OFF	/* arg1: struct pm8011_bios_state *st */
	calll int13_dispatch
	addl $8, %esp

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

/* =========================================================================
 * Self-Contained 16->32->16-bit Protected Mode MMIO Thunk
 *
 * Immune to bootloader/BIOS Unreal Mode segment-limit clobbering and
 * restores pristine 64 KiB real-mode limits (selector 0x10) on exit.
 * ========================================================================= */

/* uint32_t pm8011_mmio_read32(uint32_t phys_addr) */
	.global pm8011_mmio_read32
pm8011_mmio_read32:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	movl 8(%bp), %ebx		/* phys_addr */
	xorw %si, %si			/* 0 = read */
	call pm8011_mmio_core
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void pm8011_mmio_write32(uint32_t phys_addr, uint32_t val) */
	.global pm8011_mmio_write32
pm8011_mmio_write32:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	movl 8(%bp), %ebx		/* phys_addr */
	movl 12(%bp), %ecx		/* val */
	movw $1, %si			/* 1 = write */
	call pm8011_mmio_core
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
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
 * A20 Gate Helper (used once during POST init_entry)
 * ========================================================================= */
bios_enable_a20_raw:
	pushw %ax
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
	popw %ax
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
 * BAR4 32-bit I/O Port Access (Zero PM switches on INT 13h hot path!)
 * ========================================================================= */

/* uint8_t bios_io_in8(uint16_t port) */
	.global bios_io_in8
bios_io_in8:
	pushl %ebp
	movl %esp, %ebp
	movw 8(%bp), %dx
	inb %dx, %al
	movzbl %al, %eax
	movl %ebp, %esp
	popl %ebp
	retl

/* uint32_t bios_io_in32(uint16_t port) */
	.global bios_io_in32
bios_io_in32:
	pushl %ebp
	movl %esp, %ebp
	movw 8(%bp), %dx
	inl %dx, %eax
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_io_out32(uint16_t port, uint32_t val) */
	.global bios_io_out32
bios_io_out32:
	pushl %ebp
	movl %esp, %ebp
	movw 8(%bp), %dx
	movl 12(%bp), %eax
	outl %eax, %dx
	movl %ebp, %esp
	popl %ebp
	retl

/* =========================================================================
 * PCI BIOS (INT 1Ah) Configuration Space Access
 * ========================================================================= */

/* int bios_pci_read32(uint16_t bdf, uint16_t reg, uint32_t *out) */
	.global bios_pci_read32
bios_pci_read32:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %edi
	movw 8(%bp), %bx		/* BDF */
	movw 12(%bp), %di		/* reg */
	movw $0xb10a, %ax		/* PCI BIOS: Read Config Dword */
	int $0x1a
	jc .Lpci_err
	testb %ah, %ah
	jnz .Lpci_err
	movw 16(%bp), %di		/* out pointer */
	movl %ecx, (%di)
	xorl %eax, %eax
	jmp .Lpci_out
.Lpci_err:
	movl $-1, %eax
.Lpci_out:
	popl %edi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* int bios_pci_read16(uint16_t bdf, uint16_t reg, uint16_t *out) */
	.global bios_pci_read16
bios_pci_read16:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %edi
	movw 8(%bp), %bx
	movw 12(%bp), %di
	movw $0xb109, %ax		/* PCI BIOS: Read Config Word */
	int $0x1a
	jc .Lpci_err
	testb %ah, %ah
	jnz .Lpci_err
	movw 16(%bp), %di
	movw %cx, (%di)
	xorl %eax, %eax
	jmp .Lpci_out

/* int bios_pci_write16(uint16_t bdf, uint16_t reg, uint16_t val) */
	.global bios_pci_write16
bios_pci_write16:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %edi
	movw 8(%bp), %bx
	movw 12(%bp), %di
	movw 16(%bp), %cx
	movw $0xb10c, %ax		/* PCI BIOS: Write Config Word */
	int $0x1a
	jc .Lpci_err
	testb %ah, %ah
	jnz .Lpci_err
	xorl %eax, %eax
	jmp .Lpci_out

/* =========================================================================
 * BIOS Video Output (INT 10h AH=0x0E)
 * ========================================================================= */

/* void bios_putc(char c) */
	.global bios_putc
bios_putc:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	pushl %edi
	movb 8(%bp), %al
	pushl %ebp
	movb $0x0e, %ah
	movw $0x0007, %bx		/* page 0, light grey */
	int $0x10
	popl %ebp
	popl %edi
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_puts_cs(const char *cs_str) */
	.global bios_puts_cs
bios_puts_cs:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	pushl %edi
	movw 8(%bp), %si
1:
	movb %cs:(%si), %al
	testb %al, %al
	jz 2f
	incw %si
	pushl %ebp
	pushl %esi
	pushl %edi
	movb $0x0e, %ah
	movw $0x0007, %bx
	int $0x10
	popl %edi
	popl %esi
	popl %ebp
	jmp 1b
2:
	popl %edi
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* =========================================================================
 * Far Memory Copy, BDA, IVT, and Scratch Helpers
 * ========================================================================= */

/*
 * void bios_copy_from_far(void *dst, uint16_t src_seg, uint16_t src_off, uint16_t len)
 * Copies len bytes from src_seg:src_off into current DS:dst.
 */
	.global bios_copy_from_far
bios_copy_from_far:
	pushl %ebp
	movl %esp, %ebp
	pushl %esi
	pushl %edi
	pushw %ds
	pushw %es
	cld
	movw %ds, %ax
	movw %ax, %es
	movw 8(%bp), %di		/* dst (in caller DS == state_seg) */
	movw 12(%bp), %ds		/* src_seg */
	movw 16(%bp), %si		/* src_off */
	movw 20(%bp), %cx		/* len */
	rep movsb
	popw %es
	popw %ds
	popl %edi
	popl %esi
	movl %ebp, %esp
	popl %ebp
	retl

/*
 * void bios_copy_to_far(uint16_t dst_seg, uint16_t dst_off, const void *src, uint16_t len)
 * Copies len bytes from current DS:src into dst_seg:dst_off.
 */
	.global bios_copy_to_far
bios_copy_to_far:
	pushl %ebp
	movl %esp, %ebp
	pushl %esi
	pushl %edi
	pushw %es
	cld
	movw 8(%bp), %es		/* dst_seg */
	movw 12(%bp), %di		/* dst_off */
	movw 16(%bp), %si		/* src (in caller DS == state_seg) */
	movw 20(%bp), %cx		/* len */
	rep movsb
	popw %es
	popl %edi
	popl %esi
	movl %ebp, %esp
	popl %ebp
	retl

/* uint8_t bios_bda_read8(uint16_t off) */
	.global bios_bda_read8
bios_bda_read8:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushw %es
	movw $0x0040, %ax
	movw %ax, %es
	movw 8(%bp), %bx
	movzbl %es:(%bx), %eax
	popw %es
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_bda_write8(uint16_t off, uint8_t val) */
	.global bios_bda_write8
bios_bda_write8:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushw %es
	movw $0x0040, %ax
	movw %ax, %es
	movw 8(%bp), %bx
	movb 12(%bp), %al
	movb %al, %es:(%bx)
	popw %es
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* uint16_t bios_bda_read16(uint16_t off) */
	.global bios_bda_read16
bios_bda_read16:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushw %es
	movw $0x0040, %ax
	movw %ax, %es
	movw 8(%bp), %bx
	movzwl %es:(%bx), %eax
	popw %es
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_bda_write16(uint16_t off, uint16_t val) */
	.global bios_bda_write16
bios_bda_write16:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushw %es
	movw $0x0040, %ax
	movw %ax, %es
	movw 8(%bp), %bx
	movw 12(%bp), %ax
	movw %ax, %es:(%bx)
	popw %es
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* uint32_t bios_bda_ticks32(void) */
	.global bios_bda_ticks32
bios_bda_ticks32:
	pushl %ebp
	movl %esp, %ebp
	pushw %es
	movw $0x0040, %ax
	movw %ax, %es
	movl %es:0x006c, %eax
	popw %es
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_ivt_read(uint8_t vec, uint16_t *off, uint16_t *seg) */
	.global bios_ivt_read
bios_ivt_read:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushl %esi
	pushw %es
	xorw %ax, %ax
	movw %ax, %es
	movzbw 8(%bp), %bx
	shlw $2, %bx
	pushfw
	cli
	movw %es:0(%bx), %ax
	movw %es:2(%bx), %dx
	popfw
	movw 12(%bp), %si
	movw %ax, (%si)
	movw 16(%bp), %si
	movw %dx, (%si)
	popw %es
	popl %esi
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_ivt_write(uint8_t vec, uint16_t off, uint16_t seg) */
	.global bios_ivt_write
bios_ivt_write:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	pushw %es
	xorw %ax, %ax
	movw %ax, %es
	movzbw 8(%bp), %bx
	shlw $2, %bx
	movw 12(%bp), %ax
	movw 16(%bp), %dx
	pushfw
	cli
	movw %ax, %es:0(%bx)
	movw %dx, %es:2(%bx)
	popfw
	popw %es
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_scratch_write16(uint16_t off, uint16_t val) */
	.global bios_scratch_write16
bios_scratch_write16:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	movw 8(%bp), %bx
	movw 12(%bp), %ax
	movw %ax, (%bx)
	popl %ebx
	movl %ebp, %esp
	popl %ebp
	retl

/* void bios_scratch_write8(uint16_t off, uint8_t val) */
	.global bios_scratch_write8
bios_scratch_write8:
	pushl %ebp
	movl %esp, %ebp
	pushl %ebx
	movw 8(%bp), %bx
	movb 12(%bp), %al
	movb %al, (%bx)
	popl %ebx
	movl %ebp, %esp
	popl %ebp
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

/* uint16_t bios_get_state_seg(void) */
	.global bios_get_state_seg
bios_get_state_seg:
	xorl %eax, %eax
	movw %cs:g_state_seg, %ax
	retl

/* void bios_set_state_seg(uint16_t seg) -- ONLY valid during POST init_entry */
	.global bios_set_state_seg
bios_set_state_seg:
	pushl %ebp
	movl %esp, %ebp
	movw 8(%bp), %ax
	movw %ax, %cs:g_state_seg
	movl %ebp, %esp
	popl %ebp
	retl
