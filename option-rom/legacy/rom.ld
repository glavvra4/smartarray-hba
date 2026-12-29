/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Linker script for PM8011-HBA 16-bit Legacy BIOS Option ROM.
 *
 * Enforces:
 *  - Image base at offset 0x0000
 *  - Option ROM header (.rom.head) first
 *  - Strict <= 16 KiB limit (leaving room for final checksum byte)
 *  - Zero accidental DS-relative .rodata / .data / .bss in C code
 */
OUTPUT_FORMAT(elf32-i386)
OUTPUT_ARCH(i386)
ENTRY(rom_header)

SECTIONS
{
	. = 0x0000;

	.rom.head : {
		KEEP(*(.rom.head))
	}

	.text : {
		*(.text .text.*)
	}

	/* CS-accessed read-only strings (only via bios_puts_cs / PnP pointers) */
	.rodata.cs : {
		KEEP(*(.rodata.cs .rodata.cs.*))
	}

	/* Writable only during POST init_entry; read via %cs: afterward */
	.data.rom : {
		KEEP(*(.data.rom))
	}

	/* Assert that C code emitted zero DS-relative globals or jump tables */
	.rodata.forbidden : {
		*(.rodata .rodata.*)
	}
	ASSERT(SIZEOF(.rodata.forbidden) == 0,
	       "Forbidden DS-relative .rodata detected; use CS_STR() and -fno-jump-tables")

	.data.forbidden : {
		*(.data .data.*)
	}
	ASSERT(SIZEOF(.data.forbidden) == 0,
	       "Forbidden writable .data detected; store runtime state in pm8011_bios_state")

	.bss.forbidden : {
		*(.bss .bss.* COMMON)
	}
	ASSERT(SIZEOF(.bss.forbidden) == 0,
	       "Forbidden .bss detected; store runtime state in pm8011_bios_state")

	/* Leave at least 1 byte for the whole-ROM 8-bit checksum byte */
	ASSERT(. <= 16383, "Legacy Option ROM exceeds 16 KiB limit")

	/DISCARD/ : {
		*(.comment)
		*(.eh_frame*)
		*(.note*)
	}
}
