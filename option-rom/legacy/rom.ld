/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Linker script for PM8011-HBA 16-bit Legacy BIOS Option ROM.
 *
 * The image has two parts. The runtime part [0, __runtime_end) stays in shadow
 * RAM. The init part behind it (.init.text, .init.rodata) runs only during POST:
 * rom_init_entry shrinks the ROM to __runtime_blocks at its end, and the BIOS may
 * then give that memory to another option ROM.
 *
 * Enforces:
 *  - Image base at offset 0x0000
 *  - Option ROM header (.rom.head) first
 *  - Runtime part <= 16 KiB, whole image <= 32 KiB (with the checksum bytes)
 *  - No reference from the runtime part to the init part, except the call of
 *    pm8011_rom_init in .rom.head, which g_init_done guards
 *  - Zero accidental DS-relative .rodata / .data / .bss in C code
 */
OUTPUT_FORMAT(elf32-i386)
OUTPUT_ARCH(i386)
ENTRY(rom_header)

/* The first section must not be referenced from any of the others */
NOCROSSREFS_TO(.init.text .text .rodata.cs .data.rom)
NOCROSSREFS_TO(.init.rodata .rom.head .text .rodata.cs .data.rom)

SECTIONS
{
	. = 0x0000;

	.rom.head : {
		KEEP(*(.rom.head))
	}

	.text : {
		*(.text .text.*)
	}

	/* CS-accessed read-only strings that must outlive POST ($PnP pointers) */
	.rodata.cs : {
		KEEP(*(.rodata.cs .rodata.cs.*))
	}

	/* Writable only during POST init_entry; read via %cs: afterward */
	.data.rom : {
		KEEP(*(.data.rom))
		/* Keeps [__runtime_end - 1] free for the checksum of the runtime part */
		BYTE(0x00)
	}

	. = ALIGN(512);
	__runtime_end = ABSOLUTE(.);
	__runtime_blocks = ABSOLUTE(__runtime_end / 512);
	ASSERT(__runtime_end <= 16384, "Legacy Option ROM runtime exceeds 16 KiB limit")

	/* The names do not match .text.* and .rodata.*, which the patterns of this file collect */
	.init.text : {
		*(.init.text)
	}

	/* CS_STR() strings, read only via bios_puts_cs */
	.init.rodata : {
		*(.init.rodata)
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
	ASSERT(. <= 32767, "Legacy Option ROM init exceeds 32 KiB limit")

	/DISCARD/ : {
		*(.comment)
		*(.eh_frame*)
		*(.note*)
	}
}

/* What the BIOS and the interrupt vectors reach after POST */
ASSERT(pnp_header < __runtime_end - 1, "pnp_header is outside the runtime part")
ASSERT(pnp_mfg_str < __runtime_end - 1, "pnp_mfg_str is outside the runtime part")
ASSERT(pnp_prod_str < __runtime_end - 1, "pnp_prod_str is outside the runtime part")
ASSERT(rom_init_entry < __runtime_end - 1, "rom_init_entry is outside the runtime part")
ASSERT(rom_bcv_entry < __runtime_end - 1, "rom_bcv_entry is outside the runtime part")
ASSERT(int12_isr < __runtime_end - 1, "int12_isr is outside the runtime part")
ASSERT(int13_isr < __runtime_end - 1, "int13_isr is outside the runtime part")
ASSERT(int15_isr < __runtime_end - 1, "int15_isr is outside the runtime part")
ASSERT(g_state_seg < __runtime_end - 1, "g_state_seg is outside the runtime part")
ASSERT(g_init_done < __runtime_end - 1, "g_init_done is outside the runtime part")
ASSERT(pm8011_rom_init >= __runtime_end, "pm8011_rom_init is not in the init part")
