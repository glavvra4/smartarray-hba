/* The layout of pm8011-boot in place of the ILA: code runs from the flash, its start.rs copies .data to the SRAM. */
INCLUDE memory.x

ENTRY(_start)

/* Explicit headers: otherwise lld puts the ELF header into the page below .data, which is SRAM. */
PHDRS
{
  flash PT_LOAD FLAGS(5);
  sram PT_LOAD FLAGS(6);
}

SECTIONS
{
  .boot : ALIGN(4)
  {
    KEEP(*(.text.boot))
  } > FLASH_ILA :flash

  .text : ALIGN(4)
  {
    *(.text .text.*)
  } > FLASH_ILA :flash

  .rodata : ALIGN(16)
  {
    *(.rodata .rodata.*)
    . = ALIGN(16);
  } > FLASH_ILA :flash

  .data : ALIGN(16)
  {
    __sdata = .;
    *(.data .data.*)
    *(.sdata .sdata.*)
    /* lld always creates a MIPS GOT, though static code does not use it. */
    *(.got .got.*)
    . = ALIGN(4);
    __edata = .;
  } > SRAM_AAP1 AT > FLASH_ILA :sram

  __sidata = LOADADDR(.data);

  .bss (NOLOAD) : ALIGN(16)
  {
    __sbss = .;
    *(.sbss .sbss.*)
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    __ebss = .;
  } > SRAM_AAP1 :sram

  /DISCARD/ :
  {
    *(.MIPS.abiflags)
    *(.MIPS.options)
    *(.reginfo)
    *(.pdr)
    *(.gnu.attributes)
    *(.eh_frame_hdr)
    *(.eh_frame .eh_frame.*)
    *(.note .note.*)
  }
}

/* The stack pointer of the ILA for core 2: 0x9c41be30. */
_stack_top = ORIGIN(SRAM_AAP1) + 0x7e30;
_exception_vectors = ORIGIN(SRAM_EXCEP);
_exception_stack_top = ORIGIN(SRAM_EXCEP) + LENGTH(SRAM_EXCEP);

ASSERT(_start == ORIGIN(FLASH_ILA), "the reset vector is not the first word of the flash");
ASSERT(__sidata + (__edata - __sdata) <= ORIGIN(FLASH_ILA) + LENGTH(FLASH_ILA), "the image exceeds the boot block");
ASSERT((__sdata & 3) == 0 && (__edata & 3) == 0 && (__sidata & 3) == 0, ".data is not aligned to a word");
ASSERT((__sbss & 3) == 0 && (__ebss & 3) == 0, ".bss is not aligned to a word");
ASSERT(__ebss + 0x2000 <= _stack_top, "less than 8 KiB are left for the stack");
