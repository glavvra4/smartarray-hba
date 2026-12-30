/* The layout of pm8011-hba and of pm8011-boot with the feature ila-payload: the ILA or a debugger loads all sections
   where they run. */
INCLUDE memory-payload.x

ENTRY(_payload_start)

/* Explicit headers: the ILA copies every segment to its virtual address, so the ELF header must not be in one. The ILA
   also wants p_align to be a power of two, and the address and the offset in the file to be equal modulo p_align
   (0xbfc032dc..0xbfc03334). p_align is the page size that build.rs sets, 64 bytes: the largest alignment in the program,
   so the headers cost 128 bytes of the file. The ILA does not read the flags, so one segment holds everything and no
   padding separates the code from the data. */
PHDRS
{
  image PT_LOAD FLAGS(7);
}

SECTIONS
{
  .payload : ALIGN(4)
  {
    KEEP(*(.text.payload))
  } > PAYLOAD_RAM :image

  .text : ALIGN(4)
  {
    *(.text .text.*)
  } > PAYLOAD_RAM :image

  .rodata : ALIGN(16)
  {
    *(.rodata .rodata.*)
    . = ALIGN(16);
  } > PAYLOAD_RAM :image

  .data : ALIGN(16)
  {
    *(.data .data.*)
    *(.sdata .sdata.*)
    /* lld always creates a MIPS GOT, though static code does not use it. */
    *(.got .got.*)
    . = ALIGN(4);
  } > PAYLOAD_RAM :image

  .bss (NOLOAD) : ALIGN(16)
  {
    __sbss = .;
    *(.sbss .sbss.*)
    *(.bss .bss.*)
    *(COMMON)
    . = ALIGN(4);
    __ebss = .;
  } > PAYLOAD_RAM :image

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
    *(.comment .comment.*)
    *(.mdebug*)
  }
}

/* The top 16 KiB as in link.x: the exception vectors below the exception stack. The stack of the code is under them. */
_exception_stack_top = ORIGIN(PAYLOAD_RAM) + LENGTH(PAYLOAD_RAM);
_exception_vectors = _exception_stack_top - 0x4000;
_stack_top = _exception_vectors;

ASSERT(_payload_start == ORIGIN(PAYLOAD_RAM), "the entry is not the first word of the payload");
ASSERT((ORIGIN(PAYLOAD_RAM) & 0x3f) == 0, "the segment does not start at a 64-byte boundary, as the ILA needs");
ASSERT((_exception_vectors & 0xfff) == 0, "the vectors are not aligned to 4 KiB, as EBase needs");
ASSERT((__sbss & 3) == 0 && (__ebss & 3) == 0, ".bss is not aligned to a word");
ASSERT(__ebss + 0x10000 <= _stack_top, "less than 64 KiB are left for the stack");
