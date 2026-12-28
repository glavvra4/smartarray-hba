/* The memory of the PM8011 as core 2 (AAP1) sees it: re/registers/pm8011-memory-uart-boot.md, 2.2 and 3.1. */
MEMORY
{
  /* The boot block of the flash, uncached (kseg1); the reset vector is its first word. */
  FLASH_ILA  (rx)  : ORIGIN = 0xbfc00000, LENGTH = 64K
  /* The exception vectors (EBase) at the bottom, written at run time, and the exception stack at the top. */
  SRAM_EXCEP (rwx) : ORIGIN = 0x9c410000, LENGTH = 16K
  /* .data, .bss and the stack, where the ILA has them for this core. */
  SRAM_AAP1  (rwx) : ORIGIN = 0x9c414000, LENGTH = 32K
  /* Usable only after the DDR2 initialization; no section is placed here. */
  DDR2       (rwx) : ORIGIN = 0x80000000, LENGTH = 256M
}
