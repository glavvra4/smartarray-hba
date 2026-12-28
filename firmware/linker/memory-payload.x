/* The memory of the ila-payload build: DDR2 that the stock ILA has initialized, cached (kseg0). */
MEMORY
{
  /* Placed at 0x80180000..0x80300000 (1.5 MiB): strictly above the stock IOP .sal section (0x80100000..0x8017ffff,
     re/firmware-layout/stock-6.64-layout.md, 6.5) and below the stock AAP2 region (0x80320000), inside AAP1 DDR2
     space without touching ILA SRAM. */
  PAYLOAD_RAM (rwx) : ORIGIN = 0x80180000, LENGTH = 1536K
}
