# Reverse-Engineering Reference (PMC-Sierra PM8011 / SRC 8x6G)

Text-based hardware register maps and stock HPE firmware format notes for the **PMC-Sierra PM8011** controller family (`103c:323a`):

- [`firmware-layout/stock-6.64-layout.md`](firmware-layout/stock-6.64-layout.md) — Stock HPE `6.64` 4 MiB / 8 MiB flash layout, `CPQ_LZH` container format, checksums, dual-bank selector, ILA ELF loader, BMIC protocol, and NOR CFI driver.
- [`registers/pm8011-memory-uart-boot.md`](registers/pm8011-memory-uart-boot.md) — MIPS 34K memory map, ILA startup, MBIC, UART (`16550`), DDR2 DMC/PHY, timers, interrupts, TWI/SEEPROM, and GPIO.
- [`registers/pm8011-pcie-dma.md`](registers/pm8011-pcie-dma.md) — PCIe Endpoint (DesignWare), BARs, ATU windows, BDMA scatter/gather engine, GSM hardware queues, and MSI-X / MSI / INTx.
- [`registers/pm8011-sas-phy.md`](registers/pm8011-sas-phy.md) — 8-lane SAS/SATA PHY, SERDES, HSST WCS microcode, `initstring` overrides, ITCT/IOST/SGL structures, and SSP/STP/SMP frame formats.

See also [`../docs/architecture.md`](../docs/architecture.md), [`../docs/protocol.md`](../docs/protocol.md), [`../docs/getting-started.md`](../docs/getting-started.md), and [`../docs/recovery.md`](../docs/recovery.md).

## Evidence Tags & Binary Policy

- `[verified]` — confirmed on live hardware or authoritative headers (`hpsa` / `pm8001`).
- `[static]` — observed directly in stock firmware disassembly or binary structure.
- `[inferred]` — deduced from multiple observations; not directly proven.
- `[unverified]` — hypothesis; verify before relying on it.

Raw flash dumps, HPE update packages, extracted vendor binaries (including `wcs_rev*.bin`), and Ghidra databases are **never committed** to this repository; image tooling lives in [`../tools/rust/`](../tools/rust/).
