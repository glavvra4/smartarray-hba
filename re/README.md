# Reverse Engineering HPE Smart Array (PM8011 / SRC 8x6G)

This directory contains reproducible text-based reverse-engineering reference documentation for the PMC-Sierra PM8011 (SRC 8x6G) controller family used on HPE Smart Array P212 / P410 / P410i / P411 / P812 boards:

- [`firmware-layout/stock-6.64-layout.md`](firmware-layout/stock-6.64-layout.md) — 4 MiB stock firmware image layout (HPE 6.64 / `CP027071`), CPQ_LZH (LZHUF) container format, GHS-LZSS bootblock data, checksums (8-bit additive and CRC-32/BZIP2), dual-bank selection, ILA ELF loader, BMIC flash protocol, and NOR CFI driver.
- [`registers/pm8011-memory-uart-boot.md`](registers/pm8011-memory-uart-boot.md) — early ILA boot trace, physical memory and TLB maps, MMIO windows, MBIC, UART (16550), DDR2 initialization, timers, interrupt controller (CICINT/NMI), TWI/SEEPROM, and GPIO.
- [`registers/pm8011-pcie-dma.md`](registers/pm8011-pcie-dma.md) — PCIe Endpoint (DesignWare), BARs, ATU translation windows, BDMA scatter/gather engine, GSM hardware ring queues, MSI-X / MSI / INTx, and host command/completion paths.
- [`registers/pm8011-sas-phy.md`](registers/pm8011-sas-phy.md) — SAS/SATA subsystem, PHY/SERDES registers, HSST sequencer microcode (WCS), initstring register overrides, ITCT/IOST/SGL structures, and SSP/STP/SMP frame formats.

See also the higher-level project documentation:
- [`../docs/architecture.md`](../docs/architecture.md)
- [`../docs/protocol.md`](../docs/protocol.md)
- [`../docs/flashing-and-recovery.md`](../docs/flashing-and-recovery.md)

## Verification Tags

All technical documents in this directory mark claims by evidence level:

- `[verified]` — confirmed on live hardware or cross-checked against an authoritative external source (e.g., Linux `hpsa` / `pm8001` headers).
- `[static]` — directly observed in disassembly or binary dumps of the stock firmware.
- `[inferred]` — deduced from multiple observations; not directly proven.
- `[unverified]` — hypothesis, recalled from memory, or not yet established; verify before relying on it.

## Binary Artifact Policy

- Raw flash dumps, HPE firmware update packages, extracted vendor binaries (including HSST WCS microcode tables), and Ghidra databases are **never committed** to this repository.
- Inspection, checksum verification, unpacking, and HBA image assembly are implemented in `pm8011-fwtool` ([`../tools/rust/crates/pm8011-fwtool/`](../tools/rust/crates/pm8011-fwtool/)).
