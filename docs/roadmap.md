# Roadmap: HPE Smart Array (PM8011) → Open-Source Rust HBA

Goal: turn HPE Smart Array RAID controllers built on the **PMC-Sierra PM8011 / SRC 8x6G** (PCI `103c:323a`) into open-source IT/HBA controllers with direct OS access to SAS/SATA disks — covering hardware reverse engineering, bare-metal Rust firmware for the MIPS core, a native Linux kernel driver, and userspace flash/diagnostic tooling.

## Platform and Supported Boards

The project is architected around the PM8011 chip itself rather than any individual board ([Architecture](architecture.md#1-multi-board-architecture)). Individual models are represented as board profiles keyed by PCI subsystem ID:

| Board | Subsystem ID | Project Role |
|---|---|---|
| **P212** | `103c:3241` | Primary bench hardware (removable PCIe card) |
| **P410i** | `103c:3245` | Secondary target (soldered onto server motherboards) |
| **P410, P411, P812, P712m, P711m** | `103c:3243`, `3247`, `3249`, `324a`, `324b` | Same silicon family; supported in code, pending hardware testing |

Firmware supports two boot modes:

| Mode | Boot Mechanism | Target Use Case |
|---|---|---|
| `ila-boot` | Replaces stock ILA bootblock at `0xbfc00000` | Bench cards recoverable with an external TSOP-48 programmer |
| `ila-payload` / `pm8011-hba` | Launched from DDR2 by stock HPE ILA (or JTAG) | Soldered P410i and daily-driver P212: stock HPE bootloader stays untouched |

## Project Progress Summary (as of 2026-12-29)

- **Stage 0 (Reverse Engineering & Tooling):** **Complete for P212.** Verified 8 MiB dual-bank flash dump (`bmic-dump`, two matching reads), static analysis of HPE 6.64, PCIe/DMA, SAS/SATA, and NOR CFI, plus `pm8011-image` and `pm8011-fwtool` are all working. UART and JTAG pads are unpopulated on P212, but diagnostics, flashing, and rollback all work purely in software over BAR0 / `/dev/pm8011_hba0` / ZMR. Acquiring a dedicated flash backup of P410i remains ahead.
- **Stage 1 (Bare-Metal Rust Bootloader):** **Complete in code** (`pm8011-pac`, `pm8011-boot` in `ila-boot` and `ila-payload` modes, board profiles). The `ila-payload` / `pm8011-hba` boot path runs on live P212 hardware from both flash banks under stock ILA `02.31`.
- **Stage 2 (PCIe Endpoint, DMA, Host Driver & DKMS Release `0.1.0`):** **Complete and verified on live P212.** Covers the [PM8011-HBA v1.2 protocol](protocol.md) (`pm8011-proto`), bare-metal `pm8011-hba 0.1.0` (`50,829 / 65,007 B` compressed in `aap1.mem`), Linux driver `pm8011_hba.ko` packaged via DKMS (`softdep hpsa pre: pm8011_hba`, `initramfs-tools` hook with `wcs_rev2.bin`, 4 queues depth 256, `PCI_IRQ_AFFINITY`, `AEN`, `fw_dma_mask_bits=64`, `controller_reset`), `pm8011-vfio` (`drv`/`bar0`/`bmic-*`), dual-bank NOR CFI flashing, and `emergency-switch-bank`. Remaining: physical IOVA > 4 GiB test with `iommu.forcedac=1`.
- **Stage 3 (SAS/SATA PHY & Disk I/O):** The SAS/SATA stack (`SasTransport`, STP/SSP/NCQ/SMP, SATL, Linux SCSI host, `LOAD_WCS`, `PHY_CONTROL`, `AEN`) is **implemented** and mock-tested; `LOAD_WCS`, 8-PHY bringup, `PHY_CONTROL`, and `AEN` delivery are verified on live P212. Next: live SAS/SATA disk I/O and 6 Gbit/s DFE receiver adaptation.
- **Stage 4 (Verification & Production Hardening):** [Testing plan](testing.md), [Flashing & Recovery runbook](flashing-and-recovery.md), [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh), and `fio` profiles are ready. Multi-hour data-integrity soak runs await attaching test drives on P212, followed by P410i bring-up.

## Stage 0: Hardware Baseline and Reverse Engineering

1. **Hardware inspection and flash backup** *(P212 complete; P410i pending)*
   - Confirmed P212 flash IC: Macronix `MX29LV640EBTI-70G` (8 MiB parallel NOR, TSOP-48), dual 4 MiB banks, bank selector at `0x400000`.
   - Verified full 8 MiB flash dump and inactive-bank flashing via stock BMIC (`pm8011-vfio bmic-dump` / `bmic-flash`) and `pm8011-fwtool inspect`.
   - Remaining: map UART and JTAG test pads on PCB (pinout and voltage levels); acquire full verified 8 MiB dump of P410i before any P410i writes.
2. **Stock firmware & register analysis** *(Complete on HPE 6.64)*
   - Image container layout (`CPQ_LZH`), checksums, and absence of cryptographic signing: [`re/firmware-layout/stock-6.64-layout.md`](../re/firmware-layout/stock-6.64-layout.md).
   - MIPS 34K (MIPS32r2 LE) memory map, ILA startup, TWI, DDR2, and UART: [`re/registers/pm8011-memory-uart-boot.md`](../re/registers/pm8011-memory-uart-boot.md).
   - PCIe endpoint, GSM queues, BDMA, and MSI-X: [`re/registers/pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md).
   - 8-lane SAS/SATA PHY, SERDES, WCS, and IOST/ITCT transport: [`re/registers/pm8011-sas-phy.md`](../re/registers/pm8011-sas-phy.md).
   - Rust tooling (`pm8011-image`, `pm8011-fwtool`): inspect, verify, unpack, repack, ELF check, WCS extraction, bootblock patching, and `build-hba-image`.

## Stage 1: Bare-Metal Rust Bringup (`pm8011-pac`, `pm8011-boot`)

1. **Toolchain and linker setup** *(Complete)*
   - `no_std` MIPS32r2 little-endian builds with separate linker scripts for `ila-boot` (`0xbfc00000`) and `ila-payload` (`0x80180000`), plus `BoardProfile` detection.
2. **UART bringup & DDR2/peripheral init** *(Implemented; hardware UART test pending)*
   - UART0/UART1 (`57600 8N1`), MIPS caches/TLB/exceptions, TWI SEEPROM/SPD reader, DDR2 DMC/PHY init with DQS training fallback, and HR timer / CP0 Compare interrupt self-test.
   - Next: confirm UART output on P212 with `picocom`/`minicom`, verify `ila-boot` with an external TSOP-48 programmer, and validate `ila-payload` boot on P410i.

## Stage 2: PCIe Endpoint, DMA, and Host Driver (`pm8011-hba`, `pm8011_hba.ko`)

1. **Firmware PCIe/BDMA/GSM/Flash engine** *(Verified on P212)*
   - BAR0 (2 MiB) `CfgTable` + GSM log ring, `INBOUND_POST_Q` via GSM queue #9, BDMA FIFOs `0x4b`/`0x45`, MSI-X signaling, and universal NOR CFI driver with dual-bank write protection.
2. **Protocol & Linux kernel driver** *(Verified on P212, release `0.1.0`)*
   - [PM8011-HBA v1.2 protocol](protocol.md) shared across `pm8011-proto` (Rust `no_std`) and `driver/linux/pm8011_proto.h` (C), including `CAP_DMA_64BIT` and `CAP_AEN`.
   - Native Linux module `pm8011_hba.ko` and DKMS packaging ([`packaging/README.md`](../packaging/README.md)) for all `103c:323a` boards: read-only stock-card protection, `softdep hpsa pre: pm8011_hba`, `initramfs-tools` WCS hook, handshake, self-test (`NOP`, `IDENTIFY_CONTROLLER`, `ECHO_DMA`), sysfs diagnostics (`aen_events`, `missed_irqs`, `controller_reset`), and `/dev/pm8011_hba<N>` flash/control char device.
   - Remaining: verify `Cold` PCIe/GSM init, physical >4 GiB IOVA with `iommu.forcedac=1`, legacy INTx/MSI fallback, and P410i hardware.

## Stage 3: SAS/SATA PHY, Link Layer, and Direct Disk Access

1. **8-channel SAS/SATA PHY bringup** *(Implemented; WCS + 8 PHY init verified on P212)*
   - Runtime `LOAD_WCS` microcode loading, PHY state machine, OOB link bringup, error counters, and `PHY_INFO`/`PHY_CONTROL`.
   - Remaining: implement 6 Gbit/s DFE receiver adaptation (currently defaults to 1.5/3 Gbit/s).
2. **STP (SATA) and SSP (SAS) transport** *(Implemented; live drive testing pending)*
   - Full `STP_EXEC` (PIO, DMA, NCQ + automatic `READ LOG EXT 10h` recovery), `SSP_EXEC`, `SSP_TMF`, and `SMP_EXEC`.
3. **Linux SCSI/SATL integration** *(Implemented; live drive testing pending)*
   - `pm8011_scsi.c` and `pm8011_satl.c` expose attached SAS and SATA drives as standard `/dev/sdX` block devices with direct S.M.A.R.T. passthrough and SCSI error handling.

## Stage 4: Data Integrity Verification and Production Readiness

- Execute the full [Verification and Stress-Testing Plan](testing.md): multi-hour `fio --verify=crc32c`, `badblocks -w`, cross-controller verification, hot-plug/reset fault injection, and debug-kernel (`KASAN`, `PROVE_LOCKING`, `DMA_API_DEBUG`, `kmemleak`) checks on both SATA and SAS drives.
- Validate P410i on real server hardware (including chassis fan/thermal behavior and backplane PHY mapping) before production deployment.
