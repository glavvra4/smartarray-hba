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
- **Stage 2 (PCIe Endpoint, DMA, Host Driver & DKMS Release `0.2.0`):** **Complete and verified on live P212 (Bank 1 + Bank 2).** Covers the [PM8011-HBA v1.2 protocol](protocol.md) (`pm8011-proto`), bare-metal `pm8011-hba 0.2.0` (`52,540 / 65,007 B` compressed in `aap1.mem`), Linux driver `pm8011_hba.ko` packaged via DKMS `0.2.0` (`softdep hpsa pre: pm8011_hba`, `/usr/share/initramfs-tools/hooks/pm8011-hba` with `wcs_rev2.bin`, `proxmox-default-headers | pve-headers` support, 4 queues depth 256, `PCI_IRQ_AFFINITY`, `AEN` with automatic re-arm after `controller_reset`, `fw_dma_mask_bits=40` `< 1 TiB` avoiding PM8011 internal AXI/MSI windows, `controller_reset`), `pm8011-vfio` (`drv`/`bar0`/`bmic-*` with `--allow-embedded` safety guards on all flash write/switch commands), dual-bank NOR CFI flashing, and `emergency-switch-bank`. Remaining: physical IOVA > 4 GiB test (`< 1 TiB`) with `iommu.forcedac=1`.
- **Stage 3 (SAS/SATA PHY & Disk I/O):** The SAS/SATA stack (`SasTransport`, STP/SSP/NCQ/SMP, SATL, Linux SCSI host with `max_lun = 256`, `LOAD_WCS`, `PHY_CONTROL`, `AEN` including `EVENT_BROADCAST`) is **implemented**, hardened (`SasTransport::reset()` preserving clean idle attached PHYs across `DB_SOFT_RESET`, Intel CFI block unlock, NCQ/FLUSH fairness, VPD `0xB0` UNMAP, FUA, EH), and mock-tested; `LOAD_WCS`, 8-PHY bringup, `PHY_CONTROL`, and `AEN` delivery (including across `controller_reset`) are verified on live P212. Next: live SAS/SATA disk I/O and 6 Gbit/s DFE receiver adaptation.
- **Stage 4 (Verification & Production Hardening):** [Testing plan](testing.md), [Flashing & Recovery runbook](flashing-and-recovery.md), [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) (with `blkid -p`, `/boot`, `/proc/swaps`, and `zpool` safety guards), and `fio` profiles are ready. Multi-hour data-integrity soak runs await attaching test drives on P212, followed by P410i bring-up (direct-attach 8-PHY backplanes only; SAS expanders are planned separately).
- **Stage 5 (Legacy BIOS & UEFI x86_64 Boot Option ROM + Autonomous Flash WCS):** **Implemented, hardened, and verified on live P212 (Bank 1 + Bank 2).** Includes autonomous Flash WCS (`PM8011WC` @ `0x300000`, IEEE CRC-32 `0x9abc28a7`), active-bank `ExpROM` window switching (`AXI 0x1840340000` on Bank 1, `AXI 0x1840740000` on Bank 2), 16-bit Legacy BIOS Option ROM (`option-rom/legacy/`, `13,824 B <= 16 KiB`, `$PnP`/`BCV`, BBS 1.01 DDIM `0x0120`, `INT 13h` CHS + EDD `0x21`, BAR4 I/O + MMIO fallback, EBDA, Port `0x61` timebase, SAS PUIS/UA), zero-dependency Rust `no_std` UEFI x86_64 Boot Service Driver (`option-rom/uefi/`, `31,232 B` PE32+, `CreateEventEx` `ExitBootServices`, `DriverBinding`, `BlockIo`, `ComponentName2`, SAS PUIS/UA), and `pm8011-fwtool` (`build-option-rom`, `inspect-rom`, `--with-wcs`, `--option-rom`, `--allow-unknown-wcs` with `KNOWN_WCS` SHA-256 checks). The hardened `0.2.0` image (`45,056 B` combined Option ROM) is verified live on Bank 1 (and the earlier Option ROM + Flash WCS build on Bank 2). Next: live OS boot testing from an attached SATA/SAS drive.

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

1. **Firmware PCIe/BDMA/GSM/Flash engine** *(Verified on P212, Bank 1 + Bank 2)*
   - BAR0 (2 MiB) `CfgTable` + GSM log ring, `INBOUND_POST_Q` via GSM queue #9, BDMA FIFOs `0x4b`/`0x45`, MSI-X signaling, active-bank `ExpROM` window switching, and universal NOR CFI driver (AMD `0x0002` and Intel `0x0001`/`0x0003` with block unlock) with dual-bank write protection.
2. **Protocol & Linux kernel driver** *(Verified on P212, release `0.2.0`)*
   - [PM8011-HBA v1.2 protocol](protocol.md) shared across `pm8011-proto` (Rust `no_std`) and `driver/linux/pm8011_proto.h` (C), including `CAP_DMA_64BIT` (capped at `DMA_BIT_MASK(40)` `< 1 TiB` in Linux) and `CAP_AEN` (including `EVENT_BROADCAST` and automatic re-arm after `controller_reset`).
   - Native Linux module `pm8011_hba.ko` and DKMS `0.2.0` packaging ([`packaging/README.md`](../packaging/README.md)) for all `103c:323a` boards: read-only stock-card protection, `softdep hpsa pre: pm8011_hba`, `/usr/share/initramfs-tools/hooks/pm8011-hba` WCS hook, `proxmox-default-headers | pve-headers` support, handshake, self-test (`NOP`, `IDENTIFY_CONTROLLER`, `ECHO_DMA`), sysfs diagnostics (`aen_events`, `missed_irqs`, `fw_dma_mask_bits`, `controller_reset`), and `/dev/pm8011_hba<N>` flash/control char device with `--allow-embedded` guards.
   - Remaining: verify `Cold` PCIe/GSM init, physical >4 GiB IOVA (`< 1 TiB`) with `iommu.forcedac=1`, legacy INTx/MSI fallback, and P410i hardware.

## Stage 3: SAS/SATA PHY, Link Layer, and Direct Disk Access

1. **8-channel SAS/SATA PHY bringup** *(Implemented; Flash WCS + `LOAD_WCS` + 8 PHY init verified on P212)*
   - Autonomous Flash WCS (`PM8011WC`) and runtime `LOAD_WCS` microcode loading, PHY state machine, `SasTransport::reset()` preserving clean idle attached PHYs across `DB_SOFT_RESET`, OOB link bringup, error counters, `PHY_INFO`/`PHY_CONTROL`, and `AEN` (`EVENT_PHY_CHANGE` + `EVENT_BROADCAST`).
   - Remaining: implement 6 Gbit/s DFE receiver adaptation (currently defaults to 1.5/3 Gbit/s) and SAS expander support (P812 onboard expander and ProLiant expander backplanes).
2. **STP (SATA) and SSP (SAS) transport** *(Implemented; live drive testing pending)*
   - Full `STP_EXEC` (PIO, DMA, NCQ + automatic `READ LOG EXT 10h` recovery), `SSP_EXEC`, `SSP_TMF`, and `SMP_EXEC`.
3. **Linux SCSI/SATL integration** *(Implemented; live drive testing pending)*
   - `pm8011_scsi.c` (`max_lun = 256`) and `pm8011_satl.c` expose direct-attach SAS and SATA drives as standard `/dev/sdX` block devices with direct S.M.A.R.T. passthrough, TRIM/UNMAP, FUA, and SCSI error handling.

## Stage 4: Data Integrity Verification and Production Readiness

- Execute the full [Verification and Stress-Testing Plan](testing.md): multi-hour `fio --verify=crc32c`, `badblocks -w`, cross-controller verification, hot-plug/reset fault injection, and debug-kernel (`KASAN`, `PROVE_LOCKING`, `DMA_API_DEBUG`, `kmemleak`) checks on both SATA and SAS drives.
- Validate P410i on real server hardware (direct-attach backplane, chassis fan/thermal behavior, and backplane PHY mapping) before production deployment.

## Stage 5: Legacy BIOS & UEFI x86_64 Boot Option ROM + Autonomous Flash WCS

1. **Autonomous Flash WCS (`PM8011WC`) & Active-Bank `ExpROM`** *(Verified on live P212, Bank 1 + Bank 2)*
   - `pm8011-fwtool build-hba-image --with-wcs` embeds the owner's extracted WCS tables (validated against HPE 6.64 `KNOWN_WCS` SHA-256 digests unless `--allow-unknown-wcs` is passed) at `+0x300000` inside the 4 MiB bank image.
   - `pm8011-hba` loads WCS directly from the active NOR bank before BIOS/UEFI Option ROM execution and shifts `expansion_rom_axi` to match the running bank (`AXI 0x1840340000` on Bank 1, `AXI 0x1840740000` on Bank 2).
2. **Combined Legacy BIOS + UEFI x86_64 PCI Option ROM (`option-rom/`, `45,056 B`)** *(Built, unit-tested, and PCI ROM readback verified on live P212; live drive OS boot pending)*
   - **Legacy BIOS (`option-rom/legacy/`, `13,824 B`):** 16-bit real-mode `$PnP`/`BCV` ROM with BBS 1.01 DDIM (`0x0120`), `INT 13h` CHS + EDD `0x21` (LBA64), BAR4 I/O hot path + MMIO fallback, EBDA state, Port `0x61` timebase, and SAS PUIS/UA handling.
   - **UEFI x86_64 (`option-rom/uefi/`, `31,232 B`):** Zero-dependency Rust `no_std` PE32+ Boot Service Driver implementing `EFI_DRIVER_BINDING_PROTOCOL`, `EFI_BLOCK_IO_PROTOCOL`, `EFI_COMPONENT_NAME2_PROTOCOL`, SAS PUIS/UA handling, and `CreateEventEx` `ExitBootServices` soft-reset for clean handoff to the OS driver.
   - Remaining: end-to-end Legacy BIOS and UEFI x86_64 OS boot verification from physical SATA and SAS drives on P212 and ProLiant servers.
