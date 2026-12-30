# Architecture

`smartarray-hba` replaces the proprietary RAID application on **PMC-Sierra PM8011 (SRC 8x6G)** controllers (PCI `103c:323a`) with an open-source bare-metal Rust HBA firmware (`pm8011-hba`), a combined Legacy BIOS + UEFI x64 Option ROM, and a native Linux SCSI kernel driver (`pm8011_hba.ko`).

```mermaid
flowchart LR
    subgraph Host["Linux Host (x86_64)"]
        BLK["SCSI / Block Layer\n(/dev/sdX, smartctl, fstrim)"]
        CLI["pm8011-vfio CLI\n(diagnostics, flash, rollback)"]
        DRV["pm8011_hba.ko\n(SCSI host, SATL, /dev/pm8011_hbaN)"]
        BLK --> DRV
        CLI -->|/dev/pm8011_hbaN ioctl| DRV
    end

    subgraph Card["Smart Array Controller (PMC-Sierra PM8011)"]
        ILA["Stock HPE ILA Bootloader\n(DDR2 init, bank selector, handoff)"]
        FW["pm8011-hba (Rust, MIPS32r2 LE)\n(BDMA, MSI-X, GSM, SAS/Expander, NOR CFI)"]
        WCS["WCS Sequencer\n(from owner's stock dump)"]
        NOR["8 MiB Parallel NOR Flash\nBank 1: Stock HPE | Bank 2: pm8011-hba"]
        PHY["8x SAS/SATA PHYs (SSP / STP / SMP)"]

        ILA -->|loads ELF from active bank| FW
        FW --> WCS --> PHY
        FW <--> NOR
    end

    DRV <-->|"PCIe BAR0 + BDMA + MSI-X\n(PM8011-HBA v1.3 protocol)"| FW
```

For wire-protocol formats see [`docs/protocol.md`](protocol.md); for hardware register maps see [`re/registers/`](../re/README.md).

## 1. Multi-Board Design

The entire stack is centered on the shared **PM8011** silicon (`pm8011-*`), with board-specific traits (form factor, internal/external PHY layout, cache module policy) isolated in `BoardProfile` tables keyed by PCI subsystem ID:

| Board | Subsystem ID | Form Factor | PHYs (Int + Ext) | Cache Module |
| --- | --- | --- | --- | --- |
| **P212** | `103c:3241` | PCIe card (primary bench) | 4 + 4 | Optional |
| **P410** | `103c:3243` | PCIe card | 8 + 0 | Optional |
| **P410i** | `103c:3245` | Embedded on system board | 8 + 0 | Optional |
| **P411** | `103c:3247` | PCIe card | 0 + 8 | Expected |
| **P812** | `103c:3249` | PCIe card (onboard expander) | 8 + 8 (exp) | Expected |
| **P712m / P711m** | `103c:324a` / `324b` | Blade mezzanine | Board-defined | Optional / Expected |

Adding a new PM8011 board requires updating one table row in four synchronized files: `driver/protocol/src/board.rs`, `driver/linux/pm8011_proto.h`, `tools/rust/crates/pm8011-image/src/board.rs`, and `firmware/crates/pm8011-boot/src/board.rs`.

At boot, `pm8011-hba` reads the authoritative subsystem ID and factory 64-bit IEEE SAS WWN from the ILA handoff block (`0xbc4fff80`). Flash `boot_cfg` in HPE's unified `6.64` image always stores `103c:3241` (P212) even on a P410i, so ILA handoff takes precedence.

## 2. Dual-Bank Flash & Boot Modes

The 8 MiB parallel NOR flash (`MX29LV640EB` on P212) is split into two 4 MiB banks (`0x000000..0x3fffff` and `0x400000..0x7fffff`) chosen by a selector byte at `0x400000`. The firmware supports two boot models:

- **`ila-payload` / `pm8011-hba` (recommended, safe for P212 & P410i):** Keeps HPE's stock ILA bootloader (first 64 KiB) completely untouched. ILA initializes DDR2, verifies the active bank's CRC-32/BZIP2 checksum, and loads the `pm8011-hba` ELF from the `aap1.mem` slot into DDR2 on core 2 (AAP1). `pm8011-fwtool build-hba-image` places 4-instruction sleep stubs in `aap2.mem` and `firmware.stp` so cores 4 and 0 stay halted while preserving HPE's ZMR slots for programmer-less rollback on removable-DIMM cards.
- **`ila-boot` (bench-only, TSOP-48 programmer required):** `pm8011-boot` replaces the first 64 KiB at reset vector `0xbfc00000` and brings up caches, MBIC, UART (`57600 8N1`), read-only TWI/SEEPROM/SPD, and DDR2 (with DQS training fallback) directly from NOR. Never use on a soldered P410i.

`pm8011-hba` is compiled with `-Zunstable-options -Cpanic=immediate-abort`, `--icf=all`, and a single flat `PT_LOAD` segment (`p_align = 64`, `-z max-page-size=64`), matching ILA `02.31`'s exact alignment check `(p_vaddr & (p_align - 1)) == (p_offset & (p_align - 1))`. When the compressed `CPQ_LZH` container grows past the default `64 KiB` `aap1.mem` slot (`65,007 B`), `pm8011-fwtool build-hba-image --aap1-slot auto` automatically swaps `aap1.mem` in `boot_cfg` into the unused `256 KiB` `aap2.mem` slot (`261,615 B`, live-verified on P410i & P212) or the `639 KiB` `firmware.stp` slot (`654,575 B`), and expands the AAP1 unpack buffer (`boot_cfg + 0x1004`) from `320 KiB` (`0x50000`) up to `1.375 MiB` (`0x160000`) when needed.

## 3. Repository Components

| Component | Path | Role |
| --- | --- | --- |
| `pm8011-pac` | `firmware/crates/pm8011-pac/` | Typed MMIO register blocks (zero external deps, layout-tested on host) |
| `pm8011-boot` | `firmware/crates/pm8011-boot/` | Startup assembly, exceptions, UART, timers, TWI/DDR2 (`ila-boot`), handoff parser (`ila-payload`), board profiles |
| `pm8011-hba` | `firmware/crates/pm8011-hba/` | Full HBA firmware: protocol `v1.3` state machine, PCIe/BDMA/GSM, MSI-X, 6 Gbit/s DFE adaptation, staggered SAS spin-up, wide-port & expander stack, NOR CFI driver, GSM log ring |
| `option-rom` | `option-rom/` | `52,736 B` combined Legacy BIOS (`18,944 B` POST → `11,776 B` runtime via DDIM shrink) + UEFI x86_64 (`33,792 B`) pre-OS boot driver |
| `pm8011-proto` | `driver/protocol/` | Shared `no_std` wire-protocol crate mirrored by `driver/linux/pm8011_proto.h` |
| `pm8011_hba.ko` | `driver/linux/` | Linux SCSI host + SATL (S.M.A.R.T., NCQ, TRIM/UNMAP) + `/dev/pm8011_hba<N>` control/flash char device |
| `pm8011-vfio` | `driver/vfio/` | Host CLI for `/dev/pm8011_hba<N>`, direct BAR0 diagnostics, stock BMIC dump/flash, and VFIO |
| `pm8011-image` / `pm8011-fwtool` | `tools/rust/` | 4 MiB / 8 MiB flash parser, verifier, WCS extractor, Option ROM packer, and `build-hba-image` |

Hardware-touching `unsafe` code in `pm8011-hba` is isolated under `hw/`; the protocol engine, SAS/expander state machine, and CFI flash logic run on host mocks (`MockHostBus`, `MockSasHw`, `MockNor`) in `make test`.

## 4. Memory Map (`pm8011-hba` / `ila-payload`)

| Region / Structure | Address | Notes |
| --- | --- | --- |
| Firmware payload (`PAYLOAD_RAM`) | `0x80180000..0x80300000` (1.5 MiB) | Cached DDR2: `.text`, `.rodata`, `.data`, `.bss`, stack, exception vectors (`0x802fc000`) |
| Bounce, SGL & NCQ buffers | `.bss` in DDR2 (64 B aligned) | 64 KiB DMA bounce buffer, 256×1 KiB SGLs, shadow IOST; explicit D-cache flush/invalidate |
| `CfgTable` | GSM `+0x1000` (256 B) | Published to host at `BAR0+0x1000` |
| Firmware log ring | GSM `+0x2000` (8 KiB) | Mirrors UART to `BAR0+0x2000`; readable even after panic/exception |
| BDMA pool 2 / ITCT / SAS rings | GSM `+0x50000`, `+0x70000..0xda7ff` | Pool 2 BST, 256×`0x60` ITCT entries, IDENTIFY & SAS TX/RX rings |
| IOST (`1024 × 0x40`) | `0x9c640000` (High-GSM Bank 2) | **Cached `kseg0` only** with explicit D-cache writeback (`0x15`) / invalidate (`0x11`) |
| ILA handoff block | `0xbc4fff80` | Active bank, boot mode (FFR/ZMR), subsystem ID, factory SAS WWN |
| Parallel NOR flash window | `0xb8000000` (8 MiB) | Bank 1 (`0x000000`), Bank 2 (`0x400000`), Flash WCS (`+0x300000`), ExpROM (`+0x340000`) |

## 5. Subsystems Overview

### PCIe Endpoint, BDMA & MSI-X
- **Warm startup:** Preserves the PCIe link and GSM queue geometry left by stock ILA, shifting `expansion_rom_axi` to match the running bank (`0x18_40340000` on Bank 1, `0x18_40740000` on Bank 2).
- **Command flow:** Host writes SQEs to its ring and rings `BAR0+0x40` (GSM queue #9). Firmware polls queue #9, fetches SQEs/write data via BDMA FIFO `0x4b`, returns read data and 16-byte CQEs via FIFO `0x45`, and posts MSI-X interrupts to `0x1c0_0000_0000 + 4 * vector`.
- **40-bit DMA window:** Firmware advertises `CAP_DMA_64BIT` while rejecting overlaps with PM8011 internal AXI/MSI windows (`0x100_0000_0000..0x1c0_0001_0000`); the Linux driver caps allocations with `DMA_BIT_MASK(40)` (`< 1 TiB`).
- **Fault isolation & reset:** `DB_SOFT_RESET` waits for BDMA and active PHYs to quiesce while preserving clean idle attached PHYs for fast Option ROM → OS handoff. `DB_EMERGENCY_SWITCH_BANK` is checked ahead of `DB_SOFT_RESET` so bank switching works even if DMA wedges.

### SAS/SATA, Wide Ports, Expanders & WCS Microcode
- **WCS microcode:** The PM8011 HSST sequencer requires vendor microcode (`wcs_rev2.bin` for rev C, `wcs_rev1.bin` for rev B) extracted from the owner's stock dump. Firmware automatically loads an embedded `PM8011WC` package from `+0x300000` of the active flash bank before BIOS/UEFI Option ROM execution, or accepts runtime `LOAD_WCS` from `pm8011_hba.ko` (`/lib/firmware/pm8011/`). Without WCS, disk commands return `UNSUPPORTED` while controller and flash commands still work.
- **6 Gbit/s DFE & staggered SAS spin-up:** Pure-integer hardware receiver DFE adaptation (`sas/dfe/*`, `CAP_DFE`) runs at sub-millisecond MBIC Timer 2 cadence (`~202 µs`), adapts CTLE gain, phase interpolator, and taps (`dlev`, `h1..h5`), and falls back to 3 Gbit/s after three consecutive 6G failures. Direct-attach SAS drives receive staggered `NOTIFY (ENABLE SPINUP)` (`P+0x2000` bit 26, up to 2 PHYs per 2 s window) matching stock `pem_ssu.c`.
- **Wide ports & expanders (`v0.3.0` / protocol `v1.3`):** HBA PHYs sharing an attached SAS address automatically aggregate into a single wide port. Asynchronous BFS `ExpanderDiscovery` (`SMP REPORT GENERAL` + `DISCOVER`, inline TX ≤ 52 B and indirect DDR ≤ 1028 B) exposes up to 248 direct and expander-attached targets (ITCT handles `8..255`) via `OP_TARGET_LIST` and supports targeted `OP_TARGET_RESET` without bouncing the expander uplink.
- **Error handling:** Stale completions are dropped via IOST generation tags; hardware IOST cache invalidation (`0xbf821048`) follows stock `aap2.mem` flush order; IMQ `op0/1/2/3/5` follow stock priority and deferred-error rules; SATA FIS stitching combines `hdr+0x2c` with ring `0x7f`; SATA NCQ errors trigger automatic `READ LOG EXT` page `10h` recovery and wide-port connection release; PHY transfer errors halt the PHY before completing in-flight commands as `DMA_ERROR`/`ABORTED`.

### NOR CFI Flash & Pre-OS Option ROM
- **Universal NOR CFI driver:** Implements both AMD (`0x0002`, verified live on `MX29LV640EB`) and Intel (`0x0001`/`0x0003`) CFI command sets, enforcing write protection on the ILA bootblock, bank selector, and active running bank while keeping `heartbeat` ticking during long sector erases.
- **Combined Option ROM (`option-rom/`):** A `52,736 B` PCI 3.0 chain (`18,944 B` POST / `11,776 B` runtime Legacy BIOS + `33,792 B` UEFI x64) stored at `+0x340000` with synchronized PCI class `01:07:00` (SAS HBA). See [`option-rom/README.md`](../option-rom/README.md).
