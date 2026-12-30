# SmartArray HBA (`pm8011-hba`)

Turn legacy **HPE Smart Array G6/G7** hardware-RAID cards (PMC-Sierra PM8011 / PCI `103c:323a`) into open-source **IT-mode SAS/SATA Host Bus Adapters** with direct drive pass-through for ZFS, TrueNAS, Proxmox VE, and Linux.

- **True HBA pass-through:** Raw disk access with S.M.A.R.T., NCQ, and TRIM/UNMAP — no single-disk RAID-0 hacks or vendor metadata.
- **Safe dual-bank updates:** Keeps HPE's stock ILA bootloader intact and leaves stock HPE firmware untouched in the other 4 MiB flash bank; no external programmer required.
- **Self-contained open-source stack:** Bare-metal Rust firmware, Legacy BIOS + UEFI x64 Option ROM, Linux DKMS SCSI driver, and CLI tools with zero `crates.io` dependencies.

## Supported Controllers

All cards share PCI device ID `103c:323a`; per-board differences live in board profiles keyed by subsystem ID.

| Controller | PCI Subsystem ID | Form Factor | Status |
| --- | --- | --- | --- |
| **Smart Array P212** | `103c:3241` | PCIe x8 low-profile | **Verified live (`v0.3.2`, full Proxmox VE boot & 3G SAS expander)** |
| **Smart Array P410i** | `103c:3245` | Embedded on system board | **Verified live (`v0.3.2`, full Proxmox VE boot & 4× 6.0 Gbit/s SAS with DFE)** |
| **Smart Array P410** | `103c:3243` | PCIe x8 | Profile defined; untested on hardware |
| **Smart Array P411** | `103c:3247` | PCIe x8 (external) | Profile defined; untested on hardware |
| **Smart Array P812** | `103c:3249` | PCIe x8 (internal + external) | Expander code ready; live bring-up pending |
| **Smart Array P712m / P711m** | `103c:324a` / `324b` | Blade mezzanine | Profiles defined; untested on hardware |

## Current Status (`v0.3.2`)

**What works today:**
- **Dual-bank P212 & embedded P410i boot + in-OS flashing:** Boots under stock ILA `02.31` (both Bank 1 and Bank 2 on P212; Bank 2 with untouched stock HPE `6.64` in Bank 1 on embedded P410i) with autonomous Flash WCS loading, automatic 3-stage flash slot scaling (`64 -> 256 -> 639 KiB` via `--aap1-slot auto`), in-OS NOR flashing, and DMA-less emergency bank switching.
- **Full 6.0 Gbit/s DFE & staggered SAS spin-up:** Pure-integer hardware receiver DFE adaptation (`CAP_DFE`, sub-ms MBIC Timer 2 pacing, 3-strike 6G→3G fallback) and staggered direct-attach SAS `NOTIFY (ENABLE SPINUP)` (`P+0x2000` bit 26, matching stock `pem_ssu.c`). Live-verified on an **HP ProLiant DL360 G6** (embedded **P410i**, 4× direct-attach **6.0 Gbit/s SAS** drives, zero PHY errors) booting **Proxmox VE 7.0 (`7.0.14-30-pve`)** on ZFS end-to-end.
- **SAS expander & full OS boot:** Live-verified on an **HP ProLiant DL180 G6** with a 12-LFF 3G SAS expander backplane (`x4` wide port, up to 248 targets): boots **Proxmox VE** end-to-end from expander-attached SAS/SATA drives into `pm8011_hba.ko`.
- **Hardened Pre-OS Option ROM (`52,736 B` combined Legacy + UEFI x64):** Legacy BIOS uses **DDIM Runtime Shrink** (`18.5 KiB` POST → **`11.5 KiB` runtime** in shadow RAM), crystal PIT Channel 0 timing, EDD 3.0, 45 s SAS spin-up wait, `[BOOT]` MBR sorting, SAS PCI class `01:07:00`, and safe `INT 13h AH=00h`/`0Dh` controller recovery with `itct_handle` rematching.
- **Hardened Linux DKMS driver (`pm8011_hba.ko`):** Native SCSI host + SATL (S.M.A.R.T. `CK_COND` & ATA error D2H FIS behind expanders, TRIM/UNMAP, NCQ qd 32, SES enclosures), live DFE telemetry in `phy_info`, hardened TMF/EH/AEN/handoff paths with isolated `TARGET_RESET` under concurrent I/O, live >4 GiB 40-bit DMA, and `softdep hpsa` coexistence on Linux 6.12 & **Proxmox VE 7.0**.

**Work in progress:**
- UEFI x64 OS boot verification and multi-hour disk data-integrity soak tests (`verify-disk.sh`) plus fault-injection stress runs.
- Live bring-up on onboard-expander **P812** and other PM8011 boards (P410, P411, P711m, P712m), plus 6G SATA / 6G expander DFE testing.
- Hardware verification of the 639 KiB (`--aap1-slot max`) flash slot, expanded `1.375 MiB` unpack buffer, and live `INT 13h AH=00h`/`0Dh` fault recovery.

> **Note:** Active development — do not use on production storage or irreplaceable data yet.

## Quick Start

Pre-built open-source firmware ELFs, Option ROMs, static Linux CLIs, and DKMS packages are published on [GitHub Releases](https://github.com/glavvra4/smartarray-hba/releases) (no HPE binaries are ever redistributed; you assemble the 4 MiB flash image locally from your own card's backup).

1. **Back up your stock 8 MiB flash twice** over `hpsa` with `pm8011-vfio bmic-dump` and verify both dumps match.
2. **Extract your card's WCS microcode** (`wcs_rev2.bin` / `wcs_rev1.bin`) from your backup and copy it to `/lib/firmware/pm8011/`.
3. **Assemble your 4 MiB HBA image** locally with `pm8011-fwtool build-hba-image --with-wcs --option-rom ... --pci-class sas`.
4. **Flash to the inactive bank** (first time via `bmic-flash`; future updates in-OS via `pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive`).
5. **Install the DKMS driver** (`pm8011-hba-dkms`), reboot, and verify with `probe`, `phy-info`, and `target-list`.

Follow the full step-by-step instructions in **[Getting Started (`docs/getting-started.md`)](docs/getting-started.md)** before flashing anything.

## Documentation

| Category | Document | Description |
| --- | --- | --- |
| **Guides** | [`docs/getting-started.md`](docs/getting-started.md) | Step-by-step backup, WCS extraction, image build, flashing, and DKMS install |
| | [`docs/recovery.md`](docs/recovery.md) | Rollback to stock, bank switching, P410i & `vfio-pci` safety, TSOP-48 recovery |
| | [`docs/building.md`](docs/building.md) | Building from source, `make` targets, and release bundle policy |
| **Subsystems** | [`option-rom/README.md`](option-rom/README.md) | Legacy BIOS (`INT 13h`) & UEFI x64 pre-OS boot drivers |
| | [`driver/README.md`](driver/README.md) | Linux kernel module (`pm8011_hba.ko`) and `pm8011-vfio` CLI |
| | [`firmware/README.md`](firmware/README.md) | Bare-metal MIPS32r2 Rust firmware crates and build modes |
| | [`packaging/README.md`](packaging/README.md) | DKMS packages, `softdep hpsa`, initramfs WCS hook, and disk verification |
| **Specs & RE** | [`docs/architecture.md`](docs/architecture.md) | System architecture, multi-board profiles, memory map, and SAS/PCIe design |
| | [`docs/protocol.md`](docs/protocol.md) | Host↔controller wire protocol (`v1.3`) and `/dev/pm8011_hbaN` UAPI |
| | [`docs/testing.md`](docs/testing.md) | Automated tests, hardware verification levels, and soak testing |
| | [`docs/roadmap.md`](docs/roadmap.md) | Milestones completed, in progress, and planned |
| | [`re/README.md`](re/README.md) | Reverse-engineered PM8011 register maps and stock HPE 6.64 flash layout |

## License & Disclaimer

- **Firmware, Option ROM, protocol crate, host tools, and docs:** [MIT License](LICENSE).
- **Linux kernel driver (`driver/linux/`):** [GNU General Public License v2.0 only (`GPL-2.0-only`)](driver/linux/LICENSE).
- HPE, Smart Array, PMC-Sierra, and Microchip are trademarks of their respective owners. This is an independent open-source project not affiliated with HPE or Microchip; no proprietary firmware or microcode binaries are included.
