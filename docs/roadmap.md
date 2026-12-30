# Roadmap

Goal: turn HPE Smart Array G6/G7 controllers on **PMC-Sierra PM8011** (`103c:323a`) into reliable open-source IT-mode SAS/SATA HBAs with pre-OS boot support.

## Done (`v0.3.2`)

- [x] **Reverse engineering & image tooling:** Documented HPE `6.64` dual-bank flash layout, MIPS/UART/DDR2, PCIe/BDMA, and SAS/PHY/DFE/SSU register maps (`re/`); built `pm8011-image` and `pm8011-fwtool` (`inspect`, `verify`, `check-elf` with exact ILA `0xaa000016` alignment check, `extract-wcs`, `build-option-rom`, `build-hba-image --with-wcs --option-rom --pci-class sas --aap1-slot auto|keep|wide|max`, and dynamic `boot_cfg` unpack-buffer expansion up to `1.375 MiB`).
- [x] **Bare-metal Rust bootloader & HBA firmware (`pm8011-boot`, `pm8011-hba`):** Multi-board profiles, single-segment 64 B aligned MIPS32r2 ELF (`126,480 B` stripped / `74,362 B` `CPQ_LZH`), dual-bank boot under stock ILA `02.31` (P212 Bank 1 & 2, embedded P410i Bank 2 with 256 KiB slot swap), PCIe/BDMA/GSM engine, 4 queues (depth 256), 4x MSI-X, 40-bit DMA mask (`< 1 TiB`, live >4 GiB DMA verified on Linux 7.0), BAR0 log ring, `AEN` with automatic re-arm across `controller_reset`, universal NOR CFI flashing (AMD + Intel command sets), `emergency-switch-bank`, and ZMR rollback.
- [x] **6 Gbit/s DFE adaptation & staggered SAS spin-up:** Pure-integer hardware DFE receiver adaptation (`CAP_DFE`, sub-ms MBIC Timer 2 pacing, 3-strike 6G→3G fallback, live `dfe_*` telemetry in `PHY_INFO`), full stock IMQ error/FIS handling, and staggered direct-attach SAS `NOTIFY (ENABLE SPINUP)` (`P+0x2000` bit 26) — **live-verified on embedded P410i (HP ProLiant DL360 G6, 4× direct-attach 6.0 Gbit/s SAS drives, zero PHY errors, full Proxmox VE 7.0 ZFS boot)**.
- [x] **Wide ports & SAS expander discovery (protocol `v1.3`):** `x4` wide port aggregation, `IOST` via cached `kseg0`, inline + indirect DDR `SMP_EXEC`, asynchronous BFS `ExpanderDiscovery` (up to 248 targets via `OP_TARGET_LIST` / `OP_TARGET_RESET` with SATA `SMP HARD RESET`), expander-attached SATA `hdr+0x2c` D2H/SDB FIS stitching (including `CK_COND` Non-Data/DMA/PIO Data-In and ATA `ABRT` errors), and `EVENT_BROADCAST` — **live-verified on P212 (HP ProLiant DL180 G6 12-LFF 3G SAS expander backplane: SATA + SAS drives + SES enclosure, concurrent `TARGET_RESET` isolation & 3-drive RW/verify stress with zero errors, full Proxmox VE boot)**.
- [x] **Hardened Linux DKMS driver & CLI (`pm8011_hba.ko`, `pm8011-vfio`):** Native SCSI host (`max_id = 248`, `max_lun = 256`), full SATL (NCQ, TRIM/UNMAP, S.M.A.R.T. passthrough), hardened TMF/EH/AEN/handoff paths, live DFE column in `phy_info`, `/dev/pm8011_hba<N>` UAPI v2, `--allow-embedded` guards (including `emergency-switch-bank`), `softdep hpsa` coexistence, `initramfs` WCS hook, and Debian/Ubuntu/Proxmox DKMS packaging.
- [x] **Hardened Combined Legacy BIOS + UEFI x64 Option ROM (`52,736 B`):** Autonomous Flash WCS (`PM8011WC`), active-bank `ExpROM` window switching, PCI class `01:07:00`, Legacy BIOS with **DDIM Runtime Shrink** (`18,944 B` POST → **`11,776 B` runtime** in shadow RAM, up to 24 drives, crystal PIT Ch0 timing, EDD 3.0, 45 s SAS spin-up, `[BOOT]` MBR sorting, safe `AH=00h`/`0Dh` controller recovery — **live-verified booting Proxmox VE end-to-end on both P212 12-LFF expander and embedded P410i 6G direct SAS**), and zero-dependency Rust UEFI x64 driver (`33,792 B`, up to 64 drives, fault recovery & DAC fallback, clean `ExitBootServices` handoff).

## In Progress

- [ ] **Sustained disk I/O & data-integrity soak testing:** Multi-hour `verify-disk.sh` / `fio --verify=crc32c`, `badblocks -w`, cross-controller verification, NCQ error recovery, and hot-plug / reset fault injection on both direct-attach (6G SAS/SATA) and expander backplanes.
- [ ] **UEFI x64 Pre-OS boot verification:** End-to-end OS boot verification under UEFI x86_64 from attached SAS and SATA drives (Legacy BIOS Proxmox VE boot is live-verified on both P212 and P410i).
- [ ] **Live P812 & additional board bring-up:** Onboard-expander P812 bring-up, 6G SATA & 6G SAS expander DFE verification, Intel CFI NOR verification (if encountered), and ProLiant server thermal/fan telemetry checks.
- [ ] **Extended scaling & recovery hardware tests:** Live boot verification of the 639 KiB (`--aap1-slot max`) slot, `1.375 MiB` unpack buffer expansion, and live `INT 13h AH=00h`/`0Dh` fault recovery.

## Planned

- [ ] **TX CLD / trace-loss tuning:** Apply flash CLD / backplane loss-factor TX pre-emphasis tables for long/high-loss channels if needed alongside RX DFE.
- [ ] **Cascaded / multi-expander soak testing:** Stress-test deep expander topologies and targeted `OP_TARGET_RESET` under concurrent I/O.
- [ ] **Hardware UART/JTAG mapping & `ila-boot` test:** Document PCB UART/JTAG pads on P212 and verify standalone `pm8011-boot` (`ila-boot`) on a bench card.
- [ ] **Additional PM8011 boards:** Community hardware verification of P410, P411, P711m, and P712m board profiles.
