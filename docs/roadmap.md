# Roadmap

Goal: turn HPE Smart Array G6/G7 controllers on **PMC-Sierra PM8011** (`103c:323a`) into reliable open-source IT-mode SAS/SATA HBAs with pre-OS boot support.

## Done (`v0.3.0`)

- [x] **Reverse engineering & image tooling:** Documented HPE `6.64` dual-bank flash layout, MIPS/UART/DDR2, PCIe/BDMA, and SAS/PHY register maps (`re/`); built `pm8011-image` and `pm8011-fwtool` (`inspect`, `verify`, `extract-wcs`, `build-option-rom`, `build-hba-image --with-wcs --option-rom --pci-class sas`).
- [x] **Bare-metal Rust bootloader & HBA firmware (`pm8011-boot`, `pm8011-hba`):** Multi-board profiles, dual-bank boot from both Bank 1 and Bank 2 under stock ILA `02.31`, PCIe/BDMA/GSM engine, 4 queues (depth 256), 4x MSI-X, 40-bit DMA mask (`< 1 TiB`), BAR0 log ring, `AEN` with automatic re-arm across `controller_reset`, universal NOR CFI flashing (AMD + Intel command sets), `emergency-switch-bank`, and ZMR rollback — verified live on P212.
- [x] **Wide ports & SAS expander discovery (protocol `v1.3`):** `x4` wide port aggregation, `IOST` via cached `kseg0`, inline + indirect DDR `SMP_EXEC`, asynchronous BFS `ExpanderDiscovery` (up to 248 targets via `OP_TARGET_LIST` / `OP_TARGET_RESET`), and `EVENT_BROADCAST` — live-verified on an HP ProLiant DL180 G6 12-LFF 3G SAS expander backplane (2 SATA + 3 SAS drives discovered and sized cleanly, virtual SES filtered out).
- [x] **Linux DKMS driver & CLI (`pm8011_hba.ko`, `pm8011-vfio`):** Native SCSI host (`max_id = 248`, `max_lun = 256`), full SATL (NCQ, TRIM/UNMAP, S.M.A.R.T. passthrough), `/dev/pm8011_hba<N>` UAPI v2, `--allow-embedded` flash guards, `softdep hpsa` coexistence, `initramfs` WCS hook, and Debian/Ubuntu/Proxmox DKMS packaging.
- [x] **Combined Legacy BIOS + UEFI x64 Option ROM (`48,128 B`):** Autonomous Flash WCS (`PM8011WC`), active-bank `ExpROM` window switching, PCI class `01:07:00`, Legacy BIOS (`16,384 B`, up to 24 drives, `[BOOT]` MBR sorting, EBDA relocation safety, BAR4 I/O hot path — **live-verified booting Proxmox VE end-to-end from SAS drives behind a DL180 G6 12-LFF expander**), and zero-dependency Rust UEFI x64 driver (`31,744 B`, up to 64 drives, clean `ExitBootServices` handoff).

## In Progress

- [ ] **Sustained disk I/O & data-integrity soak testing:** Multi-hour `verify-disk.sh` / `fio --verify=crc32c`, `badblocks -w`, cross-controller verification, NCQ error recovery, and hot-plug / reset fault injection on both direct-attach and expander backplanes (SATA + SAS).
- [ ] **UEFI x64 Pre-OS boot verification:** End-to-end OS boot verification under UEFI x86_64 from attached SAS and SATA drives (Legacy BIOS Proxmox VE boot is already verified live on DL180 G6).
- [ ] **Forced >4 GiB DMA verification:** Exercise `4 GiB <= IOVA < 1 TiB` under `iommu.forcedac=1` and verify legacy INTx fallback.
- [ ] **Live P410i and P812 bring-up:** Dedicated 8 MiB backups, soldered-board verification (including Intel CFI NOR if present), P812 onboard SAS expander testing, and ProLiant server thermal/fan telemetry checks.

## Planned

- [ ] **6 Gbit/s SAS/SATA DFE receiver adaptation:** Implement hardware DFE adaptation (events 9 and 30) so 6 Gbit/s links train reliably without manual `PHY_CONTROL` overrides.
- [ ] **Cascaded / multi-expander soak testing:** Stress-test deep expander topologies and targeted `OP_TARGET_RESET` under concurrent I/O.
- [ ] **Hardware UART/JTAG mapping & `ila-boot` test:** Document PCB UART/JTAG pads on P212 and verify standalone `pm8011-boot` (`ila-boot`) on a bench card.
- [ ] **Additional PM8011 boards:** Community hardware verification of P410, P411, P711m, and P712m board profiles.
