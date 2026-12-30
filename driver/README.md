# Linux Driver & Host CLI (`pm8011_hba.ko`, `pm8011-vfio`)

Host-side components for all **PMC-Sierra PM8011** controllers (`103c:323a`) running `pm8011-hba`.

| Directory | Contents |
| --- | --- |
| `protocol/` | `pm8011-proto` Rust crate (`no_std`, zero deps, zero `unsafe`) shared between firmware and host |
| `linux/` | Native Linux kernel module `pm8011_hba.ko` (**GPL-2.0-only**): SCSI host, SATL, `/dev/pm8011_hba<N>`, and ASan/UBSan C tests |
| `vfio/` | `pm8011-vfio` CLI: `/dev/pm8011_hba<N>` (`drv`), direct BAR0 (`bar0`), stock BMIC (`bmic-*`), and VFIO mode |
| `reference/` | Reference notes on Linux `hpsa` and CISS ([`hpsa-ciss-notes.md`](reference/hpsa-ciss-notes.md)) |

Wire protocol specification: [`docs/protocol.md`](../docs/protocol.md). For flashing and rollback workflows, see [`docs/getting-started.md`](../docs/getting-started.md) and [`docs/recovery.md`](../docs/recovery.md).

## Linux Kernel Module (`pm8011_hba.ko`)

Supports Linux kernels **6.1–7.0+** (verified on Linux `6.12` and Proxmox VE `7.0.14-30-pve`). For persistent DKMS installation with `softdep hpsa pre: pm8011_hba` and `initramfs` WCS bundling, see [`packaging/README.md`](../packaging/README.md).

### Key Features
- **Stock-card safety:** Reads `BAR0+0xB0` and `CfgTable.signature` read-only on probe; cards running stock HPE firmware return `-ENODEV` untouched so `hpsa` binds to them normally.
- **SCSI host & expander support:** Registers `max_id = 248` targets (handles `8..255` for direct and SAS expander-attached drives under protocol `v1.3`) and `max_lun = 256` LUNs per target, with targeted `OP_TARGET_RESET` error handling and automatic `AEN` rescanning on PHY/expander events.
- **Full SATL (SATA translation):** `READ`/`WRITE` 6/10/12/16, NCQ FPDMA + non-NCQ draining, `UNMAP`/TRIM via ATA DSM, `VERIFY`, VPD `0xb0`/`0xb1`/`0xb2` SSD/discard reporting, WCE mode sense/select, and `ATA PASS-THROUGH` 12/16 for `smartctl`.
- **WCS microcode loading:** If the card booted an image built with `--with-wcs` (autonomous Flash WCS), `pm8011_hba.ko` skips `LOAD_WCS`. Otherwise it loads `/lib/firmware/pm8011/wcs_rev2.bin` (rev C, e.g., P212) or `wcs_rev1.bin` (rev B) automatically on probe.
- **Control char device (`/dev/pm8011_hba<N>`, mode `0600`):** Exposes UAPI v2 `ioctl`s for diagnostics, PHY/target control, and in-OS NOR flashing (created even if full init fails so `read-log` and `emergency-switch-bank` stay available).

### Module Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `run_self_test` | `1` (`bool`) | Run `NOP`, `IDENTIFY_CONTROLLER`, and 4 KiB `ECHO_DMA` on probe |
| `queue_depth` | `256` (`uint`) | Submission/completion ring depth |
| `max_queues` | `4` (`uint`) | Maximum I/O queue pairs (up to 4 MSI-X vectors with `PCI_IRQ_AFFINITY`) |

### Sysfs Attributes (`/sys/bus/pci/devices/<bdf>/`)

| Attribute | Description |
| --- | --- |
| `board`, `fw_version`, `asic_rev` | Board model + subsystem ID, firmware version, PM8011 silicon rev |
| `state`, `heartbeat`, `last_error`, `capabilities` | Live firmware state (`BAR0+0xB0`), liveness counter, error code, capability mask |
| `fw_dma_mask_bits`, `missed_irqs`, `aen_events` | Active DMA mask (`40` = `< 1 TiB` or `32`), polled completions (expect `0`), AEN count |
| `phy_info`, `target_info` | All 8 PHYs (link speed, wide port, 6G DFE state/CTLE/PI/taps, error counters) and up to 248 active direct/expander targets |
| `fw_log`, `fw_log_flags` | Firmware GSM log ring output and flags (`1` panic, `2` exception, `4` wrapped) |
| `echo_test` | Write transfer size in bytes (e.g., `echo 65536 > echo_test`) to run CRC-checked `ECHO_DMA` |
| `rescan_phys` | Write `1` to rescan drives and clear per-target probe retry counters |
| `controller_reset` | Write `1` to trigger `DB_SOFT_RESET`, re-init queues, and re-arm `AEN` |

### Limitations
- SATA drives must support LBA48 and DMA.
- System suspend/resume is not supported (rebind the driver after resume).
- `load-wcs` and `emergency-switch-bank` over `/dev/pm8011_hba<N>` are refused while SCSI disks are attached.

## `pm8011-vfio` CLI Cheat Sheet

Four transport modes are supported:

```sh
# 1. Native kernel driver (recommended once pm8011-hba is running — no vfio-pci)
sudo pm8011-vfio drv /dev/pm8011_hba0 <command>

# 2. Direct BAR0 (no driver, no DMA, safe for fault inspection & emergency bank switch)
sudo pm8011-vfio bar0 0000:01:00.0 <probe|read-log|emergency-switch-bank>

# 3. Stock HPE firmware over hpsa /dev/sg* (backup & first-time flash)
sudo pm8011-vfio bmic-dump  /dev/sg0 dump.bin
sudo pm8011-vfio bmic-flash /dev/sg0 image-4mib.bin [--allow-embedded]

# 4. Raw VFIO (only on hosts verified safe for Secondary Bus Reset)
sudo pm8011-vfio <iommu-group> 0000:01:00.0 <command> --allow-bus-reset
```

> **Warning (`vfio-pci`):** Opening a PM8011 card through `vfio-pci` can hard-lock certain Intel Xeon E5 / X99 Root Ports until AC power is unplugged. Always prefer `drv` or `bar0` mode; see [`docs/recovery.md`](../docs/recovery.md#5-vfio-pci-host-lockup-warning) for details and `disable_idle_d3=1` guards.

| Command | Mode(s) | Action |
| --- | --- | --- |
| `probe`, `read-log` | `drv`, `bar0`, VFIO | Read-only BAR0 status/capabilities and GSM firmware log ring |
| `identify`, `echo-dma [bytes]` | `drv`, VFIO | `IDENTIFY_CONTROLLER` and byte-for-byte `ECHO_DMA` test |
| `phy-info`, `phy-reset <phy>` | `drv`, VFIO | Inspect 8 PHYs or issue `HARD_RESET` on PHY `0..7` |
| `target-list`, `target-reset <handle> <link\|hard>` | `drv`, VFIO | List direct/expander targets or reset ITCT handle `8..255` |
| `sat-identify <phy\|handle>`, `scsi-inquiry <phy\|handle>` | `drv`, VFIO | Direct SATA `IDENTIFY` or SAS `INQUIRY` on PHY `0..7` or handle `8..255` |
| `load-wcs <file>` | `drv`, VFIO | Upload 2048 B WCS microcode and activate SAS/SATA |
| `flash-info`, `flash-read <off> <len> <file>` | `drv`, VFIO | Query JEDEC/bank state or dump NOR flash range |
| `flash-update-inactive <image> [--allow-embedded]` | `drv`, VFIO | Validate, write inactive bank, verify, and switch selector |
| `flash-switch-bank <1\|2> [--allow-embedded]` | `drv`, VFIO | Switch next-boot flash bank |
| `emergency-switch-bank <1\|2> [--allow-embedded]` | `drv`, `bar0`, VFIO | Switch bank via BAR0 registers only (no DMA required) |

All flash write/switch commands refuse soldered boards (`P410i`, `P711m`, `P712m`) unless `--allow-embedded` is passed.
