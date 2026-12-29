# Host OS Driver and Protocol Stack

Host-side components for the open-source `pm8011-hba` firmware. Both the Linux kernel driver and the VFIO/BAR0 commands safely refuse to write to controllers running stock HPE RAID firmware; the sole exception is [flashing and dumping a stock card via BMIC](#flashing-a-card-running-stock-firmware), which intentionally talks to stock firmware over `hpsa` / `/dev/sg*`.

Target platform: **PMC-Sierra PM8011 (SRC 8x6G, PCI `103c:323a`)** — covering HPE Smart Array P212, P410, P410i, P411, P711m, P712m, P812, and any other `103c:323a` board running `pm8011-hba`.

| Directory | Contents |
|---|---|
| `protocol/` | `pm8011-proto` Rust crate: registers, wire structs, board IDs, ring math, drive commands, and IEEE CRC-32; `no_std`, zero dependencies, zero `unsafe`, shared between firmware and host |
| `linux/` | Native C Linux kernel module `pm8011_hba.ko`: handshake, SQ/CQ rings, MSI-X/MSI/INTx, DMA self-test, SCSI/SATL driver for SAS/SATA disks, and `/dev/pm8011_hba<N>` control/flash char device |
| `vfio/` | `pm8011-vfio` userspace CLI: single-shot commands via BAR0 (`resource0`), `/dev/pm8011_hba<N>` (`drv`), or `vfio-pci`, plus stock BMIC flash dump/write (reuses `tools/rust/crates/pm8011-image`) |
| `reference/` | Reverse-engineering and design reference notes on Linux `hpsa` and CISS ([`hpsa-ciss-notes.md`](reference/hpsa-ciss-notes.md)) |

Protocol specification: [`docs/protocol.md`](../docs/protocol.md). Keep the specification, `protocol/`, and `linux/pm8011_proto.h` synchronized; compile-time layout assertions and matching golden byte-vector tests in both Rust and C catch any ABI drift.

## Building and Testing the Rust Crates

Inside `driver/protocol/` and `driver/vfio/`:

```sh
cargo test
cargo clippy --all-targets -- -D warnings
cargo fmt --all --check
```

## Linux Kernel Module (`pm8011_hba.ko`)

Supports Linux kernels 6.1–7.0+ (developed and verified on Linux 6.12). Inside `driver/linux/`:

```sh
make test               # run userspace ABI and SATL test suites under ASan + UBSan
make WERROR=1 modules   # build for running kernel with -Werror (or pass KDIR=/lib/modules/<ver>/build)
make clean
```

For persistent installation with DKMS, `softdep hpsa pre: pm8011_hba`, and automatic WCS inclusion in `initramfs`, see [`packaging/README.md`](../packaging/README.md).

| File | Role |
|---|---|
| `pm8011_main.c` | PCI probe/remove, handshake, rings, interrupts, reset/recovery, sysfs attributes |
| `pm8011_scsi.c` | SCSI host adapter: each active PHY maps to a SCSI target; error handler and PHY rescan |
| `pm8011_satl.c` | Kernel-independent SCSI ↔ ATA Translation Layer (tested by `make test-satl`) |
| `pm8011_cdev.c` | `/dev/pm8011_hba<N>` character device exposing flash and control `ioctl`s |
| `pm8011_uapi.h` | Userspace `ioctl` ABI structs and numbers (mirrored in `vfio/src/sys.rs`) |
| `pm8011_proto.h` | C mirror of `pm8011-proto` (verified alongside `pm8011_uapi.h` by `make test-abi`) |

### Loading on a Card Running `pm8011-hba`

Assuming the controller is at PCI address `0000:01:00.0`:

```sh
sudo modprobe -a crc32 scsi_mod sd_mod
sudo insmod driver/linux/pm8011_hba.ko
dmesg | grep pm8011_hba
```

Expected output includes `self-test passed: ... DMA echo of 4096 bytes` and `Smart Array P212 (103c:3241), ...`. During probe, the driver runs `NOP` on every queue, `IDENTIFY_CONTROLLER`, and `ECHO_DMA` (disable with module parameter `run_self_test=0`).

Sysfs attributes under `/sys/bus/pci/devices/0000:01:00.0/`:

| Attribute | Description |
|---|---|
| `board` | Board model and `subsys_vendor:subsys_device` (e.g., `P410i 103c:3245`) |
| `fw_version`, `asic_rev` | Firmware version and PM8011 silicon revision |
| `state` | Firmware state and raw `SCRATCHPAD` value |
| `heartbeat` | Firmware liveness counter |
| `echo_test` | Write transfer length in bytes (`echo 65536 > echo_test`) to run `ECHO_DMA` |
| `phy_info` | Link state, speed, protocol, and error counters for all 8 PHYs |
| `rescan_phys` | Write `1` to remove vanished drives and add newly attached drives |
| `fw_log`, `fw_log_flags` | Firmware GSM log ring output and flags (`1` = panic, `2` = CPU exception, `4` = wrapped) |
| `last_error` | Last error code from `CfgTable` |
| `capabilities` | Advertised firmware capability bitmask |
| `fw_dma_mask_bits` | Active DMA address width: `40` (`DMA_BIT_MASK(40)`, `< 1 TiB` to avoid PM8011's internal AXI/MSI windows at `0x100_0000_0000..0x1c0_0001_0000`) or `32` |
| `missed_irqs` | Count of completions found by timeout polling rather than an interrupt (expected `0`) |
| `aen_events` | Count of completed `OP_ASYNC_EVENT` PHY notifications (protocol v1.2 `CAP_AEN`) |
| `controller_reset` | Write `1` to run a controlled `DB_SOFT_RESET`, re-initialize queues, and automatically re-arm `AEN` (`OP_ASYNC_EVENT`) (e.g., to resume queues after `emergency-switch-bank`) |

If firmware halts, the driver dumps the tail of `fw_log` into `dmesg` prefixed with `fw: `. Per-queue interrupts appear in `/proc/interrupts` as `pm8011_hba<N>-q<queue>`.

On a stock HPE card, the driver logs `stock or non-PM8011-HBA firmware detected, refusing probe` and returns `-ENODEV` without modifying any device registers. Because both firmwares share PCI ID `103c:323a`, configure `softdep hpsa pre: pm8011_hba` (installed automatically by the DKMS package; see [`packaging/README.md`](../packaging/README.md)) rather than `blacklist hpsa` so `pm8011_hba` claims HBA-flashed cards first while any co-installed stock Smart Array cards still bind cleanly to `hpsa`.

### Disk Access (SAS and SATA)

Drives appear when firmware advertises `CAP_SAS_STP` or `CAP_SAS_SSP`. The SCSI host registers with `max_lun = 256` LUNs per target. If the running image includes an autonomous Flash WCS package (`PM8011WC` @ `0x300000` via `--with-wcs`), `pm8011-hba` loads WCS directly from NOR flash before OS boot and the driver skips `LOAD_WCS`. Otherwise, the driver automatically loads WCS microcode on probe from `/lib/firmware/pm8011/wcs_rev2.bin` (ASIC rev C, e.g., P212) or `wcs_rev1.bin` (ASIC rev B), exact size 2048 bytes, then scans for links coming up over the next 15 seconds. Extract the WCS file from your own card's stock dump ([Flashing & Recovery §3.4](../docs/flashing-and-recovery.md#34-pm8011-hba)). Without either Flash WCS or the firmware file, the controller still operates without disk support.

Read-only disk smoke checks:

```sh
cat /sys/bus/pci/devices/0000:01:00.0/phy_info
lsblk -S
sudo smartctl -a /dev/sdX
sudo dd if=/dev/sdX of=/dev/null bs=1M count=1024 iflag=direct
```

### Flash Access via `/dev/pm8011_hba<N>`

**Recommended way to inspect, read, and update flash on a card running `pm8011-hba`:** works natively through `pm8011_hba.ko` without `vfio-pci` (avoiding bus resets and `D3hot`). Device permissions are `0600` (`CAP_SYS_ADMIN` required). From `driver/vfio/`:

```sh
sudo target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-info
sudo target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-read 0 0x800000 flash.bin
sudo target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive bank1.bin [--allow-embedded]
sudo target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank 1 [--allow-embedded]
```

All commands listed under [VFIO mode](#binding-to-vfio-pci) are supported via `drv` (without needing `--allow-bus-reset`): `probe`, `read-log`, `identify`, `echo-dma`, `phy-info`, `phy-reset`, `sat-identify`, `scsi-inquiry`, `load-wcs`, `emergency-switch-bank`, and `flash-*`.

- Flash commands require `CAP_FLASH_OPS` and working DMA (verified on live P212 hardware for both banks and bank switching).
- On embedded controllers (`P410i`, `P711m`, `P712m`), `flash-update-inactive` and `flash-switch-bank` check the controller's PCI subsystem ID via sysfs and refuse to write unless `--allow-embedded` is explicitly passed.
- Even if full controller init fails, the driver still creates `/dev/pm8011_hba<N>` so `probe`, `read-log`, and `emergency-switch-bank` remain accessible (other commands return `ENODEV`).
- `load-wcs` and `emergency-switch-bank` are refused while SCSI disks are attached.
- Only `ioctl`s defined in `pm8011_uapi.h` are accepted; disk I/O pauses while a flash sector erase/write runs.

### Current Driver Limitations

- With protocol v1.2 (`CAP_AEN`), firmware delivers `OP_ASYNC_EVENT` notifications on PHY changes (triggering rescan automatically, including automatic `AEN` re-arm after `controller_reset` — verified on live P212); on pre-1.2 firmware (or manually), write `1` to `rescan_phys` after swapping a drive.
- **Direct-attach 8-PHY only (no SAS expanders yet):** Drives behind SAS expanders — including the **P812** onboard expander and ProLiant expander backplanes paired with **P410i** — are not supported yet.
- SATA drives must support LBA48 and DMA (legacy drives are skipped with a `dmesg` notice).
- Hung drive commands escalate through SCSI EH (abort → PHY reset → controller reset); if controller reset fails, recover with `sg_reset -H /dev/sdX`, `echo 1 > controller_reset`, or PCI `unbind`/`bind`.
- System suspend/resume is not supported (rebind the driver after resume).

## Direct BAR0 Diagnostics (`bar0` Mode — No `vfio-pci`)

**Always start troubleshooting here.** `bar0` mode maps `/sys/bus/pci/devices/<bdf>/resource0` directly without `vfio-pci`, triggering neither a bus reset nor `D3hot`. DMA is unavailable in this mode. From `driver/vfio/`:

```sh
cargo build --release
sudo target/release/pm8011-vfio bar0 0000:01:00.0 probe
sudo target/release/pm8011-vfio bar0 0000:01:00.0 read-log
sudo target/release/pm8011-vfio bar0 0000:01:00.0 emergency-switch-bank 1
```

`probe` and `read-log` map BAR0 strictly read-only. If the tool reports that BAR0 memory decoding is disabled in PCI Command, the tool intentionally refuses to touch PCI config space.

## Userspace VFIO Test Harness (`pm8011-vfio`)

Allows running DMA commands from userspace on Linux `x86_64` with IOMMU isolation.

### Critical Warning: Secondary Bus Reset and `D3hot` Lockups

**On certain Intel Xeon E5 / X99 PCIe Root Ports (e.g., `8086:6f02`), opening a PM8011 card through `vfio-pci` immediately hard-locks the host until AC power is removed** ([Flashing & Recovery §4.2](../docs/flashing-and-recovery.md#42-device-access-bar0-and-vfio-pci-warnings)). Because PM8011 reports `FLReset-` and `NoSoftRst+`, Linux 6.12 `vfio-pci-core.ko`:

- issues a Secondary Bus Reset on open and close when `reset_method` includes `bus`;
- **still** calls `pci_reset_bus()` inside `vfio_pci_core_disable()` on close even if `reset_method` is cleared;
- places the idle device into `D3hot` immediately upon binding unless `vfio-pci` was loaded with `disable_idle_d3=1`.

`pm8011-vfio` enforces two safety checks before opening `/dev/vfio`:

| Condition | Remediation |
|---|---|
| `disable_idle_d3` is not `Y` or `1` | Unbind the card and reload `vfio-pci`: `modprobe -r vfio-pci && modprobe vfio-pci disable_idle_d3=1` (cannot be bypassed) |
| `reset_method` is empty or contains `bus` | Prefer `bar0` mode (no DMA) or `pm8011_hba.ko` / `drv` mode (with DMA). Pass `--allow-bus-reset` **only** on hosts confirmed to survive Secondary Bus Reset |

Set `disable_idle_d3=1` **before** binding the card. Note that QEMU and generic VFIO tools do not perform these checks.

### Binding to `vfio-pci`

Unmount any volumes on the controller first, then bind its IOMMU group (as root, on an SBR-safe host):

```sh
modprobe vfio-pci disable_idle_d3=1
cat /sys/module/vfio_pci/parameters/disable_idle_d3                    # must be Y
echo vfio-pci > /sys/bus/pci/devices/0000:01:00.0/driver_override
echo 0000:01:00.0 > /sys/bus/pci/devices/0000:01:00.0/driver/unbind    # if currently bound
echo 0000:01:00.0 > /sys/bus/pci/drivers_probe
readlink /sys/bus/pci/devices/0000:01:00.0/iommu_group                 # trailing number = group ID
```

Example command (IOMMU group `17`, from `driver/vfio/`):

```sh
cargo build --release
sudo target/release/pm8011-vfio 17 0000:01:00.0 identify --allow-bus-reset
```

| Command | Action |
|---|---|
| `probe` | Read-only BAR0 check: firmware signature, board ID, capabilities, state |
| `identify` | `IDENTIFY_CONTROLLER` |
| `echo-dma [bytes]` | `ECHO_DMA`: verifies CRC-32 and every byte (default 4096 B) |
| `phy-info` | Link state, speed, attached device, and error counters for all 8 PHYs |
| `phy-reset <phy>` | `HARD_RESET` on the given PHY |
| `sat-identify <phy>` | SATA `IDENTIFY DEVICE` |
| `scsi-inquiry <phy>` | SAS `INQUIRY` |
| `read-log` | Read-only BAR0 dump of firmware GSM log ring (works after panic/exception) |
| `load-wcs <file>` | `LOAD_WCS`: upload 2048 B WCS microcode and print CRC-32 + updated capabilities |
| `flash-info` | JEDEC flash ID, booted/active bank, bank validity |
| `flash-read <offset> <len> <file>` | Read NOR flash range into a new file |
| `flash-switch-bank <1\|2>` | Switch next-boot bank and verify selector |
| `flash-update-inactive <image>` | Validate 4 MiB image & ILA block, flash inactive bank, and switch selector |
| `emergency-switch-bank <1\|2>` | Switch bank via BAR0 registers only (no queues/DMA; works in `FAULT`) |

Firmware enforces write protection on the ILA bootblock, bank selector sector, and active running bank. All flash commands also work through [`pm8011-vfio drv /dev/pm8011_hba0 ...`](#flash-access-via-devpm8011_hban). Exit codes: `0` success, `1` device/I/O error, `2` CLI error.

All commands except `probe`, `read-log`, and `emergency-switch-bank` configure a single polled queue and tear it down on exit. Stock cards (`CISS` signature) are detected and never written to — however, passing `--allow-bus-reset` still triggers a bus reset on device open, so never open a card with active mounted disks.

## Flashing a Card Running Stock Firmware

Stock HPE firmware supports full flash read and inactive-bank writes via BMIC over SCSI generic (`/dev/sg*`). Keep the card bound to `hpsa` (do **not** bind to `vfio-pci`):

| Command | Action |
|---|---|
| `bmic-dump <sg-dev> <dump>` | Read-only dump of full 8 MiB flash to a new file; prints SHA-256, selector, and bank status |
| `bmic-flash <sg-dev> <image> [--allow-ila-change] [--allow-embedded]` | Validate 4 MiB image and ILA match, flash inactive bank, and switch active bank for next boot |

Before writing anything, `bmic-flash` validates all image checksums, checks the controller's PCI subsystem ID, detects the active bank, and verifies the ILA bootblock matches flash byte-for-byte:

- Embedded controllers (such as soldered **P410i**) are refused by default unless `--allow-embedded` is explicitly passed. Do not pass `--allow-embedded` until a full verified backup of that specific board exists and recovery has been proven on P212.
- Any ILA bootblock difference is refused unless `--allow-ila-change` is explicitly passed — do not use that flag without an external TSOP-48 programmer.

Once the card boots `pm8011-hba`, stock BMIC is no longer active; subsequent flash updates or rollbacks use `pm8011-vfio drv /dev/pm8011_hba0 flash-*`, `bar0 ... emergency-switch-bank` (with optional `controller_reset` recovery), or ZMR recovery — all verified on live P212 hardware. See [`docs/flashing-and-recovery.md`](../docs/flashing-and-recovery.md) §1 and §4.1 for full procedures.
