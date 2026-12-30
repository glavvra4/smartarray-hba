# Recovery, Rollback & Hardware Safety

Every PM8011 card has an 8 MiB parallel NOR flash split into two 4 MiB banks (`0x000000..0x3fffff` and `0x400000..0x7fffff`) selected by a single byte at `0x400000`. As long as stock HPE ILA (first 64 KiB) is untouched and stock firmware remains in the other bank, rolling back requires no external hardware.

## Which Recovery Path Should I Use?

| Card State | Recovery Method |
| --- | --- |
| `pm8011-hba` running, `/dev/pm8011_hba0` works | [Normal bank switch](#1-normal-bank-switch-back-to-stock) |
| `pm8011-hba` running, DMA broken or driver not loaded | [Emergency BAR0 bank switch](#2-emergency-bank-switch-over-bar0) |
| Firmware hung / panicked, removable DDR2 DIMM (P212/P410) | [ZMR rollback without DDR2](#3-zero-memory-raid-zmr-rollback) |
| Stock ILA overwritten, both banks broken, or soldered DDR2 hung | [External TSOP-48 NOR programmer](#6-external-programmer-recovery-tsop-48-parallel-nor) |

Replace `0000:01:00.0` below with your controller's PCI address from `lspci -nn -d 103c:323a`.

## 1. Normal Bank Switch Back to Stock

Check which bank holds your valid stock image, then switch to it and power-cycle:

```sh
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-info
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank 1   # or 2
```

If both banks contain `pm8011-hba`, flash your saved `bank1-stock.bin` into the inactive bank instead:

```sh
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive bank1-stock.bin
```

Power off and back on to boot stock HPE firmware under `hpsa`.

## 2. Emergency Bank Switch Over BAR0

If DMA fails or `pm8011_hba.ko` cannot finish initializing, you can still inspect the firmware log and switch banks directly through PCIe BAR0 — no queues, no DMA, and no `vfio-pci`:

```sh
sudo pm8011-vfio bar0 0000:01:00.0 probe
sudo pm8011-vfio bar0 0000:01:00.0 read-log
sudo pm8011-vfio bar0 0000:01:00.0 emergency-switch-bank 1   # bank holding valid stock firmware
```

Then power-cycle the host. If you switched banks while keeping the host up and want to resume queues before rebooting, write `1` to `/sys/bus/pci/devices/0000:01:00.0/controller_reset`.

> **Limitation:** `emergency-switch-bank` requires the firmware main loop to be alive (`BAR0+0xB0` is `0x504d0001..0x504d0003` or `0x504de010..0x504de013`). If the CPU halted on an exception (`0x009f00e1`) or Rust panic (`0x009f00e2`), use ZMR rollback or an external programmer.

Quick `BAR0+0xB0` scratchpad reference (shown by `bar0 probe` and sysfs `state`):

| `BAR0+0xB0` | Meaning |
| --- | --- |
| `0x504d0001` / `0002` / `0003` | `pm8011-hba` `BOOTING` / `READY` / `RUNNING` |
| `0x504de010`..`0x504de013` | `pm8011-hba` `FAULT` (queue/DMA/reset error; recoverable via `emergency-switch-bank`) |
| `0x009f00e1` / `0x009f00e2` | CPU exception / Rust panic (check `bar0 read-log`; use ZMR or programmer) |
| `0xffff0000` | Stock HPE RAID firmware running normally |
| `0xffffffff` | Card not responding on PCIe |

## 3. Zero-Memory RAID (ZMR) Rollback

Verified on live P212 hardware. `build-hba-image` leaves HPE's stock ZMR payload slots untouched in flash. When you remove the card's DDR2 cache DIMM, stock ILA `02.31` boots into stock ZMR mode, bringing `hpsa` and `/dev/sg0` back online even if `pm8011-hba` will not boot:

1. Power off the server, unplug AC power, remove the card, and disconnect any cache battery/capacitor.
2. Pull the removable 256 MiB DDR2 cache DIMM from the card.
3. Reinstall the card with **no drives attached** and boot Linux.
4. Confirm `hpsa` binds (`sudo sg_inq /dev/sg0`) and flash your backed-up stock image:
   ```sh
   sudo pm8011-vfio bmic-flash /dev/sg0 bank1-stock.bin
   ```
5. Verify the written bank with `bmic-dump` and `cmp` ([`docs/getting-started.md`](getting-started.md#first-time-flash-from-stock-hpe-firmware)).
6. Power off, reinstall the DDR2 DIMM, power on, and run the verification checklist below.

## 4. Soldered Controllers (`P410i`, `P711m`, `P712m`)

Bricking a soldered controller affects the whole server board. Keep these rules in mind:

- **`--allow-embedded` guard:** `bmic-flash`, `flash-update-inactive`, `flash-switch-bank`, and `emergency-switch-bank` inspect the controller's PCI subsystem ID and refuse to write to embedded boards (`P410i`, `P711m`, `P712m`) unless `--allow-embedded` is passed explicitly.
- **No ZMR fallback with soldered DDR2:** ProLiant motherboards whose P410i has 256 MiB DDR2 soldered directly onto the board cannot remove the DIMM to trigger ZMR rollback. If both banks fail to boot, an external programmer is the only recovery path.
- **Never overwrite stock ILA:** Never flash `ila-boot` or modify the first 64 KiB on a soldered controller.
- **Verify board prerequisites first:** Update stock firmware to HPE `6.64` (`ILA 02.31`), archive two matching 8 MiB dumps of *that specific board* off-host, and confirm NOR erase sectors in `0x010000..0x800000` are `<= 64 KiB`.

## 5. `vfio-pci` Host Lockup Warning

**Do not bind a PM8011 card to `vfio-pci` (or pass it through to QEMU/KVM) on hosts whose PCIe Root Port cannot survive a failed Secondary Bus Reset or `D3hot` transition.** On certain Intel Xeon E5 / X99 Root Ports (e.g., `8086:6f02`), opening a PM8011 card via `vfio-pci` immediately hard-locks the entire machine until AC power is unplugged.

- **Why:** PM8011 reports `FLReset-` and `NoSoftRst+`. Linux `vfio-pci-core` falls back to Secondary Bus Reset on open/close (even if `reset_method` is cleared, close still calls `pci_reset_bus()`) and puts idle devices into `D3hot` unless `vfio-pci` was loaded with `disable_idle_d3=1` *before* binding.
- **Safe alternative:** Always use the native `pm8011_hba.ko` driver (`pm8011-vfio drv /dev/pm8011_hba0 ...`) or direct BAR0 inspection (`pm8011-vfio bar0 <bdf> ...`). Neither triggers a bus reset or `D3hot`.
- **Built-in guard:** `pm8011-vfio` refuses VFIO mode unless `disable_idle_d3=Y` is active and refuses bus-reset paths unless `--allow-bus-reset` is explicitly passed on an SBR-safe host. QEMU has no such guard.

## 6. External Programmer Recovery (TSOP-48 Parallel NOR)

If stock ILA is damaged or software recovery is impossible, restore your card's own 8 MiB `dump-a.bin` with an external programmer:

- **Chip type:** P212 uses a Macronix **`MX29LV640EBTI-70G`** — an 8 MiB, 3.3 V **parallel NOR** flash in a **TSOP-48** package (Bottom Boot `EB`, not Top Boot `ET`).
- **Incompatible tools:** **CH341A, SOIC-8 clips, and SPI `flashrom` programmers will NOT work** — this is parallel NOR, not SPI. You need a universal programmer with a 3.3 V TSOP-48 adapter supporting `MX29LV640EB`. (On P410i, visually inspect the IC marking before buying an adapter.)
- **Verify independently:** Disconnect AC power (both PSUs on redundant servers) and confirm 0 V before touching the board. Program the full `8,388,608`-byte dump (confirming `0x010000` reads `SANDMAN`, not byte-swapped `ASDNAM`), **reseat the chip**, read it back to `readback.bin`, and confirm `cmp dump-a.bin readback.bin` is silent before powering on.

## 7. Post-Rollback Verification

Boot with **no drives attached** first and verify stock firmware is healthy before reconnecting production disks:

```sh
lspci -nn -v -s 01:00.0                                     # 103c:323a + expected subsystem ID
readlink /sys/bus/pci/devices/0000:01:00.0/driver           # ends with hpsa
cat /sys/class/scsi_host/host0/firmware_revision            # matches stock (e.g., 6.64)
cat /sys/class/scsi_host/host0/lockup_detected              # ld=0 (re-check after 5 minutes)
sudo sg_inq /dev/sg0                                        # HP Smart Array model & serial
sudo dmesg | grep -iE 'hpsa|aer|dmar'                       # zero lockup/AER/DMAR errors
```

Only reconnect production drives after all checks pass; mount read-only first, and if stock BIOS prompts to recreate an array, decline and power down immediately.
