# Verification and Stress-Testing Plan (Stage 4)

Structured test plan spanning host unit tests through multi-hour drive integrity stress runs for P212 (`103c:3241`) and P410i (`103c:3245`). For backup, flashing, and rollback procedures, see [Flashing and Recovery](flashing-and-recovery.md).

**Current status (`0.2.0`, 2026-12-29):** Level 0 (host & cross-compilation, including Option ROM Legacy + UEFI x86_64 builds and tests) passes completely on release `0.2.0`. On live P212 hardware (`103c:3241`), key Level 2 items and diskless Level 3 / Stage 5 bringup have passed across both **Bank 1 and Bank 2**: dual-bank boot of `pm8011-hba 0.2.0` under stock ILA `02.31`, autonomous Flash WCS (`PM8011WC` @ `0x300000`, CRC-32 `0x9abc28a7`), active-bank `ExpROM` window switching (`AXI 0x1840340000` on Bank 1, `AXI 0x1840740000` on Bank 2) with exact readback of the `45,056 B` combined Option ROM (`13,824 B` Legacy BIOS + `31,232 B` UEFI x86_64), DKMS `0.2.0` `initrd` autoload via `softdep hpsa pre: pm8011_hba` and `/usr/share/initramfs-tools/hooks/pm8011-hba`, `fw_dma_mask_bits = 40` (`DMA_BIT_MASK(40)` `< 1 TiB`), BDMA self-test, handshake, 4 queues (depth 256), 4 MSI-X vectors (`PCI_IRQ_AFFINITY`, `missed_irqs = 0`), `ECHO_DMA` up to 1 MiB, `LOAD_WCS`, 8-PHY bringup, `PHY_CONTROL`, `AEN` (including automatic re-arm across `controller_reset`), `emergency-switch-bank`, `controller_reset`, and dual-bank NOR CFI flashing. Real direct-attach SAS/SATA disk I/O (SAS expanders — including P812 onboard expander and ProLiant expander backplanes with P410i — are not supported yet), live OS boot from attached drives, and forced >4 GiB IOVA within the 40-bit DMA mask (`iommu.forcedac=1`) remain pending; [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) and `fio` profiles in [`tools/scripts/fio/`](../tools/scripts/fio/) are ready for Level 3.

## 1. Testing Rules

1. **Levels execute in order:** 0 → 1 → 2 → 3. Start the next level only after the previous level passes on the same board.
2. **P212 before P410i:** Never start a level on a soldered P410i until it has passed on P212 and all [Zero-Risk Backup preconditions](flashing-and-recovery.md#1-zero-risk-backup-protocol) are met.
3. **Dedicated scratch drives only:** Destructive tests (`fio` write/verify, `badblocks -w`) erase all drive contents. No production drives may be physically connected during testing.
4. **Commit-scoped results:** Any change to firmware or driver invalidates prior stress results; soak runs apply to one specific firmware + driver commit pair.
5. **Single data-integrity error = immediate fail:** Even if a retry succeeds, halt the run immediately and preserve the drive state and logs for root-cause analysis.

Status legend: **ready** (runnable now without hardware), **bench** (code ready, requires test hardware), **verified (P212)** (passed on P212), **blocked** (missing feature or harness noted inline).

Record a test log for every hardware run: date, board model, firmware/driver commits and image SHA-256, kernel version, drive model/firmware, exact command, exit code, full `dmesg`, and error counters before/after.

## 2. Level 0: Host-Side & Cross-Compilation (No Hardware)

Run from the repository root:

| ID | Scope | Command | Pass Criterion | Status |
|---|---|---|---|---|
| A1 | `pm8011-image`, `pm8011-fwtool` tests, clippy, fmt | `cargo test --manifest-path tools/rust/Cargo.toml && cargo clippy --manifest-path tools/rust/Cargo.toml --all-targets -- -D warnings && cargo fmt --manifest-path tools/rust/Cargo.toml --all --check` | Exit 0, zero warnings | ready |
| A2 | `pm8011-pac`, `pm8011-boot` (`ila-boot`), `pm8011-hba` (`MockHostBus` & `MockSasHw`) | `cargo test --manifest-path firmware/Cargo.toml` | All tests pass | ready |
| A3 | `pm8011-boot` (`ila-payload`) | `cargo test --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload` | All tests pass | ready |
| A4 | Firmware clippy (both modes) | `cargo clippy --manifest-path firmware/Cargo.toml --all-targets -- -D warnings` and with `-p pm8011-boot --features ila-payload` | Zero warnings | ready |
| A5 | Three MIPS32r2 LE builds (`ila-boot`, `ila-payload`, `pm8011-hba`) | [Flashing & Recovery §3.2–3.4](flashing-and-recovery.md#3-building-artifacts) | All build; `pm8011-boot.bin <= 65536` B; `check-elf` exits 0 | ready |
| A6 | `pm8011-proto` on host | `cargo test --manifest-path driver/protocol/Cargo.toml && cargo clippy --manifest-path driver/protocol/Cargo.toml --all-targets -- -D warnings` | All tests pass, zero warnings | ready |
| A7 | `pm8011-proto` for MIPS | Included in `pm8011-hba` build (A5) | Compiles cleanly | ready |
| A8 | C struct layout vs. Rust protocol (ASan + UBSan) | `make -C driver/linux test-abi` | Exit 0, clean sanitizers | ready |
| A9 | Linux kernel module (`WERROR=1` enables `-Werror`) | `make -C driver/linux WERROR=1 modules KDIR=/lib/modules/<ver>/build` | `pm8011_hba.ko` builds with zero warnings | ready |
| A10 | SCSI ↔ ATA translation (SATL) under ASan + UBSan | `make -C driver/linux test-satl` | Exit 0, clean sanitizers | ready |
| A11 | `pm8011-vfio` unit tests | `cargo test --manifest-path driver/vfio/Cargo.toml && cargo clippy --manifest-path driver/vfio/Cargo.toml --all-targets -- -D warnings` | All tests pass, zero warnings | ready |

Note: Integration tests that check parsing against a real stock HPE 6.64 binary image are skipped if no stock image is supplied locally; note in your A1 test log whether a stock image was included.

**Mutation spot-check:** For each mock-based test suite, deliberately inject a bug at least once (e.g., fail to toggle the CQ phase bit on wrap) and verify the test fails.

## 3. Level 1: Early Boot, UART, and DDR2

Prerequisites: two matching 8 MiB flash dumps, completed rollback drill, mapped UART pads with verified logic voltage, drives disconnected.

| ID | Test | Procedure | Pass Criterion | P212 | P410i |
|---|---|---|---|---|---|
| B1 | `ila-boot` startup | Flash via TSOP-48 programmer, power on | `Hello from Rust`, `BOOT OK - idle shell / heartbeat` | Yes | **No** |
| B2 | `ila-payload` startup | Load via JTAG | `PAYLOAD OK - idle shell / heartbeat`, `handoff magic ok`, mode and bank logged | Yes | Yes |
| B3 | POST codes | LEDs or logic analyzer on GPIO 0..7 | `01 02 03 04 05 06` (`ila-boot`), `02 04 06` (`ila-payload`); polarity documented | Yes | If routed |
| B4 | UART | `picocom -b 57600 --databits 8 --parity n --stopbits 1 /dev/ttyUSB0` | Clean `57600 8N1` output, `stuck: UART0 false, UART1 false`, UART0 echo works | Yes | Yes |
| B5 | Chip ID | `PRId`, `I$`, `D$`, `ASIC` lines | Rev C confirmed | Yes | Yes |
| B6 | Board ID | `Board`, `Subsys` lines | P212: `103c:3241`; P410i: `103c:3245` via ILA handoff (flash `boot_cfg` may report P212) | Yes | Yes |
| B7 | SEEPROM | `SEEPROM` line | `boot_cfg header, CRC-16 ok` (CRC-16/ARC) | Yes | N/A (`ila-payload` skips TWI) |
| B8 | SPD & DDR2 | `SPD`, `DDR2` lines | Parameters match DIMM label, `DDR2 : 256 MiB ready` (or installed size); 20 consecutive cold boots pass | Yes | N/A (ILA inits DDR2) |
| B9 | ZMR fallback | `ila-boot` with DIMM removed | `DDR2 : off, running from SRAM (ZMR)` → `BOOT OK` | Yes | No |
| B10 | Timers & IRQ | `HR timer`, `IRQ` lines | `ok` and `CP0 Compare: ok`; 60 `heartbeat` lines in `300 ± 1 s` | Yes | Yes |
| B11 | No HW watchdog | Leave idle for 5+ minutes capturing UART | Banner does not repeat, ≥ 60 sequential `heartbeat` counts | Yes | Yes |
| B12 | Fault paths | Test build triggering deliberate panic and exception | UART/LEDs show `e2` and `e1`; if PCIe is up, `BAR0+0xB0` = `0x009f00e2` / `0x009f00e1` | Yes | No |
| B13 | Rollback | [Flashing & Recovery §5](flashing-and-recovery.md#5-recovery-and-rollback-to-stock) | Checklist §5.4 passes completely | Yes (after B1) | Power cycle after `ila-payload` |

Note: B8 runs the controller self-test and spot reads rather than an exhaustive sweep. A full address/inverted-pattern DDR2 memory test should be added before Level 3 since disk DMA buffers pass through DDR2.

## 4. Level 2: PCIe, DMA, and Interrupts

Prerequisites: IOMMU enabled on test host; substitute your PCI BDF for `0000:01:00.0`. Single echo check:

```sh
echo 65536 | sudo tee /sys/bus/pci/devices/0000:01:00.0/echo_test
```

| ID | Test | Procedure | Pass Criterion | Status |
|---|---|---|---|---|
| C1 | Stock card protection | [Flashing & Recovery §4.4](flashing-and-recovery.md#44-stock-card-protection-test) | `probe` returns `-ENODEV`; `hpsa` continues working afterward | bench |
| C2 | Firmware BDMA self-test | UART or `pm8011-vfio drv … read-log` | `BDMA : DDR2 to DDR2 ok` | **verified (P212, `0.2.0`)** |
| C3 | Handshake | DKMS autoload of `pm8011_hba` | `self-test passed`, correct `board`, `state` = `running 0x504d0003`, `heartbeat` advancing | **verified (P212, `0.2.0`)** |
| C4 | `ECHO_DMA` standard sizes | Write `64`, `4096`, `65536`, `1048576` to `echo_test` or `pm8011-vfio drv … echo-dma` | Succeeds (driver checks CRC-32 and every byte) | **verified (P212, `0.2.0`, up to `1048576` B)** |
| C5 | Boundary lengths | `1`, `63`, `65`, `4095`, `4097`, `65535`, `65537` | Same as C4 | bench |
| C6 | Invalid lengths | `0` and `1048577` | Write fails cleanly; subsequent `64` succeeds | bench |
| C7 | Ring wraparound | 100,000 sequential `echo_test` runs (loop below) | Zero errors, no `unknown tag` or `invalid SQ head` (~390 wraps on depth-256 ring) | bench |
| C8 | Multi-queue concurrency | Parallel load across all 4 queues | Same as C7 | blocked (`echo_test` targets queue 0 only; other queues run 1 `NOP` at probe) |
| C9 | DMA buffers ≥ 4 GiB (within 40-bit mask `< 1 TiB`) | `ECHO_DMA` on host booted with `iommu.forcedac=1` | Same as C4 with `4 GiB <= IOVA < 1 TiB` (`hi32 != 0`) confirmed | partial (`CAP_DMA_64BIT` and `fw_dma_mask_bits=40` / `DMA_BIT_MASK(40)` avoiding PM8011's internal AXI/MSI windows at `0x100_0000_0000..0x1c0_0001_0000` work on P212, but Intel VT-d `DMA-FQ` allocated IOVA `< 4 GiB`; needs run with `iommu.forcedac=1`) |
| C10 | MSI-X | Default mode, inspect `/proc/interrupts` | Queue 0 counter increments by 1 per echo; `missed_irqs = 0`; no `completed without an interrupt` | **verified (P212, `0.2.0`, 4 vectors with `PCI_IRQ_AFFINITY`)** |
| C11 | Legacy INTx | Set card `msi_bus` to `0` before probe or boot with `pci=nomsi` | C3, C4, C7 pass | bench |
| C12 | MSI | Build firmware without `CAP_MSIX` | C3, C4, C7 pass | blocked (driver prefers MSI-X when advertised) |
| C13 | `DB_SOFT_RESET` stability | 1,000 `unbind`/`bind` cycles | Every probe succeeds, zero `soft reset failed` | bench |
| C14 | Timeout & recovery | Halt core 2 via JTAG during echo, resume, then `unbind`/`bind` | After 30 s: `timed out … stopping the controller`, host intact, no DMAR errors; rebind passes C3 | bench |
| C15 | Reboot resilience | 20 warm + 20 cold reboots | Card enumerates every time and passes C3 | bench |
| C16 | 12-hour DMA soak | Loop C4 + C7 for 12 hours | Zero errors, zero new PCIe AER counts | bench |

Loop for C7:

```sh
sudo sh -c 'for i in $(seq 1 100000); do echo 64 > /sys/bus/pci/devices/0000:01:00.0/echo_test || exit 1; done'
```

Inspect AER and IOMMU logs before and after every run:

```sh
cat /sys/bus/pci/devices/0000:01:00.0/aer_dev_correctable \
    /sys/bus/pci/devices/0000:01:00.0/aer_dev_nonfatal \
    /sys/bus/pci/devices/0000:01:00.0/aer_dev_fatal
sudo dmesg | grep -iE 'dmar|iommu|aer|pm8011_hba'
```

## 5. Level 3: PHY, Drives, and Data Integrity

Status: **bench** — firmware commands (`PHY_INFO`, `PHY_CONTROL`, `STP_EXEC`, `SSP_EXEC`, `SSP_TMF`, `SMP_EXEC`) and the Linux SCSI host driver (`max_lun = 256`) are implemented, and diskless PHY bringup (`LOAD_WCS`, autonomous Flash WCS `PM8011WC`, 8 PHYs, `PHY_CONTROL`, `AEN` across `controller_reset`) has passed on P212, while live drive I/O remains pending. Currently **direct-attach 8-PHY backplanes only** (SAS expanders — including the **P812** onboard expander and ProLiant expander backplanes with **P410i** — are not supported yet). Requires WCS microcode extracted from your own dump ([Flashing & Recovery §3.4](flashing-and-recovery.md#34-pm8011-hba)); see [Architecture §11.5](architecture.md#115-hardware-verification-status-and-open-items) for unverified SAS/SATA details. Close C9 (within the 40-bit DMA mask `< 1 TiB`) and a full DDR2 memory test before starting Level 3.

For automated quick and soak verification runs on a dedicated test disk, use [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) and the `fio` profiles in [`tools/scripts/fio/`](../tools/scripts/fio/) (`quick-verify.fio` and `soak-verify.fio`); see [`packaging/README.md`](../packaging/README.md#disk-verification).

### 5.1. Test Rig Requirements

- At least two SATA drives (including one NCQ-capable SSD) and two SAS drives, all blank and labeled as test media.
- Run functional tests on a debug kernel with `CONFIG_PROVE_LOCKING`, `CONFIG_DMA_API_DEBUG`, `CONFIG_KASAN`, and `CONFIG_DEBUG_KMEMLEAK` enabled (a clean `dmesg` without these options does not rule out locking bugs or DMA leaks). Repeat long soak runs on the target production kernel.
- Always address target drives via `/dev/disk/by-id/...` (never raw `/dev/sdX`, which shifts across hot-plug and reboots).

Verify the target drive's model, serial, and empty `MOUNTPOINTS` before **every** destructive command:

```sh
lsblk -o NAME,SIZE,MODEL,SERIAL,TRAN,MOUNTPOINTS /dev/disk/by-id/<test-drive>
```

### 5.2. Link Bringup and Identification

| ID | Test | Pass Criterion |
|---|---|---|
| D1 | SATA at 1.5, then 3, then 6 Gbit/s (each rate tested independently) | Link trains at target rate, 100 reconnects with zero failures, 1-hour read pass per speed |
| D2 | SAS at 1.5, 3, and 6 Gbit/s | Same as D1 |
| D3 | Every board PHY (4 int + 4 ext on P212; 8 int on P410i) | Drive detected on every PHY; physical connector-to-PHY mapping recorded |
| D4 | PHY error counters (Invalid Dword, Running Disparity, Loss of Sync, Reset Failed) | **Zero increase** after link-up across D10–D13 |
| D5 | `lsblk` | Accurate capacity, model, and sector size |
| D6 | `sudo smartctl -a /dev/sdX` | Full SMART output; SATA attribute 199 (UDMA CRC errors) does not increment |
| D7 | `sudo sg_inq /dev/sdX` | Accurate vendor, product, and revision |
| D8 | `sudo hdparm -I /dev/sdX` (SATA only) | Matches same drive attached to a native AHCI port |

Advance to a higher link speed only after zero error-counter growth at the lower speed.

### 5.3. Data Integrity Matrix

**Destructive.** Core matrix: 16 combinations × 45 minutes = 12 hours per drive:

| Parameter | Values |
|---|---|
| Pattern | `write` (sequential), `randwrite` (random) |
| Block size | `512`, `4k`, `128k`, `1m` (skip `512` on 4Kn drives, reassigning its time to `4k`) |
| Queue depth | `1`, `32` (NCQ on SATA) |

```sh
sudo fio --name=verify --filename=/dev/disk/by-id/<test-drive> \
  --direct=1 --ioengine=libaio --rw=randwrite --bs=4k --iodepth=32 \
  --verify=crc32c --verify_backlog=1024 --verify_fatal=1 \
  --time_based --runtime=45m
```

| ID | Test | Pass Criterion |
|---|---|---|
| D10 | Full 16-cell matrix above on SATA and SAS | `err= 0`, zero `verify:` error lines, zero D4/AER counter growth |
| D11 | Power-loss persistence: full-disk write with `--rw=write --bs=1m --iodepth=32 --verify=crc32c --do_verify=0`, cold power cycle, re-run with `--verify_only` | `err= 0` |
| D12 | `sudo badblocks -wsv -b 4096 /dev/disk/by-id/<test-drive>` | `0 bad blocks found (0/0/0 errors)` |
| D13 | All ports simultaneously (mixed SATA + SAS), 24 hours of D10 matrix | Same as D10; zero command timeouts |
| D14 | Cross-controller verification: write per D11 on PM8011, `--verify_only` on a reference controller (e.g., AHCI/LSI), then reverse direction | `err= 0` both ways (catches symmetric bugs like LBA shifts or byte swaps) |

### 5.4. Fault Injection

Run D10 continuously on a **second** drive during every test below; faulting one drive must never disturb its neighbor.

| ID | Fault Scenario | Pass Criterion |
|---|---|---|
| D20 | Hot-unplug under active write, replug after 30 s (×20) | In-flight commands error cleanly (no hang); drive disappears and reappears; neighbor unaffected |
| D21 | Hot-swap to a different drive | New serial number reported; no stale commands delivered to new drive |
| D22 | COMRESET (SATA) / Hard Reset (SAS) under load (`sudo sg_reset -d /dev/sdX`, ×100) | Commands retry or error cleanly; post-run `--verify_only` passes |
| D23 | Cut drive power without removing data cable | Same as D20 |
| D24 | Driver `unbind` under active I/O, followed by `bind` | No hang or use-after-free; drives return cleanly |
| D25 | Hard host reset during active writes | All `fsync`-committed data remains intact after reboot |
| D26 | Unresponsive drive command | Times out, aborts, resets link if needed; sibling drives stay healthy |

After each test, `dmesg` must contain zero `Oops`, `BUG`, `WARNING`, `KASAN`, `possible circular locking`, `DMA-API`, `hung task`, DMAR, or new AER errors. After unloading `pm8011_hba`, `kmemleak` must report zero leaks.

## 6. Production Readiness Checklist

General (any PM8011 board):

- [ ] Level 0 passes on the release commit.
- [ ] Levels 1–3 pass on P212 with the exact release firmware + driver pair.
- [ ] D10, D13, and C16 pass on the target production kernel.
- [x] Autonomous boot from flash verified (no debugger required): on P212, standalone boot of `pm8011-hba 0.2.0` under stock ILA `02.31` from both Bank 1 and Bank 2, autonomous Flash WCS (`PM8011WC`), active-bank `ExpROM` (`45,056 B` combined Legacy BIOS `13,824 B` + UEFI x86_64 `31,232 B` Option ROM), and DKMS `0.2.0` `pm8011_hba` autoload from `initrd` via `softdep hpsa pre: pm8011_hba` are confirmed.
- [ ] Live Legacy BIOS and UEFI x86_64 OS boot verified from attached SATA/SAS drives via the combined Option ROM.
- [ ] 50 consecutive cold boots with all drives enumerating cleanly and zero manual intervention.
- [x] Full rollback to stock firmware verified on P212 after running `pm8011-hba` (`flash-update-inactive` + `flash-switch-bank`, `emergency-switch-bank` + `controller_reset`, and ZMR without DDR2).
- [ ] Controller ASIC thermals and server fan-control behavior verified (some HPE servers ramp chassis fans when stock RAID telemetry is absent).
- [ ] 7-day continuous workload soak on scratch drives with zero errors.

Additional gates for a soldered P410i:

- [ ] Two verified full 8 MiB dumps of *that specific P410i* stored off-host; both flash banks inspected (NOR sector geometry confirmed `<= 64 KiB` in `0x010000..0x800000`; stock firmware updated to HPE `6.64` / `ILA 02.31` first).
- [ ] Stock HPE ILA bootblock (first 64 KiB) remains completely unmodified.
- [ ] Persistent `pm8011-hba` boot and rollback proven on P212 first, including bank selector behavior.
- [ ] Direct-attach 8-PHY backplane confirmed (no SAS expander backplane) and recovery plan verified (note: servers with soldered onboard DDR2 for P410i cannot use ZMR fallback).
- [ ] External programmer verified stable for in-circuit readback on the server board (if applicable).
- [ ] Levels 1–3 repeated directly on the P410i across all 8 PHYs and the server drive backplane.
- [ ] OS boots from media independent of the P410i.
- [ ] Existing HPE RAID volume data backed up and verified (HBA mode exposes raw disks; hardware RAID arrays will not assemble).
- [ ] Maintenance window scheduled with time budgeted for full rollback.
