# Testing & Verification

This project separates fast automated host tests (no hardware required) from staged hardware verification on **Smart Array P212** (`103c:3241`), **embedded P410i** (`103c:3245`), and later **P812** and other PM8011 boards.

## 1. Automated Host Tests

Run all host unit tests and lints from the repository root:

```sh
make test    # Rust unit tests (all workspaces) + C ASan/UBSan tests (driver + Legacy ROM)
make lint    # rustfmt --check + clippy --all-targets -- -D warnings
```

What `make test` covers:
- **Rust workspaces:** `pm8011-image`, `pm8011-fwtool`, `pm8011-proto`, `pm8011-vfio`, `pm8011-pac`, `pm8011-boot` (both `ila-boot` and `ila-payload`), `pm8011-hba` (protocol engine, SAS/expander state machine, and NOR CFI on mocks), and `option-rom/uefi`.
- **C tests under AddressSanitizer + UndefinedBehaviorSanitizer:** `driver/linux` ABI parity (`test-abi`), stock-card probe safety (`test-probe`), SCSI↔ATA translation (`test-satl`), and `option-rom/legacy` unit tests.
- **Optional stock-image integration tests:** Pass `PM8011_STOCK_FW=/path/to/bank1-stock.bin` when running `cargo test --manifest-path tools/rust/Cargo.toml` to test parsing and repacking against a real HPE `6.64` image.

## 2. Hardware Testing Rules

1. **P212 before P410i:** Never run a new stage on a soldered P410i until it passes on a removable P212 and all backup/recovery rules in [`docs/recovery.md`](recovery.md) are satisfied.
2. **Scratch drives only:** Destructive disk verification erases everything on the target drive. Physically disconnect production disks and always address test drives by `/dev/disk/by-id/...`.
3. **One integrity error = immediate fail:** Even if a retry succeeds, stop the run and preserve `dmesg`, `fw_log`, and drive state.
4. **Commit-scoped results:** Record `git rev-parse HEAD`, flashed image SHA-256, kernel version, and drive models with every soak test.

## 3. Hardware Verification Levels (`v0.3.2` Status)

| Level | Scope | Current Status (`v0.3.2`) |
| --- | --- | --- |
| **0 — Host & Build** | All Rust/C unit tests, clippy/fmt, MIPS32r2 firmware builds, Legacy+UEFI Option ROM builds, `WERROR=1` kernel module build | **Pass** |
| **1 — Early Boot & UART** | `ila-boot` / `ila-payload` UART (`57600 8N1`), GPIO POST codes, TWI/SPD/DDR2 bring-up | **Pending** (P212 UART/JTAG pads unpopulated; `pm8011-hba` boots directly via stock ILA `02.31` with BAR0 log ring) |
| **2 — PCIe, DMA, MSI-X & Flash** | Stock-card protection (`-ENODEV`), BDMA self-test, 4 queues (depth 256), 4x MSI-X (`PCI_IRQ_AFFINITY`), live >4 GiB 40-bit DMA, `ECHO_DMA` up to 1 MiB, `AEN` across `controller_reset`, dual-bank NOR CFI flash + 256 KiB slot swap + `emergency-switch-bank`, ZMR rollback | **Verified on P212 (Bank 1 & 2) and embedded P410i (Bank 2, 256 KiB slot swap, live >4 GiB DMA on Linux 7.0)**; remaining: 12h DMA soak, `Cold` PCIe/GSM, 639 KiB slot & `1.375 MiB` unpack buffer live boot |
| **3 — SAS/SATA, Expanders, 6G DFE & Disk Integrity** | Autonomous Flash WCS & `LOAD_WCS`, 6 Gbit/s DFE adaptation (`CAP_DFE`), staggered SAS `NOTIFY (ENABLE SPINUP)`, wide-port & SAS expander discovery, `PHY_CONTROL`, `TARGET_LIST`/`TARGET_RESET`, S.M.A.R.T., TRIM/UNMAP, `fio --verify=crc32c`, `badblocks -w`, hot-plug & reset fault injection | **Live operational on P212 (DL180 G6 12-LFF 3G expander: `x4` wide port, SAS + SATA NCQ `qd 32` + SES, `smartctl -H` `CK_COND` & `ABRT` pass-through, `badblocks -w`, concurrent SATA/SAS `TARGET_RESET` isolation & 3-drive RW/verify stress, 0 errors) and P410i (DL360 G6: 4× direct-attach 6.0 Gbit/s SAS with live DFE & staggered spin-up, 0 errors, ZFS)**; multi-hour `verify-disk.sh` soak and 6G SATA/expander DFE pending |
| **4 — Pre-OS Boot & Production Soak** | Active-bank `ExpROM`, Legacy BIOS (DDIM shrink + PIT Ch0 + EDD 3.0) + UEFI x64 OS boot from attached drives, 50 cold reboots, multi-day soak, P812 bring-up & server fan telemetry | **Legacy BIOS end-to-end Proxmox VE boot verified live on both P212 (DL180 G6 12-LFF expander) and embedded P410i (DL360 G6 4× 6G direct SAS)**; UEFI x64 boot, live `AH=00h`/`0Dh` recovery, multi-day soak, and P812 bring-up pending |

## 4. Automated Disk Integrity Testing (`verify-disk.sh`)

Use [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) on a dedicated scratch drive attached to a `pm8011_hba` controller (**destroys all data on the target disk**; refuses mounted partitions, `/boot`, swap, or active ZFS pools):

```sh
# Quick smoke verification (identify, SMART, read/write crc32c via tools/scripts/fio/quick-verify.fio)
sudo tools/scripts/verify-disk.sh \
    --device /dev/disk/by-id/<scratch-disk> \
    --pci 0000:01:00.0 \
    --mode quick \
    --i-understand-this-destroys-data

# Extended soak verification (uses tools/scripts/fio/soak-verify.fio)
sudo RUNTIME=3600 tools/scripts/verify-disk.sh \
    --device /dev/disk/by-id/<scratch-disk> \
    --mode soak \
    --i-understand-this-destroys-data
```

Logs are saved to `dist/verify-disk/` (exit codes: `0` PASS, `1` FAIL, `2` pre-flight refusal before writing).

For deep driver validation before calling a release production-ready:
- **Debug kernel pass:** Run functional and hot-plug/reset fault tests (`sg_reset -d`, hot-unplug while writing, `unbind`/`bind`) with `CONFIG_PROVE_LOCKING`, `CONFIG_DMA_API_DEBUG`, `CONFIG_KASAN`, and `CONFIG_DEBUG_KMEMLEAK` enabled, confirming zero kernel warnings, leaks, AER errors, or PHY error-counter growth.
- **Cross-controller check:** Write a verifiable `fio --verify=crc32c --do_verify=0` pattern on PM8011, then run `--verify_only` on an independent AHCI or LSI controller (and vice versa) to rule out symmetric LBA or byte-order bugs.
- **Power-loss persistence:** Write with `--verify=crc32c --do_verify=0`, cold power-cycle, then run `--verify_only`.
