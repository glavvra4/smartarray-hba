# Building from Source & Releases

Every Rust crate in this repository builds with **zero `crates.io` dependencies** (only `core` / `std`). Run all commands from the repository root.

## Prerequisites

- **Rust toolchain:** Pinned in `rust-toolchain.toml` (`1.100.1`) with `rust-src`, `clippy`, and `rustfmt` (installed automatically by `rustup`).
- **MIPS bare-metal firmware (`make firmware`):**
  ```sh
  sudo apt install binutils-mipsel-linux-gnu
  ```
- **Linux kernel driver & C tests (`make driver`, `make test`):**
  ```sh
  sudo apt install build-essential linux-headers-$(uname -r)
  ```
- **PCI Option ROM (`make option-rom`):** `gcc` with 16-bit (`-m16`) support, `python3`, and the Rust UEFI target:
  ```sh
  rustup target add --toolchain 1.100.1 x86_64-unknown-uefi
  ```
- **DKMS & static release bundles (`make dkms`, `make release`):** `dpkg-deb`, `tar`, `gzip`, and optionally the `musl` target for static Linux CLI binaries:
  ```sh
  rustup target add --toolchain 1.100.1 x86_64-unknown-linux-musl
  ```

## `make` Targets

| Command | Output / Effect |
| --- | --- |
| `make tools` | Builds host CLIs: `tools/rust/target/release/pm8011-fwtool` and `driver/vfio/target/release/pm8011-vfio` |
| `make firmware` | Builds all three MIPS32r2 binaries into `firmware/out/` (`pm8011-hba`, `pm8011-boot`, `pm8011-payload`) |
| `make firmware-hba` | Builds `firmware/out/pm8011-hba.elf` (debug) and `pm8011-hba.stripped.elf` (for `build-hba-image`) |
| `make option-rom` | Builds Legacy BIOS + UEFI x64 drivers and combined `dist/pm8011-option-rom.bin` (`52,736 B`) |
| `make driver` | Compiles `driver/linux/pm8011_hba.ko` (pass `WERROR=1` for `-Werror`) |
| `make dkms` | Builds `dist/pm8011-hba-dkms_<ver>_all.deb` and `.tar.gz` |
| `make release VERSION=0.3.2` | Builds a full release bundle + `SHA256SUMS` in `dist/release-0.3.2/` |
| `make test` | Runs all host unit tests (Rust workspaces + C ASan/UBSan tests for driver and Legacy ROM) |
| `make lint` | Runs `rustfmt --check` and `clippy --all-targets -- -D warnings` across all Rust workspaces |
| `make fmt` / `make clean` | Formats all Rust code / removes build artifacts |

> **Tip:** Always keep the unstripped `firmware/out/pm8011-hba.elf` alongside any image you flash so you can symbolize `EPC` addresses if an exception ever occurs.

## Optional Stock-Image Integration Tests

If you have a local copy of a stock HPE `6.64` 4 MiB bank image, pass `PM8011_STOCK_FW` to run the stock-parsing and repack integration tests:

```sh
PM8011_STOCK_FW=/path/to/bank1-stock.bin cargo test --manifest-path tools/rust/Cargo.toml
```

Without `PM8011_STOCK_FW`, those tests skip cleanly and all synthetic unit tests still run.

## Pre-built Releases & Redistribution Policy

Pre-built open-source artifacts are published on [GitHub Releases](https://github.com/glavvra4/smartarray-hba/releases) with a `SHA256SUMS` manifest:

- **Firmware ELFs:** `pm8011-hba-<ver>.stripped.elf`, `pm8011-hba-<ver>.elf`, `pm8011-boot-<ver>.bin`, `pm8011-payload-<ver>.elf`
- **PCI Option ROMs:** `pm8011-option-rom-<ver>.bin` (combined Legacy + UEFI x64), `pm8011-legacy-<ver>.rom`, `pm8011-uefi-<ver>.efi`
- **Static Linux CLIs (`musl`):** `pm8011-fwtool-<ver>-linux-<arch>`, `pm8011-vfio-<ver>-linux-<arch>`
- **Linux DKMS packages:** `pm8011-hba-dkms_<ver>_all.deb` (Debian/Ubuntu/Proxmox) and `pm8011-hba-dkms-<ver>.tar.gz`

Verify downloads before use with `sha256sum -c SHA256SUMS`.

**Redistribution policy:** Neither this repository nor GitHub Releases ever include HPE stock firmware images or proprietary `wcs_rev*.bin` microcode. Owners always extract WCS from their own card's backup and build their 4 MiB flash image locally via `pm8011-fwtool` ([`docs/getting-started.md`](getting-started.md)).
