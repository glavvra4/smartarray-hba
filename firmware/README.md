# Bare-Metal Rust HBA Firmware (PMC-Sierra PM8011 / MIPS)

Bare-metal `no_std` Rust firmware running on the MIPS32r2 little-endian AAP1 core (core 2) of PMC-Sierra PM8011-based HPE Smart Array controllers (P212, P410, P410i, P411, P711m, P712m, P812). For detailed architecture, memory maps, build steps, and hardware verification status, see [`docs/architecture.md`](../docs/architecture.md).

## Workspace Layout

- `targets/` — PM8011 target specification reference (MIPS32r2 little-endian, soft-float).
- `linker/` — Linker scripts: `link.x` / `memory.x` for `ila-boot` (NOR flash), and `link-payload.x` / `memory-payload.x` for `ila-payload` and `pm8011-hba` (DDR2).
- `crates/pm8011-pac/` — Typed MMIO peripheral access crate derived from [`re/registers/`](../re/registers/pm8011-memory-uart-boot.md).
- `crates/pm8011-boot/` — Startup assembly, MIPS exception handling, caches, UART (`57600 8N1`), timers, read-only TWI/SEEPROM/SPD, DDR2 initialization with DQS training fallback, and per-board profiles (`src/board.rs`).
- `crates/pm8011-hba/` — Full HBA firmware: PCIe Endpoint, GSM queues, BDMA, MSI-X, controller side of the [PM8011-HBA v1.2 protocol](../docs/protocol.md) (`CAP_DMA_64BIT`, `CAP_AEN`, `LOAD_WCS`, `FLASH_*`, `DB_EMERGENCY_SWITCH_BANK`), BAR0 log ring, universal NOR CFI dual-bank flash driver, and SAS/SATA PHY + SSP/STP/SMP transport. Disk commands require vendor WCS microcode extracted from the owner's stock flash dump ([`docs/flashing-and-recovery.md`](../docs/flashing-and-recovery.md#34-pm8011-hba)), supplied at runtime via `LOAD_WCS` (or JTAG); without it, disk commands return `UNSUPPORTED` while controller and flash commands continue working.

## Build Modes

| Binary / Mode | Selection | Entry Point | Intended Use |
|---|---|---|---|
| `pm8011-boot` (`ila-boot`) | Default | `_start` (`0xbfc00000`) | Replaces stock ILA bootblock; bench cards recoverable with a TSOP-48 programmer |
| `pm8011-boot` (`ila-payload`) | `--features ila-payload` | `_payload_start` (`0x80180000`) | Runs in DDR2 under stock ILA or JTAG; safe for soldered P410i |
| `pm8011-hba` | `-p pm8011-hba` | `_payload_start` (`0x80180000`) | Full HBA firmware booted by stock ILA (or JTAG); keeps stock ILA untouched |

`pm8011-hba` has one optional feature, `embedded-wcs` (disabled by default): it reserves a 2 KiB `PM8011_WCS` slot in `.data` for JTAG/GDB debugger loading before startup. Without it, `.data` is only 8 bytes and microcode is supplied at runtime via `LOAD_WCS`.

## Quick Build & Test Commands

Run from the repository root (uses the pinned Rust toolchain in `firmware/rust-toolchain.toml` and depends only on `driver/protocol` — zero crates.io dependencies). Release builds use `-Zunstable-options -Cpanic=immediate-abort` to strip panic formatting and keep the compressed `aap1.mem` slot well within its `65,007 B` limit (`50,829 B` in `0.1.0`):

```sh
# Host unit tests (both pm8011-boot modes + pm8011-pac + pm8011-hba)
cargo test --manifest-path firmware/Cargo.toml
cargo test --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload

# Build pm8011-hba for PM8011 (MIPS32r2 LE)
mkdir -p firmware/out
RUSTC_BOOTSTRAP=1 RUSTFLAGS="-Zunstable-options -Cpanic=immediate-abort" \
  cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-hba --release --target mipsel-unknown-none \
  -Z build-std=core,compiler_builtins -Z build-std-features=compiler-builtins-mem
mipsel-linux-gnu-strip -o firmware/out/pm8011-hba.stripped.elf \
  firmware/target/mipsel-unknown-none/release/pm8011-hba
```

See [`docs/architecture.md`](../docs/architecture.md#8-building-the-firmware) and [`docs/flashing-and-recovery.md`](../docs/flashing-and-recovery.md#3-building-artifacts) for packaging flash images with `pm8011-fwtool`.
