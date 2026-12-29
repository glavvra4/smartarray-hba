# PCI Option ROM for PM8011-HBA (Legacy BIOS + UEFI x86_64)

Combined PCI Expansion ROM (standard PCI Firmware Specification 3.0 two-image chain) enabling direct OS boot from SAS and SATA drives attached to **HPE Smart Array** controllers built on the **PMC-Sierra PM8011** (`103c:323a`) running `pm8011-hba`.

## Components

| Directory | Role | Toolchain | Size |
| --- | --- | --- | --- |
| [`legacy/`](legacy/) | 16-bit Legacy x86 BIOS Option ROM (`CodeType = 0x00`, `$PnP` `BCV`, `INT 13h` CHS + EDD LBA64) | `gcc -m16`, GAS, `python3` | ~11.8 KiB (`<= 16 KiB` budget) |
| [`uefi/`](uefi/) | UEFI x86_64 Boot Service Driver (`CodeType = 0x03`, `Machine = 0x8664`, `Subsystem = 11`) | Rust `no_std` (`x86_64-unknown-uefi`, zero crates.io deps) | ~27.6 KiB (wrapped ~28.7 KiB) |

The combined ROM is **~40.4 KiB**, fitting comfortably inside the 255.75 KiB Option ROM flash window (`0x340000..0x37ff00`).

## Architecture Highlights

- **Stock-card safety:** Both drivers probe `BAR0+0xB0` (`SCRATCHPAD`) and `CfgTable.signature` (`"PM8011H\0"`) strictly read-only. Controllers running stock HPE firmware (`0xffff0000`) are skipped immediately without any MMIO writes or memory reservations.
- **Pre-OS WCS microcode bring-up:** Building a 4 MiB flash image locally with `pm8011-fwtool build-hba-image --with-wcs` copies the owner's `wcs_rev1`/`wcs_rev2` tables from their stock dump into the bank's unused `0x300000` sector (`PM8011WC`, IEEE CRC-32 verified). `pm8011-hba` loads the table matching the ASIC revision and starts all 8 PHYs before BIOS/UEFI Option ROM execution.
- **Active-bank Expansion ROM window:** `pm8011-hba` shifts `expansion_rom_axi` (`0xbf813274`) to match the running bank (`0x18_40340000` for Bank 1, `0x18_40740000` for Bank 2), matching stock `aap1.mem` so BIOS/UEFI always reads the Option ROM of the active bank.
- **Clean OS handoff:** The UEFI driver invokes `soft_reset_nosleep()` on `EVT_SIGNAL_EXIT_BOOT_SERVICES` (with zero Boot Services calls) and `Stop()`. Under Legacy BIOS, Linux's `pm8011_hba.ko` resets and cleanly takes over the controller during `probe`.
- **Zero-PM-switch Legacy `INT 13h` hot path:** Hardware-verified on P212, PCI `BAR4` (256 B I/O ports) mirrors `BAR0+0x00..0xff`, so `INT 13h` command submission and completion polling use direct `inl`/`outl` instructions without switching CPU modes; `CfgTable` (`BAR0+0x1000`) uses a self-contained 16→32→16-bit Protected Mode thunk that restores clean 64 KiB real-mode segment limits.

## Build & Verify

```sh
# 1. Host unit tests (Rust + C ASan/UBSan)
make -C option-rom/legacy test
cargo test --manifest-path option-rom/uefi/Cargo.toml

# 2. Build both Option ROM binaries
make -C option-rom/legacy all verify
cargo build --manifest-path option-rom/uefi/Cargo.toml --release --target x86_64-unknown-uefi

# 3. Assemble combined Legacy + UEFI x64 PCI Option ROM
./tools/rust/target/release/pm8011-fwtool build-option-rom \
  --legacy option-rom/legacy/pm8011-legacy.rom \
  --uefi option-rom/uefi/target/x86_64-unknown-uefi/release/pm8011-uefi.efi \
  pm8011-option-rom.bin
./tools/rust/target/release/pm8011-fwtool inspect-rom pm8011-option-rom.bin

# 4. Build boot-capable 4 MiB HBA flash image from your card's stock Bank 1 dump
./tools/rust/target/release/pm8011-fwtool build-hba-image \
  bank1-stock.bin firmware/out/pm8011-hba.stripped.elf pm8011-hba-boot-4mib.bin \
  --with-wcs --option-rom pm8011-option-rom.bin
./tools/rust/target/release/pm8011-fwtool verify pm8011-hba-boot-4mib.bin
```
