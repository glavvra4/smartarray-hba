# Bare-Metal Rust Firmware (PM8011 / MIPS32r2 LE)

Bare-metal `no_std` Rust firmware for the MIPS32r2 little-endian AAP1 core (core 2) of **PMC-Sierra PM8011** HPE Smart Array controllers (`103c:323a`), with zero `crates.io` dependencies.

## Workspace Layout

| Path | Role |
| --- | --- |
| `crates/pm8011-pac/` | Typed MMIO peripheral register blocks derived from [`re/registers/`](../re/README.md) |
| `crates/pm8011-boot/` | Startup assembly, exceptions, caches, UART (`57600 8N1`), timers, read-only TWI/SEEPROM/SPD, DDR2 init, and board profiles |
| `crates/pm8011-hba/` | Full HBA firmware: [protocol `v1.3`](../docs/protocol.md), PCIe/BDMA/GSM, MSI-X, 6 Gbit/s DFE adaptation (`CAP_DFE`), staggered SAS `NOTIFY (ENABLE SPINUP)`, wide-port & SAS expander stack, autonomous Flash WCS, BAR0 log ring, and universal NOR CFI flash driver |
| `linker/` | Linker scripts for NOR flash (`ila-boot`) and DDR2 (`ila-payload` / `pm8011-hba`) |
| `targets/` | Reference target specification (`mipsel-unknown-none` is built into rustc) |

## Build Modes

| Binary / Mode | Entry Point | Purpose |
| --- | --- | --- |
| `pm8011-hba` | `_payload_start` (`0x80180000`) | Full HBA firmware booted by stock HPE ILA (or JTAG); keeps stock ILA untouched |
| `pm8011-boot` (`ila-payload`) | `_payload_start` (`0x80180000`) | Early-boot diagnostic payload under stock ILA or JTAG; safe for P410i |
| `pm8011-boot` (`ila-boot`) | `_start` (`0xbfc00000`) | Replaces stock ILA bootblock; bench cards with a TSOP-48 programmer only |

`pm8011-hba` has one optional feature, `embedded-wcs` (off by default), which reserves a 2 KiB `PM8011_WCS` slot in `.data` for JTAG/GDB loading. Normal builds load WCS from the active flash bank (`PM8011WC` @ `+0x300000`) or via host `LOAD_WCS` ([`docs/getting-started.md`](../docs/getting-started.md#3-extract-your-cards-wcs-microcode)).

## Building & Testing

From the repository root (see [`docs/building.md`](../docs/building.md) for prerequisites):

```sh
make test            # host unit tests across pm8011-pac, pm8011-boot, and pm8011-hba mocks
make firmware-hba    # builds firmware/out/pm8011-hba.elf and pm8011-hba.stripped.elf
make firmware        # builds pm8011-hba, pm8011-boot.bin, and pm8011-payload.elf
```

Release builds pass `-Zunstable-options -Cpanic=immediate-abort` with `--icf=all` and a single 64-byte-aligned `PT_LOAD` segment (`125,952 B` stripped ELF / `74,101 B` `CPQ_LZH`). `pm8011-fwtool build-hba-image --aap1-slot auto` automatically places containers larger than `65,007 B` into the `256 KiB` (`261,615 B`) or `639 KiB` (`654,575 B`) flash slot. For memory maps and design details, see [`docs/architecture.md`](../docs/architecture.md).
