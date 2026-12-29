# Firmware Architecture: `pm8011-boot`, `pm8011-hba`, and `pm8011-pac`

The firmware is bare-metal Rust targeting boot core 2 (AAP1) of the PMC-Sierra PM8011 (SRC 8x6G, PCI `103c:323a`) controller. It is shared across all HPE Smart Array boards built on this chip. There are two firmware binaries:

- **`pm8011-boot`** (Stage 1) — low-level chip bringup and diagnostics, with two build modes:
  - `ila-boot` (default) — replaces the stock ILA bootblock and executes directly from parallel NOR flash at reset vector `0xbfc00000` (§3, §5).
  - `ila-payload` — runs from DDR2, loaded either by the stock HPE ILA bootloader or via JTAG; the stock bootblock remains untouched (§9).
- **`pm8011-hba`** (Stage 2) — the HBA controller firmware implementing the [PM8011-HBA v1 protocol](protocol.md) (revision `1.2`). It boots in the same DDR2 payload layout as `ila-payload` (§11).

Hardware register maps and initialization sequences were originally derived from static reverse engineering documented in [`re/registers/`](../re/registers/pm8011-memory-uart-boot.md) and disassembly of the stock HPE 6.64 ILA (function addresses referenced below are VMAs in the stock ILA). On live P212 hardware, `pm8011-hba 0.2.0` has been verified booting under stock ILA `02.31` from both **Bank 1 and Bank 2** with autonomous Flash WCS (`PM8011WC`) and active-bank `ExpROM` switching (`45,056 B` combined Legacy BIOS + UEFI x86_64 Option ROM; details in §11.5); `ila-boot` mode has not yet been executed on hardware.

All hardware tables taken from ILA have been verified byte-for-byte against the unpacked `cinfo_02_unpacked.bin` block of HPE firmware 6.64 with zero discrepancies: the DMC template (38 and 15 words), DQS line skew adjustments (`SKEW`), all nine DDR2 PHY tables, and `DELAYS_800` timing constants.

## 1. Multi-Board Architecture

The architectural root of the project is the **PMC-Sierra PM8011** platform (`103c:323a`), not any single board model. All crates, protocols, driver symbols, and CLI tools use the `pm8011-*` prefix, while board-specific differences (form factor, internal/external PHY layout, cache module policy) are encapsulated in `BoardProfile` entries keyed by PCI subsystem ID.

| Board | Subsystem ID | Role & Form Factor |
|---|---|---|
| **P212** | `103c:3241` | Primary development/bench board; removable PCIe card |
| **P410** | `103c:3243` | Removable PCIe card |
| **P410i** | `103c:3245` | Secondary target; soldered directly onto server system boards |
| **P411** | `103c:3247` | Removable PCIe card |
| **P812** | `103c:3249` | Removable PCIe card |
| **P712m** | `103c:324a` | Blade mezzanine card |
| **P711m** | `103c:324b` | Blade mezzanine card |

Key design decisions driven by multi-board support:

1. **Dual boot modes (`ila-boot` vs. `ila-payload`).** A soldered P410i cannot be removed and easily replaced if its bootblock is bricked. Therefore, `ila-boot` (which overwrites the first 64 KiB of flash) is intended only for bench cards recoverable with an external programmer, whereas `ila-payload` / `pm8011-hba` keep the stock HPE ILA bootloader intact and boot as an AAP1 payload from flash bank 2 (or via JTAG).
2. **Unified Linux host driver.** A single native C Linux kernel module (`pm8011_hba.ko`) serves the entire `103c:323a` family over the shared `no_std` protocol crate `pm8011-proto`. The Rust userspace tool `pm8011-vfio` is optional and used for diagnostics, recovery, and flash management.
3. **Single-row board additions.** Adding a new PM8011 board requires adding a table entry rather than branching code. The subsystem ID mapping is maintained in four places that must be updated together:
   - `driver/protocol/src/board.rs`
   - `driver/linux/pm8011_proto.h`
   - `tools/rust/crates/pm8011-image/src/board.rs`
   - `firmware/crates/pm8011-boot/src/board.rs`
4. **Dual-bank flash model.** Two 4 MiB flash banks (`0x000000..0x3fffff` and `0x400000..0x7fffff`) with a bank selector byte at `0x400000` have been confirmed on P212 hardware and observed in ILA disassembly. Note that the selector byte overlaps the first byte of bank 2; if the selector is neither `1` nor `2` (for example `0x00` in a raw 4 MiB stock image), ILA defaults to bank 1. Before flashing any soldered P410i, always take a full verified 8 MiB flash dump to confirm its bank layout.

## 2. Hardware Verification Checklist (`pm8011-boot`)

`pm8011-boot` (both `ila-boot` and `ila-payload`) has not yet been executed on hardware. The following aspects require real-board verification:

- The full TWI and DDR2 initialization sequence (§6, §7): mirrors ILA disassembly, not yet executed on hardware.
- `ila-payload` launch from stock ILA and parsing of the `0xbc4fff80` handoff block (§9).
- Which board ID is stored in `boot_cfg` in flash on P410i and other boards (§10).
- Active `boot_cfg` values: default SPD port and address are taken from ILA, though a board's SEEPROM may specify different ones.
- Pin roles in `0xbf890004` and `0xbf890028` (SCL on bits `16 + n` and 12, SDA on bit 11), inferred from ILA instruction order.
- DQS training: stock firmware skips it (§7.3), so the minimum window threshold of 6 steps is an engineering choice.
- ILA can load board tuning overrides from SEEPROM; `pm8011-boot` currently reads them only from flash bank 1.
- MBIC window enable word (`1`) and the MBIC self-window base (`0x1ca0`; the specification only explicitly documents `0x1ca1`).
- Whether writing opcode `0x72` to `+0x194` starts DMAXOR directly; verified by memory readback.
- Secondary core (0 or 4) wakeup via bit 0 at `+0x004` and visibility of the mailbox at `0xbfc00400`.
- GPIO LED polarity (active-high vs. active-low): POST codes may read inverted.
- For `pm8011-hba`, see the dedicated hardware verification status in §11.5.

## 3. Memory Map and Linker Sections

The table below describes `ila-boot` mode; for `ila-payload` / `pm8011-hba`, see §9.

| Region | Address & Size | Contents |
|---|---|---|
| `FLASH_ILA` | `0xbfc00000`, 64 KiB (uncached) | `.boot`, `.text`, `.rodata`, initial `.data` image |
| `SRAM_EXCEP` | `0x9c410000`, 16 KiB | Exception vectors (`+0x000`, `+0x100`, `+0x180`, `+0x200`); exception stack growing down from `0x9c414000` |
| `SRAM_AAP1` | `0x9c414000`, 32 KiB | `.data`, `.bss`, main stack growing down from `0x9c41be30` |
| `DDR2` | `0x80000000`, 256 MiB | Initialized and tested, no linked sections |

Linker scripts live in `firmware/linker/memory.x` and `firmware/linker/link.x`. `ASSERT` directives in `link.x` enforce the `_start` address, maximum image size of 64 KiB, alignment constraints, and at least 8 KiB of stack space. `build.rs` selects the appropriate linker script for MIPS builds independently of the current working directory. Runtime code reads the vector table base from the linker symbol `_exception_vectors`.

## 4. Crate Structure

### `pm8011-pac`

Register layouts and address helpers with zero external dependencies. Each peripheral block is defined as a `#[repr(C)]` struct of `ReadOnly`, `WriteOnly`, and `ReadWrite` register wrappers; host unit tests verify every field offset. Peripheral singleton constructors live in a single `periph` module compiled only for MIPS targets.

| Module | Peripheral Block | Reference |
|---|---|---|
| `addr` | Address map, `kseg0`, `kseg1`, `phys` conversions | [`pm8011-memory-uart-boot.md`](../re/registers/pm8011-memory-uart-boot.md) §3, §4 |
| `spc` | Resets, bootstrap straps, ASIC revision, DDR frequency | Same, §4.2 |
| `mbic`, `mailbox` | Windows, interrupts, DMAXOR; inter-core mailbox | Same, §2.5, §4.1, §7.2 |
| `handoff` | ILA → firmware handoff block at `0xbc4fff80` | Same, §3.3 |
| `uart`, `gpio`, `twi`, `timer` | Peripherals at `0xbf890000` and HR timer | Same, §5, §7 |
| `ddr` | DDR2 DMC and PHY | Same, §4.4, §6 |
| `pcie` | PCIe DBI, wrapper, BDMA, GSM queues | [`pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md) §1, §3–6 |
| `gsm` | GSM queue controller, ring descriptors | [`pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md) §4.3 |
| `sas` | Common SAS registers, SERDES, HSST, PHY, `initstring` address filter | [`pm8011-sas-phy.md`](../re/registers/pm8011-sas-phy.md) §5 |

### `pm8011-boot`

Split into a library crate and a binary crate:

- **Host-testable pure logic:** `board` (board profiles), `handoff` (ILA handoff parser), `transfer` (TWI read sequences), `boot_cfg`, `spd`, `dmc`, `ddr_phy`, `dqs`, `overrides` (board register overrides), `stopwatch`, `cache`, `cause`, `checksum`, `hexdump`, `text`, `post`.
- **MIPS-only drivers (`cfg(target_arch = "mips")`):** `arch`, `exception`, `flash`, `mbic`, `time`, `uart`, `console`, `twi`, `ddr`, `smp` (`ddr` and `smp` are excluded in `ila-payload` builds).
- **Binary entry points:** `src/firmware.rs` provides shared reporting, idle loop, and `#[panic_handler]`; startup flows live in `src/firmware/boot.rs` (`ila-boot`) and `src/firmware/payload.rs` (`ila-payload`); the reset vector lives in `src/firmware/start.rs`.

The library crate defines neither entry point (`_start` lives in the binary; `_payload_start` is emitted via the `payload_entry!` macro). This lets `pm8011-hba` link against `pm8011-boot` cleanly regardless of enabled features. See §11 for `pm8011-hba`.

## 5. `ila-boot` Startup Sequence

1. **`_start` (`src/firmware/start.rs`):** Routes NMI to the handler at `[0xbca00118]`; sets `Status = 0x00400002`; clears Watch, Cause, Count, and Compare.
2. **Core ID dispatch:** Cores 0 and 4 perform the mailbox handshake and enter sleep (`wait`); only core 2 proceeds.
3. **CPU & C runtime setup:** Sets `Config.K0 = 3`, initializes I-cache and D-cache, flushes TLB, copies `.data`, zeroes `.bss`, sets up the stack, and calls `rust_boot_main`.
4. **Bringup & idle loop:** Executes the POST stages below, prints chip info and board profile (§10), then enters an idle loop echoing UART0 input and emitting a `heartbeat` line every 5 seconds.

POST codes are written to GPIO 0..7. Fatal codes are also written to `SCRATCHPAD` (`0xbf813360`) as `0x009f0000 | code`.

| POST | Stage |
|---|---|
| `0x01` | GPIO configured, stack active |
| `0x02` | MBIC windows configured, all interrupts masked, vectors installed in SRAM |
| `0x03` | TWI0 and TWI1 enabled |
| `0x04` | UART0 and UART1 configured: `57600 8N1` (divisor `0x44` from 62.5 MHz) |
| `0x05` | DDR2 initialization started |
| `0x06` | Boot sequence complete |
| `0xe0` | Exception before vector installation (boot vectors `0xbfc00200..0xbfc00480`) |
| `0xe1` | Unhandled CPU exception (`Cause`, `EPC`, `BadVAddr`, `Status` printed on UART) |
| `0xe2` | Rust panic |

All waits in Rust code are bounded by timeouts. Only secondary cores 0 and 4 wait indefinitely in the mailbox loop (they execute `wait` after completing the handshake because masked interrupts would never wake them).

Interrupts are dispatched sequentially through `mbic::HANDLERS` because the exact MBIC source-identification register has not yet been confirmed on hardware; if no handler claims an interrupt, interrupts are disabled. The interrupt self-test uses `CP0 Compare` and prints its result. `smp::start` is not called during Stage 1 because secondary cores have no work to run.

## 6. TWI, SEEPROM, and SPD

**TWI access is strictly read-only:** the board's `boot_cfg` lives in SEEPROM and must never be overwritten. The `transfer::Step` enum intentionally omits any data-write step and always issues a repeated START for reading after the register offset.

Per-port registers for port `n` (stride `0x20`): clock divisor at `0xbf89001c`, command at `+0x04`, status at `+0x08`, state at `+0x0c`. In `0xbf890000`, bit `n` controls port reset and bit `n + 8` enables the port.

| Command Bit | Action |
|---|---|
| `0x01` | Transmit byte from bits `[15:8]` |
| `0x02` | Receive byte into state bits `[23:16]` |
| `0x04` | Issue START before byte |
| `0x08` | Issue STOP after byte (or standalone) |
| `0x10` | Send ACK for received byte |

Read transaction (`0xbfc05884`): `0x05` with write address → `0x01` with offset (1 or 2 bytes, MSB first) → `0x05` with read address → `0x12` for each byte except the last → `0x0a` for the final byte. TX completion is indicated by state bit 0 clearing; RX completion by status bit 1; bus error by status bit 2; ACK by state bit 2. Timeouts are 500 µs and 1000 µs with up to three retries.

Bus recovery (`twi::recover_bus`, `0xbfc0521c`): resets the port; if SCL is high while SDA is held low by a slave (`state & 0x1800 == 0x1000`), bit-bangs 9 SCL pulses (50 µs high / 50 µs low) via `0xbf890004`, then re-checks both lines.

| Target | Location | Validation |
|---|---|---|
| `boot_cfg` header | Port 0, addr `0xa0`, offset `0x004`, `0x3c` bytes | CRC-16/ARC (poly `0xa001`, init `0`), big-endian at `0x3a`; version `0x87` at `0x1a` |
| DDR2 SPD | Port from header byte `0x22` bits `[2:1]` (bit 0 = DIMM present), addr from byte `0x23`; fallback: port 1, `0xaa` (7-bit `0x55`) | Sum of bytes `0..62` equals byte `63` |

## 7. DDR2 Initialization

`ddr::init_ddr2` mirrors stock ILA `0xbfc07fd0`. If no DIMM is present (`DdrError::NoDimm`) or any step fails, `ddr::disable` is called and execution continues from SRAM (ZMR — Zero Memory RAID mode). All polling loops have finite timeouts. The board profile only controls whether a warning is printed (`DdrPolicy`, §10). The `ddr` module is omitted in `ila-payload` builds.

1. Reset controller blocks (`0xbf800000 = 0x87ff01ff`), wait 10 µs, halt controller; read DDR frequency from `0xbf8000b8`.
2. Write 38 DMC words (`0xbf811000..0x098`), inserting `0x138 = 0x70000 | ...` before offset `0x40`, then 15 words at `0x124..0x160`.
3. Write 17 PHY parameters and 18 delay-line values (`0xbf812000..0x0fc`).
4. Apply board overrides (§7.2), start controller (`0x20[0] = 1`), wait 10 µs, set Rtt = 150 Ω, wait 5 ms.
5. Run controller built-in self-test (`0xbfc0838c`). If it fails, run DQS training (§7.3).
6. Zero/fill up to 256 MiB via DMAXOR and verify with uncached CPU spot-reads.

### 7.1. DMC and PHY Parameters

`DmcConfig::from_spd` starts from ILA template `0x9fc1f31c` and fills fields following `0xbfc0ad6c`:

| Register(s) | Fields |
|---|---|
| `0x00`, `0x1c` | 32-bit bus (`[24]` for 667/800, `[0]`); `0x1c[8]` = registered DIMM |
| `0x10[16]`, `0x24[17:16]`, `0x24[25:24]` | 8-bank flag; rank mask; ECC |
| `0x2c[17:16]`, `0x148[6,2]` | Rtt: `2` for 400/533; for 667/800, `3` if 50 Ω supported, else `1` |
| `0x30[2:0]`, `0x38[2:0]` | `16 - rows`; `12 - cols` |
| `0x34[26:24]`, `0x40[10:8]`, `0x44[11:8]`, `0x44[3:0]`, `0x130[27:24]`, `0x134[27:24]` | CAS latency (CL) and derived timings |
| `0x3c`, `0x40[2:0]` | tWR `[26:24]`, tRTP `[18:16]`, tRRD `[10:8]`; tWTR |
| `0x48`, `0x50[4:0]`, `0x60[31:24]` | tRP `[19:16]`, tDAL `[11:8]`; tRC; tRFC |
| `0x74`, `0x80[29:16]`, `0x94[15:0]` | tRCD `[23:16]`, tRAS `[15:8]`; tREFI (written twice) |
| `0x59..0x61`, `0x65..0x6d`, `0x70`, `0x78`, `0x124`, `0x14c` | Frequency-dependent delays (667, 800) |
| `0x154[23:0]` | 500 µs in clock cycles |

Any timing parameter that overflows its bitfield returns an error instead of silently truncating. `DdrPhyConfig::from_spd` selects one of nine ILA PHY tables (pointer table at `0x9fc1f430`) based on frequency, registered/unbuffered type, and rank count (`0xbfc0b4c0`); for an unbuffered DIMM at 800 MT/s, field `0x2c[5:3]` is set to `3` (`0xbfc0b64c`).

### 7.2. Board Overrides

The override table resides at `initstring + 0x1608` (flash `0xb8280000`). It is parsed only if `initstring` begins with `00 a5 5a 96 69` and byte `0x160b` equals `0xa5`. Entries with key `0xf0` are applied (in the stock image: `0xbf8000c0 = 0x6e81` and `0xbf8000cc = 0xee81`). Any address outside the DDR2 tunable range (`pm8011_pac::ddr::is_tunable`) is skipped.

### 7.3. DQS Training

Stock ILA runs DQS training (`0xbfc091b4`) only if `initstring` provides training parameters; the stock 6.64 image does not, so ILA relies directly on the static PHY tables. `ddr::train_dqs` therefore runs only as a fallback when the self-test fails with default PHY delays:

1. Mask all interrupts and IPIs across all three MBICs and install a fast-return exception handler (`0xbfc02c40`).
2. Sweep all lines together from `-18` to `+30` in steps of `2` and pick the center of the widest passing window (an improvement over ILA, which starts from `0` and fails if `0` does not pass).
3. Repeat per line across all 9 lines in both sets. A window narrower than 6 steps returns `NoWindow`.
4. Scale the midpoint across both ends of the PHY status range (`0xbf812010`: 40 and 130) with per-line skew offsets from table `0x9fc1f062` (`0xbfc08900`) and write to `0x0b4..0x0fc`. Re-run self-test.
5. On error, restore original delays; interrupt masks and vectors are always restored.

## 8. Building the Firmware

Run all commands from the repository root. The pinned Rust toolchain (`1.100.1` with `rust-src`) is configured in `firmware/rust-toolchain.toml`.

Host unit tests (both default `ila-boot` and `ila-payload` modes):

```sh
cargo test --manifest-path firmware/Cargo.toml
cargo test --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload
```

Create the output directory (`firmware/out/` is ignored by git):

```sh
mkdir -p firmware/out
```

Build `ila-boot` for PM8011 (`RUSTC_BOOTSTRAP=1` is required for `-Z build-std` and MIPS inline assembly):

```sh
RUSTC_BOOTSTRAP=1 cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-boot --release --target mipsel-unknown-none \
  -Z build-std=core -Z build-std-features=compiler-builtins-mem
```

Convert to a raw bootblock binary (must be ≤ 64 KiB; requires `mipsel-linux-gnu-objcopy` from GNU binutils):

```sh
mipsel-linux-gnu-objcopy -O binary \
  firmware/target/mipsel-unknown-none/release/pm8011-boot \
  firmware/out/pm8011-boot.bin
```

Build `ila-payload` (note: both `pm8011-boot` modes output to the same ELF path, so copy each build before compiling the other):

```sh
RUSTC_BOOTSTRAP=1 cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-boot --features ila-payload --release --target mipsel-unknown-none \
  -Z build-std=core -Z build-std-features=compiler-builtins-mem
cp firmware/target/mipsel-unknown-none/release/pm8011-boot firmware/out/pm8011-payload.elf
```

Build `pm8011-hba` (release builds use `-Zunstable-options -Cpanic=immediate-abort` to strip panic formatting and keep the compressed `aap1.mem` slot at `52,540 / 65,007 B`; pass `--features embedded-wcs`, disabled by default, only for JTAG/GDB workflows loading WCS into symbol `PM8011_WCS`):

```sh
RUSTC_BOOTSTRAP=1 RUSTFLAGS="-Zunstable-options -Cpanic=immediate-abort" \
  cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-hba --release --target mipsel-unknown-none \
  -Z build-std=core,compiler_builtins -Z build-std-features=compiler-builtins-mem
```

Both `ila-payload` and `pm8011-hba` align ELF segments to 4 KiB (`build.rs` passes `-z max-page-size=4096` and `link-payload.x` aligns `.data` to a page boundary). Stock ILA's ELF loader requires `p_vaddr % p_align == 0`, whereas `lld` defaults to 64 KiB `p_align` on MIPS. Strip and validate the ELF with `pm8011-fwtool`:

```sh
mipsel-linux-gnu-strip -o firmware/out/pm8011-hba.stripped.elf \
  firmware/target/mipsel-unknown-none/release/pm8011-hba
pm8011-fwtool check-elf firmware/out/pm8011-hba.stripped.elf
```

`firmware/targets/mipsel-pm8011-none.json` documents the equivalent custom target specification for reference (`mipsel-unknown-none` is built into rustc).

### Building Flash Images

**`ila-boot` image (replaces stock ILA bootblock):**

```sh
pm8011-fwtool patch-bootblock bank1.bin firmware/out/pm8011-boot.bin firmware/out/pm8011-boot-image.bin
```

This replaces `0x000000..0x010000` and adjusts byte `0x38ffff` so the ILA checksum remains zero. Because the stock `cinfo` table and ILA version string lived inside the replaced bootblock, the resulting image no longer matches the stock HPE layout.

> **WARNING:** Never flash an `ila-boot` image without an external TSOP-48 parallel NOR programmer and a verified full 8 MiB flash backup. Overwriting ILA removes PCIe recovery if the bootblock fails to boot.

**`pm8011-hba` image (keeps stock ILA intact, with autonomous Flash WCS and Legacy+UEFI Option ROM):**

```sh
pm8011-fwtool build-hba-image bank1.bin firmware/out/pm8011-hba.stripped.elf pm8011-hba-image.bin \
  --with-wcs --option-rom dist/pm8011-option-rom.bin
```

This places `pm8011-hba` into the `aap1.mem` slot (core 2), puts 4-instruction sleep stubs into `aap2.mem` and `firmware.stp` so cores 4 and 0 stay halted, embeds the verified `PM8011WC` Flash WCS package at `+0x300000`, and places the `45,056 B` combined Legacy BIOS (`13,824 B`) + UEFI x86_64 (`31,232 B`) PCI Option ROM into the Expansion ROM slot (`+0x340000`). See [Flashing and Recovery](flashing-and-recovery.md#41-flashing-and-running-firmware-on-the-card) for flashing preconditions and rollback procedures.

## 9. `ila-payload` Mode

In `ila-payload` mode (and in `pm8011-hba`), the binary executes entirely from cached DDR2 initialized by ILA: `PAYLOAD_RAM` at `0x80180000`, size 1.5 MiB (`0x80180000..0x80300000`) — strictly above the stock IOP `.sal` region (`0x80100000..0x8017ffff`, [`stock-6.64-layout.md`](../re/firmware-layout/stock-6.64-layout.md) §6.5) and below the AAP2 region (`0x80320000`). Linker scripts: `firmware/linker/memory-payload.x` and `link-payload.x`.

| Address | Contents |
|---|---|
| `0x80180000` | `_payload_start`, `.text`, `.rodata`, `.data`, `.bss` |
| down from `0x802fc000` | Main stack |
| `0x802fc000` | Exception vectors (`EBase`) |
| down from `0x80300000` | Exception stack |

`_payload_start` (generated by `payload_entry!` in `arch/payload.rs`) saves `Status`, `ra`, `sp`, and `gp`, disables interrupts, verifies execution on core 2 (other cores sleep), zeroes `.bss`, and switches to its own stack. `rust_payload_main` masks core-2 interrupts, installs vectors, initializes UART, and logs:

- `=== pm8011-boot [ila-payload] ===` and entry context (when launched by ILA, `ra = 0xbfc018b8`).
- Boot mode from mailbox (`0` = FFR, `2` = ZMR), handoff block magic at `0xbc4fff80` (`0x5a0100ab`), `initstring`, and active flash bank.
- Chip info, board profile, PCIe state, timers, and interrupt self-test, followed by the idle heartbeat loop.

DDR2, MBIC windows, PCIe, and TWI are left untouched so stock ILA and other cores are not disturbed.

Launch methods:

- **Via stock ILA (verified on P212 for `pm8011-hba`):** ILA's ELF loader (`0xbfc03600`) copies segments to their virtual addresses and flushes D-cache after verifying the slot's CRC-32/BZIP2 checksum (`pm8011-fwtool build-hba-image` recomputes it automatically; see [`stock-6.64-layout.md`](../re/firmware-layout/stock-6.64-layout.md) §3.2, §3.3, §3.6).
- **Via JTAG:** Load the ELF, flush D-cache, invalidate I-cache, and jump to `0x80180000` on core 2.

**Limitation — ZMR mode:** When no DDR2 DIMM is installed, ILA enters ZMR mode and does not initialize DDR2. Running without DDR2 requires an SRAM-linked build.

## 10. Board Profiles

`board::BoardProfile` stores per-board metadata. `BoardId` numbers and subsystem IDs match `driver/protocol/src/board.rs`.

| Board | Subsystem ID | Form Factor | PHYs (Int + Ext) | Cache Module |
|---|---|---|---|---|
| P212 | `103c:3241` | PCIe card | 4 + 4 | Optional |
| P410 | `103c:3243` | PCIe card | 8 + 0 | Optional |
| P410i | `103c:3245` | Embedded | 8 + 0 | Optional |
| P411 | `103c:3247` | PCIe card | 0 + 8 | Expected |
| P812 | `103c:3249` | PCIe card | Unknown | Expected |
| P712m | `103c:324a` | Mezzanine | Unknown | Optional |
| P711m | `103c:324b` | Mezzanine | Unknown | Expected |

Form factor, PHY counts, and cache policies are taken from HPE hardware specifications. They only affect diagnostic warnings (e.g., warning if an expected DIMM is absent while continuing in ZMR, or warning if `ila-boot` runs on an embedded/unknown board).

Subsystem ID resolution order:

1. In `ila-payload` / `pm8011-hba`: word `0xbc4fff88` of the ILA handoff block (SSID in upper 16 bits, SSVID in lower 16 bits) — matches what the host sees via PCIe.
2. In `ila-boot` (or `ila-payload` without valid handoff magic): `boot_cfg` in flash (`0xb8280000`, SSID at `+0x1064`, SSVID at `+0x1066`, big-endian) if magic `00 a5 5a 96 69` is present.

> **Note:** Flash `boot_cfg` can name a different board than the physical card. The unified HPE 6.64 image stores `103c:3241` (P212) in flash, and ILA later patches the PCIe subsystem ID from a board-specific source (`0xbfc07a04..0xbfc07a9c`). The `Board` log line therefore always prints the source of the ID; on P410i, only the ILA handoff value is authoritative.

## 11. HBA Firmware: `pm8011-hba`

`pm8011-hba` implements the controller side of [PM8011-HBA v1](protocol.md). It takes full ownership of PCIe, BDMA, GSM queues, and the SAS controller, so stock firmware on cores 0 and 4 must remain halted (handled automatically by `pm8011-fwtool build-hba-image`).

### 11.1. Module Layout

| Module | Responsibility | Tests |
|---|---|---|
| `engine` | State machine, handshake, queue processing, `DB_SOFT_RESET`, heartbeat | Host |
| `command` | `NOP`, `IDENTIFY_CONTROLLER`, `ECHO_DMA`, SQE validation | Host (via `engine`) |
| `identity` | Firmware half of `CfgTable` and `IdentifyData` | Host (via `engine`) |
| `bus` | `HostBus` and `DmaEngine` hardware-abstraction traits | — |
| `transport` | `Transport` trait for drive commands (`submit`, `poll`, `reset`); `StubTransport` returns `Unsupported` | Host (via `engine`) |
| `gsm_queues` | 128-ring GSM layout and SAS ring free-element setup | Host |
| `sas` | SAS/SATA protocol stack (§11.6) | Host (on `MockSasHw`) |
| `log_ring` | GSM log ring buffer format, writes, panic/exception flags | Host |
| `flash_cfi`, `flash_bank` | Universal NOR CFI commands, dual-bank protection, bank selector | Host (on `MockNor`) |
| `bdma_desc` | BDMA descriptors, completion parsing, FIFOs, and channel groups | Host |
| `pcie_cfg` | PCIe table parser from `boot_cfg` | Host |
| `hw` | Hardware register drivers (`pcie`, `gsm`, `bdma`, `sas`, `nor`, `bus`, `log`, `memory`); MIPS-only | Hardware |

`unsafe` is strictly isolated to `hw/memory.rs`, `hw/bdma.rs`, `hw/sas.rs`, `hw/nor.rs`, and the entry point. `run_hba_loop` is generic over `HostBus` and `Transport`.

### 11.2. Command Data Path

```text
Host: write SQE to ring, write (queue_id << 16 | tail) -> BAR0+0x40
  -> GSM queue #9 -> HbaEngine
  -> BDMA FIFO 0x4b: SQE and host write data -> DDR2
  -> BDMA FIFO 0x45: read data and CQE -> host memory
  -> BDMA FIFO 0x45: u32(1) -> MSI window 0x1c0_00000000 + 4 * vector
```

The main loop polls without interrupts. Controller-local commands run to completion synchronously; disk commands are submitted asynchronously and completed when `Transport::poll` reports them so that hung disk I/O can be aborted via `SSP_TMF` or `PHY_CONTROL`. CQEs never overtake data transfers, and interrupts never overtake CQEs. Each CQE is written in a single 16-byte BDMA transfer.

- `ECHO_DMA` streams through a 64 KiB DDR2 bounce buffer in chunks, checking `cmd_timeout_ms` before each chunk.
- Flash commands (`protocol.md` §7.11–7.14) occupy the firmware loop while executing (sector erase can take up to 5 seconds); inside `flash_cfi` polling loops, `on_wait` is called continuously to keep incrementing `heartbeat` so the host watchdog does not trip.
- Configuration errors leave the controller in `READY` with the error code in `last_error` (not `FAULT`).
- `FAULT` is entered when queue servicing fails: `0x10` (SQE read failed), `0x11` (CQE write failed), `0x12` (interrupt write failed), `0x13` (BDMA or PHY transfers failed to quiesce during reset). Recovery is via `DB_SOFT_RESET`.
- `DB_SOFT_RESET` clears only once BDMA and any active/recovering PHYs have halted; otherwise the doorbell bit stays set and the firmware retries. Clean, idle `Attached` PHYs are preserved across `DB_SOFT_RESET` (`SasTransport::reset()`) for fast Option ROM → OS handoff without unnecessary link retraining.
- `DB_EMERGENCY_SWITCH_BANK` (`protocol.md` §3.6) is checked before `DB_SOFT_RESET` so bank switching still works even if BDMA is wedged.
- Release `0.2.0` (protocol `1.2`) advertises both `CAP_DMA_64BIT` (`AddressLimit::HOST_64_BIT` rejects overlaps with `MSI_WINDOW` and CPU outbound ATU windows at `0x100_0000_0000..0x1c0_0001_0000`; the Linux driver caps host allocations via `DMA_BIT_MASK(40)` `< 1 TiB`) and `CAP_AEN` (`OP_ASYNC_EVENT` notifications on PHY changes and `EVENT_BROADCAST`, automatically re-armed by `pm8011_hba.ko` after `controller_reset`).

### 11.3. Startup Sequence

1. `_payload_start`, exception vectors, and UART (reused from `pm8011-boot`), immediately followed by the GSM log ring so all UART output is mirrored to BAR0. The booted flash bank is captured from the ILA handoff block before step 3 resets GSM.
2. **PCIe:** If the block is out of reset and responds with `103c:323a`, the existing link is preserved (`Warm`). Otherwise, performs `Cold` init: reset, SERDES tuning from `initstring` key 7, IDs, BARs, and windows from `boot_cfg` ([`pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md) §3.3–3.5). In both cases, `pm8011-hba` updates the PCIe Expansion ROM ATU window (`expansion_rom_axi`) to match the active flash bank (`AXI 0x1840340000` on Bank 1, `AXI 0x1840740000` on Bank 2) so BIOS/UEFI always executes the active bank's combined Option ROM (`13,824 B` Legacy + `31,232 B` UEFI x86_64 = `45,056 B`).
3. **GSM queues (`hw/gsm.rs`):** Configured to match stock ring depths so queue #9's base (`0x04000450`) matches what ILA left behind (`Warm`). If not already configured, resets GSM (`Cold`, only when the host port is closed) or writes descriptors in place (`Open`). The log ring is temporarily saved to DDR2 across a GSM reset.
4. **BDMA:** Halts groups, resets, and configures channels in AAP1 order ([`pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md) §4.2), then runs a DDR2 → DDR2 self-test.
5. **SAS:** Checks for an autonomous Flash WCS package (`PM8011WC`) at `+0x300000` of the active NOR bank (or an embedded JTAG WCS table), validates its IEEE CRC-32, initializes the SAS block, and starts PHYs (§11.6) before Option ROM execution. Without Flash WCS, the stack waits for host `LOAD_WCS` while all non-disk commands work normally.
6. **Host interface:** Publishes `CfgTable` at `BAR0+0x1000`, binds `BAR0+0x40` to GSM queue #9, and transitions `SCRATCHPAD` to `READY`.

Step errors are logged to UART/GSM without halting startup.

### 11.4. Memory Layout

| Structure | Location |
|---|---|
| `CfgTable` | GSM `+0x1000`, 256 B |
| Firmware log ring (16 B header + text ring) | GSM `+0x2000`, 8 KiB (readable via `BAR0+0x2000` even after a panic/fault) |
| Pool 2 BST table & 16 BDMA descriptors | GSM `+0x50000`, `+0x50400` (stock AAP1 area) |
| ITCT (256 × `0x60`), IDENTIFY frames, SAS ring entries | GSM `+0x70000`, `+0x76000`, `+0x78200..0xda7ff` (stock AAP2 area) |
| IOST (1024 × `0x40`) | Dedicated IOST SRAM at `0xbc640000` (core 2 view) |
| 64 KiB bounce buffer (`ECHO_DMA`, `LOAD_WCS`, flash sector), 1 KiB unaligned buffer, MSI word | `.bss` in DDR2, 64-byte aligned |
| 256 × 1 KiB SGL lists, pool 0 BST, 8 × 512 B NCQ logs | `.bss` in DDR2 |
| Software IOST shadow table & completion queue | `.bss` in DDR2 |
| Static WCS microcode slot (`PM8011_WCS`, 2 KiB) | Only with `--features embedded-wcs` (`.data` in DDR2); without it, `.data = 8 B` |

Because DDR2 is cached, output buffers are flushed before DMA reads and input buffers are invalidated after DMA writes.

### 11.5. Hardware Verification Status and Open Items

**Verified on live P212 hardware** (release `0.2.0`, compressed `aap1.mem` `52,540 / 65,007 B`, with `pm8011-hba-dkms 0.2.0` on Linux 6.12 across **Bank 1 and Bank 2**):

- Boot via stock HPE ILA `02.31` from both flash banks (Bank 1 and Bank 2), automatic kernel module loading from `initrd` via `softdep hpsa pre: pm8011_hba` and `/usr/share/initramfs-tools/hooks/pm8011-hba`, `Warm` PCIe and GSM branches (`QueuePlan::from_boot_cfg`), `BootCfg : flash 0x00280000 (handoff)` / `0x00680000 (handoff)`, and factory 64-bit WWN from ILA handoff (matching stock 6.64) propagated to `CfgTable`, `IDENTIFY_CONTROLLER`, and SAS PHYs.
- Autonomous Flash WCS (`PM8011WC` @ `0x00300000` on Bank 1 and `0x00700000` on Bank 2, IEEE CRC-32 `0x9abc28a7`) loaded directly from NOR before OS boot, and active-bank `ExpROM` window switching (`AXI 0x1840340000` on Bank 1, `AXI 0x1840740000` on Bank 2) confirmed via `/sys/bus/pci/devices/0000:01:00.0/rom` exact readback of the `45,056 B` combined Option ROM (`13,824 B` Legacy BIOS + `31,232 B` UEFI x86_64).
- `BDMA : DDR2 to DDR2 ok`, 4 submission/completion queues (depth 256), 4 MSI-X vectors with `PCI_IRQ_AFFINITY`, `capabilities = 0x0fff` (including `CAP_DMA_64BIT` and `CAP_AEN`), `fw_dma_mask_bits = 40` (`DMA_BIT_MASK(40)` `< 1 TiB` avoiding PM8011's internal AXI/MSI windows at `0x100_0000_0000..0x1c0_0001_0000`), and `ECHO_DMA` up to 1 MiB with zero `DMAR`/`AER` errors.
- Runtime `LOAD_WCS` from `initrd` and autonomous Flash WCS (`wcs_rev2.bin`, CRC-32 `0x9abc28a7`), 8-PHY initialization, `scsi host0: pm8011_hba` registration (`max_lun = 256`), `PHY_CONTROL` (`disable`/`enable`/`hard-reset`/`link-reset`/`clear-counters`), `OP_ASYNC_EVENT` delivery including automatic re-arm across `controller_reset` (`aen_events: 0 -> 2` before reset, `2 -> 4` after reset), and runtime event logging in `log_ring`.
- Universal NOR CFI driver over flash window `0xb8000000` and `/dev/pm8011_hba0`: detected `00c2:22cb` (`MX29LV640EB`, CFI command set `0x0002`, 8192 KiB, 2 erase regions), `FLASH_INFO`, 56-sector writes to both banks (`0x410000..0x78ffff` and `0x010000..0x38ffff`) with byte-for-byte `FLASH_READ` verification, bidirectional `FLASH_SWITCH_BANK` (`1 <-> 2`), and `DB_EMERGENCY_SWITCH_BANK` (`emergency-switch-bank 2` → `fw_state=0x504d0002`, queues and `AEN` restored via `sysfs/controller_reset`).

**Not yet verified on hardware:**

- *PCIe, GSM, and Flash:* `Cold` PCIe initialization (reconstructed from ILA; PCIe capability list construction is not implemented); `Cold` GSM reset and full-depth ring edge case; physical DMA transfers with non-zero upper 32 address bits (`4 GiB <= IOVA < 1 TiB` under `DMA_BIT_MASK(40)` — under Intel VT-d `DMA-FQ`, `iommu-dma` allocated IOVA `< 4 GiB`, so a run with `iommu.forcedac=1` is still needed); Intel CFI command set (`0x0001`/`0x0003` with block unlock, unit-tested on mock only); empty handoff bank field edge case; `phy_present_mask` on boards other than P212.
- *SAS and SATA drive I/O:* PHYs start cleanly (defaulting to 1.5 and 3 Gbit/s until DFE receiver adaptation is implemented; 6 Gbit/s can be enabled via `PHY_CONTROL ENABLE`), but real SAS/SATA disk transfers are untested:
  - DFE adaptation events (events 9 and 30) are currently acknowledged without running an adaptation algorithm.
  - PHY register `+0x20a0` (stock value unknown; not written) and the second constant in `+0x30d4`.
  - Link timer `0x12c` and 2-second no-link PHY restart loop.
  - Big-endian SSP TASK tag byte order (confirmed from `aap2.mem` at `0x9c860120`, untested on a live SAS drive).
  - Accuracy of transferred-byte counters in IOST immediately after flush (`residual` calculation).
  - PHY halt and BDMA pause (`P+0x30c4` bit 9) under active disk load.
  - SMP request length encoding and response offset inside the frame.
  - Event opcode 6 slot return to rings `0x7b`/`0x7c`/`0x7d` based on `IOST+4[1:0]` (implemented from `aap2.mem` `0x8034b250`/`0x803477b8`).
  - Automatic NCQ error recovery (`READ LOG EXT 10h`, `ITCT+0x10`, flags `0x80800`) on a live SATA drive.

### 11.6. SAS and SATA Stack

| Module (`sas::*`) | Responsibility |
|---|---|
| `wcs` | Microcode validation: ASIC rev B or C, exact 2048 B length, non-placeholder |
| `itct`, `iost` | Device and command table entries, generation-tagged handle allocation |
| `sgl` | Host SGL validation and BST pointers |
| `frame` | SSP, STP, and SMP command slots, IDENTIFY frames, IMQ events, RX frames, NCQ log parsing |
| `phy` | PHY state machine, `PHY_INFO` entry formatting, `SasHw` hardware trait |
| `transport` | `SasTransport`: implements the six drive protocol commands (`protocol.md` §7.4–7.9) |
| `deferred` | `DeferredTransport`: waits for `LOAD_WCS` before initializing the SAS hardware |

```text
submit: validate fields -> SGL in DDR2 + BST -> IOST entry -> frame slot -> ring 0x50 + PHY
poll:   IMQ events -> match IOST tag -> copy response/sense to host -> post CQE
        every 1 ms: poll link state, check command timeouts, retry pending halts
```

Design notes:

- **One PHY = one port = one device (direct-attach 8-PHY only).** Wide ports and SAS expanders (including the **P812** onboard expander and ProLiant expander backplanes paired with **P410i**) are not yet supported.
- **`itct_handle` starts at 8** and wraps sequentially, so a replaced or reset drive receives a fresh handle.
- **Stale events** are filtered by the generation counter encoded in the IOST tag.
- **Transfer errors restart the PHY.** Only after the PHY halts can the firmware guarantee no in-flight DMA touches host memory. The faulting command completes with `DMA_ERROR` (`detail` carries the event opcode in bits `[31:28]` and hardware status); other in-flight commands on that PHY complete with `ABORTED`.
- **`PHY_CONTROL` and `SSP_TMF`** complete strictly *after* all aborted commands have posted their `ABORTED` CQEs. If the PHY fails to stop, `PHY_CONTROL` returns `TIMEOUT` while the firmware continues retrying the halt.
- **NCQ error recovery:** With `READ_LOG_EXT_RECOVERY` set, the firmware automatically issues `READ LOG EXT` page `10h` (new commands receive `BUSY` while recovery runs). If recovery fails, the link resets and the faulting command completes with `DEVICE_ERROR`.
- **Resource exhaustion** (IOST slots, SGL buffers, frame slots) returns `BUSY`. SMP requests longer than 40 bytes return `UNSUPPORTED` (indirect SMP slot format is not yet implemented).

**WCS Microcode:** The PM8011 SAS block requires vendor microcode (`wcs_rev2.bin` for rev C, `wcs_rev1.bin` for rev B), which is proprietary and not distributed in this repository. Owners extract it from their own card's stock flash dump ([Flashing and Recovery](flashing-and-recovery.md#34-pm8011-hba)) and either embed it into their local 4 MiB bank image as an autonomous `PM8011WC` Flash WCS package at `+0x300000` (`pm8011-fwtool build-hba-image --with-wcs`, recommended for pre-OS BIOS/UEFI booting), supply it at runtime via `LOAD_WCS` (automatically handled by `pm8011_hba.ko` from `/lib/firmware/pm8011/`), or load it via JTAG at symbol `PM8011_WCS`. Without microcode, the log prints `SAS : waits for LOAD_WCS, no disks: no microcode was supplied`, disk capability bits remain cleared, and controller commands (`NOP`, `IDENTIFY_CONTROLLER`, `ECHO_DMA`, `FLASH_*`) still operate normally.

**SAS Address:** Firmware reads the board's factory 64-bit WWN from the ILA handoff block (`0xbc4fff80`, confirmed on live P212 to match stock HPE 6.64). If no WWN is supplied in the handoff block, it falls back to the locally administered address `0x3000000080110001` — do not attach two controllers using the fallback address to the same SAS expander.
