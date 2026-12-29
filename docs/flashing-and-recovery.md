# Flashing, Diagnostics, and Recovery Runbook

Hands-on operational guide for backing up flash, flashing `pm8011-hba` or `pm8011-boot`, debugging over BAR0/UART, and rolling back to stock HPE firmware on PM8011-based Smart Array boards:

| | P212 | P410i |
|---|---|---|
| Subsystem ID | `103c:3241` | `103c:3245` |
| Form factor | Removable PCIe card | Soldered to server motherboard |
| Role | Primary bench board — test everything here first | Only after full validation on P212 |
| Replacing bootblock (`ila-boot`) | Allowed after full backup & drill rollback (§1.6) | **Never** |
| Cost of bricking | Card goes on bench programmer | Server loses integrated controller; on-board flash rework required |

> **CRITICAL — `vfio-pci` Bus Reset & `D3hot` Host Lockup Warning:**
> On certain Intel Xeon E5 / X99 PCIe Root Ports (e.g., `8086:6f02`), opening a PM8011 card via `vfio-pci` immediately freezes the host hard — requiring a full AC power removal (a warm reboot does not recover it). See §4.2 for root cause and safe alternatives. For diagnostics and emergency bank switching, **do not use `vfio-pci`**: use `pm8011-vfio bar0` or the native kernel driver `pm8011_hba.ko` (`pm8011-vfio drv`).

**Verified on P212 hardware (`0.2.0`):** The full programmer-less software chain has been verified on P212 (`103c:3241`) across both **Bank 1 and Bank 2**: Macronix `MX29LV640EBTI-70G` parallel NOR flash (`00c2:22cb`, 8 MiB, dual 4 MiB banks), verified 8 MiB BMIC dump and bank-2 flashing via stock firmware, booting release `pm8011-hba 0.2.0` (protocol `1.2`, `CAP_DMA_64BIT`, `CAP_AEN`, autonomous Flash WCS `PM8011WC` @ `0x300000`, active-bank `ExpROM` with `45,056 B` combined Legacy+UEFI x64 Option ROM) from both banks via stock ILA `02.31`, automatic DKMS `0.2.0` driver binding from `initrd` ahead of `hpsa` (`softdep hpsa pre: pm8011_hba`, `/usr/share/initramfs-tools/hooks/pm8011-hba`, `fw_dma_mask_bits=40`), `wcs_rev2.bin` microcode loading (from flash or `initrd`), live NOR CFI flashing and bidirectional bank switching via `/dev/pm8011_hba0`, `emergency-switch-bank` with queue and `AEN` recovery via `sysfs/controller_reset`, and programmer-less rollback via ZMR mode (removing the DDR2 cache DIMM, §5.1). UART and JTAG test pads are unpopulated on P212 and have not yet been mapped.

## 0. Known Hardware Facts vs. Open Items

Never replace an unverified item with an assumption before performing an irreversible step.

### Confirmed on P212 Hardware

| Item | Verified Detail |
|---|---|
| Flash IC | Macronix `MX29LV640EBTI-70G`: parallel NOR, 8 MiB, 4M×16, 3.0 V (2.7–3.6 V), Bottom Boot, TSOP-48 package |
| Incompatible programmers | CH341A, SOIC-8 clips, `flashrom` SPI programmers — this chip is **parallel NOR, not SPI** |
| Required programmer | Universal programmer with TSOP-48 adapter and explicit 3.3 V support for `MX29LV640EB` |
| Bank layout | Bank 1: `0x000000..0x3fffff`; Bank 2: `0x400000..0x7fffff`; bank selector byte at `0x400000` |
| Software flash access | Stock BMIC (`bmic-dump`/`bmic-flash`) over `/dev/sg*`, and `pm8011-hba` NOR CFI (`drv /dev/pm8011_hba0 flash-*`, `emergency-switch-bank`) — read, write, and bank switch verified on both banks |
| Custom ELF via stock ILA | Stock ILA `02.31` validates CRC-32/BZIP2 and boots `pm8011-hba` from either bank |

### Not Yet Verified on Hardware

| Open Item | Blocked Action |
|---|---|
| Flash IC & bank layout on **P410i** | Flashing P410i or selecting a P410i programmer |
| Whether ILA always executes from bank 1 (indicated by disassembly) | Treating bank 2 as protection against a corrupted bootblock |
| Physical UART and JTAG pinouts and logic voltage levels | Connecting UART/JTAG adapters or running `ila-payload` via JTAG |
| SEEPROM and NVRAM contents/sizes (not included in NOR flash dumps) | Treating a NOR dump as a 100% complete board backup |
| Existence and polarity of GPIO 0..7 POST LEDs | Relying solely on LED POST codes |

PCI address `0000:01:00.0` in commands below is an example. Locate your controller first:

```sh
lspci -nn -d 103c:323a
```

## 1. Zero-Risk Backup Protocol

**Do not write a single byte to flash until all of §1.1–§1.5 are complete.** The first write on a bench card should be a rollback drill (§1.6) writing the card's own stock dump back to confirm the recovery path.

### 1.1. Board Preparation

1. Capture baseline state before making any changes:
   ```sh
   lspci -nn -vv -s 01:00.0
   sudo sg_inq /dev/sg0
   ```
   Photograph the PCB and chip markings.
2. Verify programmer compatibility with the exact flash IC marking (TSOP-48 for P212; inspect markings first on P410i).
3. For software BMIC backup/flashing (§1.2, §4.1), leave the card installed in the host under `hpsa`.
4. For external programmer work: cleanly shut down the host so controller write cache flushes, disconnect AC power, wait for capacitors to discharge, disconnect all drives and the cache battery/capacitor module. On servers with P410i, disconnect **both** power supplies (standby power stays active) and confirm 0 V on flash VCC before connecting a programmer. Back up and physically disconnect any drives containing important data.

### 1.2. Two Independent Full Dumps

**Via stock firmware (BMIC, read-only):** Keep the card under `hpsa`. Find the controller's `/dev/sg*` device with `sudo sg_map -i` or `lsscsi -g` (choose the controller entry, not a disk):

```sh
sudo driver/vfio/target/release/pm8011-vfio bmic-dump /dev/sg0 dump-a.bin
sudo driver/vfio/target/release/pm8011-vfio bmic-dump /dev/sg0 dump-b.bin
```

`bmic-dump` always outputs bank 1 followed by bank 2 (`8388608` bytes), printing SHA-256, selector state, and bank status. Ideally take the second dump after a cold power cycle.

**Via external programmer:** Required if the card no longer boots, and recommended to validate your programmer setup. Read the full 8 MiB (`8388608` bytes), **reseat the chip in the adapter**, and read a second time. Do not power on the board between reads (stock firmware can write to flash during boot). Verify byte order per §1.3: offset `0x010000` must read `SANDMAN`, not byte-swapped `ASDNAM`.

Verify both dumps match identically:

```sh
stat -c '%s %n' dump-a.bin dump-b.bin
sha256sum dump-a.bin dump-b.bin
cmp dump-a.bin dump-b.bin
```

Both files must be exactly `8388608` bytes with identical SHA-256 and silent `cmp`. If they differ, **stop** and fix contact/power issues. Never pick "the better-looking dump." If both BMIC and programmer dumps exist, compare them against each other.

### 1.3. Dump Validation

Build `pm8011-fwtool` (§3.1) and inspect both banks:

```sh
pm8011-fwtool inspect dump-a.bin
pm8011-fwtool diff dump-a.bin
pm8011-fwtool extract-bank dump-a.bin 1 bank1.bin
pm8011-fwtool verify bank1.bin
pm8011-fwtool extract-bank dump-a.bin 2 bank2.bin
pm8011-fwtool verify bank2.bin
```

| Check | Expected (Pass) | Action on Failure |
|---|---|---|
| Selector `@ 0x400000` | `0x01` or `0x02` (`0x00`/`0xff` also possible; record value) | Informational |
| Banks | Bank 1 = full firmware image; Bank 2 = image without ILA, full image, or erased | Both invalid → bad read, byte-swap, or unknown layout; **stop** |
| ILA checksum | `0x00` on Bank 1 (and Bank 2 if populated) | Non-zero → **stop** |
| `boot_cfg` | Device `103c:323a`, BAR0 `0x001fffff`, BAR2 `0x00000fff`, ExpROM `0x0007ffff`, 3 ILA slots | Mismatch → **stop** |
| Option ROM | At `0x340000`, x86 Legacy `103c:323a` and EFI `103c:3230` | Missing/corrupt → **stop** |
| `verify` | All `[OK  ]`, exit code `0` | Any `[FAIL]` → **stop** |

**Bank 2 without ILA is normal.** Both stock firmware updates and `FLASH_WRITE_SECTOR` write only `0x410000..0x78ffff`, leaving the bank selector in `0x400000..0x40ffff`. `extract-bank dump-a.bin 2 bank2.bin` reconstructs a valid 4 MiB image by combining bank 1's ILA with bank 2's payload without modifying checksummed regions.

**Board model note:** `inspect` displays the subsystem ID from flash `boot_cfg`, which in HPE's unified 6.64 image is `103c:3241` (P212) even on a P410i — ILA overrides it at boot ([Architecture §10](architecture.md#10-board-profiles)). Trust `lspci -nn -v` from §1.1 as the authoritative board identity.

Reference hashes for stock HPE 6.64 on P212:

- Untouched Bank 1 image SHA-256: `f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286` (bytes `0x390000..0x3fffff` are not rewritten during updates and may vary per board).
- Extracted `option_rom.bin` (`pm8011-fwtool extract bank1.bin bank1-files`) SHA-256: `8b85e7e4d16b471deaf8ec11122e317d0067aee02ce0df1839dc32d3ef81676b` (can be cross-checked against PCI Expansion ROM).

### 1.4. Extracting SAS WCS Microcode

The PM8011 SAS block requires vendor WCS microcode for disk access. Because it is proprietary HPE data, it is not included in this repository — extract it from your own verified dump:

```sh
pm8011-fwtool extract-wcs bank1.bin wcs-bank1
```

This writes `wcs_rev1.bin` (ASIC rev B) and `wcs_rev2.bin` (ASIC rev C, including P212). On HPE 6.64, verify the printed SHA-256 digests:

| File | Expected SHA-256 (HPE 6.64) |
|---|---|
| `wcs_rev1.bin` | `0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534` |
| `wcs_rev2.bin` | `0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a` |

Do not use extracted tables from a different stock firmware version without independently verifying the pointer offsets.

### 1.5. Archiving Backups

```sh
sha256sum dump-a.bin dump-b.bin bank1.bin bank2.bin wcs-bank1/wcs_rev1.bin wcs-bank1/wcs_rev2.bin > SHA256SUMS
```

Store `dump-a.bin`, `dump-b.bin`, `bank1.bin`, `bank2.bin`, `wcs_rev*.bin`, `inspect`/`verify` logs, `SHA256SUMS`, photos, and §1.1 outputs in **at least two copies off the test host** (at least one on separate media) and verify each copy with `sha256sum -c SHA256SUMS`. Note in your archive that SEEPROM and NVRAM are separate from NOR flash and not included in the dump. Never commit binary dumps or WCS files to git.

### 1.6. Rollback Drill

Before flashing custom firmware on a P212, prove your recovery path by flashing back your own stock dump and passing the checklist in §5.4:

- **External TSOP-48 programmer:** The only path that recovers a corrupted or replaced ILA bootblock.
- **BMIC drill:** Flash your own `bank1.bin` via `pm8011-vfio bmic-flash` (§4.1); after a cold reboot, confirm stock firmware boots from the newly written bank.

### 1.7. Special Restrictions for P410i (Soldered)

1. **Never flash `ila-boot` or modify the first 64 KiB** until the entire workflow has been proven on P212. `patch-bootblock` prints a warning if the image's `boot_cfg` identifies an embedded controller (P410i), *but* the unified HPE 6.64 image carries `103c:3241` (P212) in flash `boot_cfg` — never rely solely on that warning.
2. **Test `ila-payload` via JTAG first** if JTAG is available (lives only in DDR2; power cycle restores stock).
3. **Bank 2 is not an automatic fallback sandbox:** its first byte is the selector. ILA falls back to bank 1 automatically only on checksum failure, not if a valid payload hangs ([`stock-6.64-layout.md`](../re/firmware-layout/stock-6.64-layout.md) §3.5).
4. **`--allow-embedded` safety guard enforced on all flash commands:** `bmic-flash`, `flash-update-inactive`, and `flash-switch-bank` all check the controller's PCI subsystem ID via sysfs (plus SCSI `INQUIRY` for `bmic-flash`) and refuse to write or switch banks on an embedded controller (`P410i`, `P711m`, `P712m`) unless `--allow-embedded` is explicitly passed. Do not pass `--allow-embedded` until a full verified 8 MiB dump of *that specific P410i* is archived off-host and all preconditions below are satisfied.
5. **Confirm dual-bank layout and NOR sector geometry (`<= 64 KiB`):** On *that specific P410i*, verify from the full dump and CFI discovery that the writable flash region (`0x010000..0x800000`) has uniform or sub-divided erase sectors **`<= 64 KiB`** — do not assume P212's Macronix NOR geometry applies unchanged.
6. **FFR mode & soldered onboard DDR2 warning (no ZMR fallback):** `ila-payload` / `pm8011-hba` require `>= 256 MiB` DDR2 (ZMR mode leaves DDR2 uninitialized). **Critical:** On ProLiant servers where the P410i's 256 MiB DDR2 is **soldered directly onto the system board** (no removable DIMM), programmer-less ZMR fallback (§5.1) is **physically impossible** — an external programmer is the only recovery path if both banks fail.
7. **Update stock firmware to HPE `6.64` (`ILA 02.31`) first:** Before dumping and building an HBA image for P410i, update stock firmware to **HPE `6.64` (`ILA 02.31`)** so `build-hba-image --with-wcs` matches the verified `KNOWN_WCS` SHA-256 digests and ILA `02.31` ELF/handoff behavior.
8. **Direct-attach backplane only (no SAS expanders yet):** `pm8011-hba` currently supports direct-attach 8-PHY backplanes only. ProLiant servers with SAS expander backplanes behind a P410i (as well as P812's onboard expander) are **not supported yet**.

## 2. UART Console, POST LEDs, and Scratchpad Diagnostics

### 2.1. Serial Console Connection (`57600 8N1`)

| Parameter | Value | Source |
|---|---|---|
| Baud & framing | `57600 8N1` | Divisor `0x44` from 62.5 MHz ([`pm8011-memory-uart-boot.md`](../re/registers/pm8011-memory-uart-boot.md)) |
| Ports | UART0 `0xbf891400`, UART1 `0xbf891800` (output goes to both; echo on UART0 only) | Same |
| Signal levels | Expected 3.3 V TTL (**verify with multimeter before connecting**) | — |

1. Locate GND with continuity test while powered off.
2. Power on **without** a USB-UART adapter attached and measure candidate pads relative to GND (idle TX sits high and toggles during boot).
3. Confirm ~3.3 V logic (use a level shifter for 1.8 V / 2.5 V; never attach a TTL adapter to ±5 V or higher).
4. Connect only GND and board TX → adapter RX first. **Never connect adapter VCC.**

Connect with `picocom` or `minicom` *before* powering on the board (the startup banner prints once):

```sh
picocom -b 57600 --databits 8 --parity n --stopbits 1 -g uart-capture.log /dev/ttyUSB0
# or:
minicom -D /dev/ttyUSB0 -b 57600
```

Expected output:

| Binary | Startup Banner | Ready Line |
|---|---|---|
| `ila-boot` | `=== pm8011-boot (Rust bare-metal / PM8011 MIPS32r2 LE) ===` | `BOOT OK - idle shell / heartbeat` |
| `ila-payload` | `=== pm8011-boot [ila-payload] ===` | `PAYLOAD OK - idle shell / heartbeat` |
| `pm8011-hba` | `=== pm8011-hba ===` | `HBA     : the host interface is open` (no UART heartbeat) |

Note: Stock ILA output may be muted by a SEEPROM flag, or run at ~62,660 baud if the CPU clock is 667 MHz.

### 2.2. GPIO POST Codes

Written to GPIO 0..7 (LSB = GPIO 0). Because LED polarity is unconfirmed, both normal and inverted readings are listed. The displayed code is the last *completed* stage.

| Code | Inverted | Meaning | If Hung Here, Check |
|---|---|---|---|
| `0x01` | `0xfe` | GPIO configured, stack active | MBIC windows, exception vectors |
| `0x02` | `0xfd` | MBIC & vectors ready | TWI (`ila-boot`) or UART (`ila-payload` / `pm8011-hba`) |
| `0x03` | `0xfc` | TWI0 & TWI1 enabled | UART initialization |
| `0x04` | `0xfb` | UART0 & UART1 configured | Printing, chip ID, SEEPROM read |
| `0x05` | `0xfa` | DDR2 initialization started | SPD, DDR2, or timer test |
| `0x06` | `0xf9` | Boot complete | Normal for `pm8011-boot`; in `pm8011-hba`, set *before* PCIe/BDMA (check UART and `BAR0+0xB0`) |
| `0xe0` | `0x1f` | Early exception before vectors (`ila-boot` only) | Earliest startup |
| `0xe1` | `0x1e` | Unhandled CPU exception | `EXCEPTION`, `Cause`, `EPC`, `BadVAddr` on UART / log ring |
| `0xe2` | `0x1d` | Rust panic | `PANIC:` on UART / log ring |

`ila-boot` progresses `01 → 02 → 03 → 04 → 05 → 06`; `ila-payload` and `pm8011-hba` progress `02 → 04 → 06`. Stock ILA outputs its own unrelated codes on the same pins.

### 2.3. Scratchpad (`BAR0+0xB0`)

| Value | Writer | Meaning |
|---|---|---|
| `0x009f00e0`, `0x009f00e1`, `0x009f00e2` | `pm8011-boot` / `pm8011-hba` | Fatal POST code (`e0`/`e1`/`e2`) |
| `0x009f00xx`, `0x00c000xx` (other `xx`) | Stock ILA | HPE bootloader fault at stage `xx` |
| `0xffff0000` | Stock FW | Stock firmware ready |
| `code << 16 \| detail` (other) | Stock FW | Stock firmware lockup |
| `0x504d0001` / `0x504d0002` / `0x504d0003` | `pm8011-hba` | `BOOTING` / `READY` / `RUNNING` |
| `0x504de010` / `0x504de011` / `0x504de012` | `pm8011-hba` | `FAULT`: SQE read / CQE write / IRQ write failed |
| `0x504de013` | `pm8011-hba` | `FAULT`: BDMA or PHY failed to halt on reset; recover via `emergency-switch-bank` (§4.1) |
| `0xffffffff` | None | Card not responding on PCIe |

Note: `ila-boot` does not bring up PCIe, so the card will not appear in `lspci` in that mode — use UART, GPIO, or JTAG. When the card *is* visible in `lspci`, read `BAR0+0xB0` and the firmware log ring safely without `vfio-pci` via `pm8011-vfio bar0 0000:01:00.0 probe` and `read-log`.

### 2.4. Symptom Triage

| UART | LEDs | In `lspci` | Next Step |
|---|---|---|---|
| Silent | Static | No | Check power; verify flash readback against image; if identical, code failed to boot → roll back (§5) |
| Silent | `06` | Any | Firmware is running; debug UART wiring, logic voltage, or baud rate |
| Silent | `03` | No | Hung in UART initialization |
| `EXCEPTION` / `PANIC` | `e1` / `e2` | Any | Save UART/log output and matching unstripped ELF to symbolize `EPC` |
| Banner repeats | Loops | Any | Chip resetting — check power supply or hardware watchdog |
| `PCIe : no link` | `06` | No | `pm8011-hba` is running, PCIe link did not train |

## 3. Building Artifacts

Run from the repository root. Rust `1.100.1` (with `rust-src`) is pinned in the workspace `rust-toolchain.toml` files.

### 3.1. Host Tools (`pm8011-fwtool`)

```sh
cargo test --manifest-path tools/rust/Cargo.toml
cargo build --manifest-path tools/rust/Cargo.toml --release
tools/rust/target/release/pm8011-fwtool --help
```

In commands below, `pm8011-fwtool` refers to `tools/rust/target/release/pm8011-fwtool`. It never overwrites existing output files (exit codes: `0` success, `1` data/I/O error, `2` CLI error).

### 3.2. `ila-boot` (P212 Only)

```sh
mkdir -p firmware/out
cargo test --manifest-path firmware/Cargo.toml
RUSTC_BOOTSTRAP=1 cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-boot --release --target mipsel-unknown-none \
  -Z build-std=core -Z build-std-features=compiler-builtins-mem
cp firmware/target/mipsel-unknown-none/release/pm8011-boot firmware/out/pm8011-boot.elf
mipsel-linux-gnu-objcopy -O binary firmware/out/pm8011-boot.elf firmware/out/pm8011-boot.bin
stat -c '%s' firmware/out/pm8011-boot.bin   # must be 1..65536 bytes
```

Patch into bank 1 from **your own dump** and assemble an 8 MiB image preserving bank 2:

```sh
pm8011-fwtool patch-bootblock bank1.bin firmware/out/pm8011-boot.bin bank1-ila-boot.bin
cmp -l --ignore-initial=65536 bank1.bin bank1-ila-boot.bin
cat bank1-ila-boot.bin bank2.bin > p212-ila-boot-8mib.bin
stat -c '%s' p212-ila-boot-8mib.bin         # must be 8388608
tail -c 4194304 p212-ila-boot-8mib.bin | cmp - bank2.bin
sha256sum p212-ila-boot-8mib.bin
```

`cmp` after `patch-bootblock` should be silent (or differ only at byte `0x38ffff`, reported as offset `3670016`, if the checksum byte was adjusted). Note that `inspect`/`verify` will no longer recognize `bank1-ila-boot.bin` as a stock image because ILA was replaced.

### 3.3. `ila-payload` (P212 and P410i)

```sh
cargo test --manifest-path firmware/Cargo.toml -p pm8011-boot --features ila-payload
RUSTC_BOOTSTRAP=1 cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-boot --features ila-payload --release --target mipsel-unknown-none \
  -Z build-std=core -Z build-std-features=compiler-builtins-mem
cp firmware/target/mipsel-unknown-none/release/pm8011-boot firmware/out/pm8011-payload.elf
```

### 3.4. `pm8011-hba`

```sh
RUSTC_BOOTSTRAP=1 RUSTFLAGS="-Zunstable-options -Cpanic=immediate-abort" \
  cargo build --manifest-path firmware/Cargo.toml \
  -p pm8011-hba --release --target mipsel-unknown-none \
  -Z build-std=core,compiler_builtins -Z build-std-features=compiler-builtins-mem
cp firmware/target/mipsel-unknown-none/release/pm8011-hba firmware/out/pm8011-hba.elf
mipsel-linux-gnu-strip -o firmware/out/pm8011-hba.stripped.elf firmware/out/pm8011-hba.elf
pm8011-fwtool check-elf firmware/out/pm8011-hba.stripped.elf
```

`-Zunstable-options -Cpanic=immediate-abort` strips panic formatting (`core::fmt`) and produces a compressed `aap1.mem` slot of ~`52.5 KiB` (`52,540 B` out of `65,007 B`, ~`12.5 KiB` headroom). Pass `--features embedded-wcs` (disabled by default) only when loading WCS into symbol `PM8011_WCS` via a JTAG debugger. Always keep the unstripped `pm8011-hba.elf` alongside every flashed image to decode any `EPC` addresses.

**Supplying WCS microcode for disk support:** Extract `wcs_rev2.bin` (rev C) or `wcs_rev1.bin` (rev B) from your own dump (§1.4) and deliver it via one of:

- **Autonomous Flash WCS (`PM8011WC` @ `0x300000`, recommended for Legacy BIOS / UEFI OS boot):** Build the 4 MiB HBA image with `--with-wcs` (and `--option-rom dist/pm8011-option-rom.bin`, see §4.1). `pm8011-hba` loads and CRC-32-verifies WCS directly from the active NOR bank before BIOS/UEFI Option ROM execution, so `/lib/firmware/pm8011/` is not required at runtime.
- **Linux kernel driver + DKMS:** If Flash WCS is not embedded, place the file at `/lib/firmware/pm8011/wcs_rev2.bin` (or `wcs_rev1.bin`). `pm8011_hba.ko` loads it automatically on probe, and installing the DKMS package (`pm8011-hba-dkms`) installs `/usr/share/initramfs-tools/hooks/pm8011-hba` to automatically bundle `/lib/firmware/pm8011/wcs_rev*.bin` into `initrd` on `update-initramfs -u`.
- **Via driver char device:** `sudo pm8011-vfio drv /dev/pm8011_hba0 load-wcs wcs-bank1/wcs_rev2.bin`
- **Via VFIO (only on hosts confirmed safe for bus reset, §4.2):** `pm8011-vfio <group> 0000:01:00.0 load-wcs wcs-bank1/wcs_rev2.bin --allow-bus-reset`
- **Via JTAG/GDB (requires `--features embedded-wcs`) before jumping to `0x80180000`:**
  ```text
  load
  restore wcs-bank1/wcs_rev2.bin binary &PM8011_WCS
  ```

On success, the firmware log prints `SAS : microcode from flash ...` (when loaded from `PM8011WC`) or `SAS : microcode with CRC-32 ...` (for HPE 6.64 `wcs_rev2.bin`, `0x9abc28a7`). Without WCS, the controller still runs `NOP`, `IDENTIFY_CONTROLLER`, `ECHO_DMA`, and `FLASH_*`, while drive commands return `UNSUPPORTED`.

### 3.5. Linux Kernel Module and DKMS

Requires Linux kernel headers (kernels **6.1–7.0+** supported; tested on Linux 6.12):

```sh
make -C driver/linux test
make -C driver/linux WERROR=1 modules KDIR=/lib/modules/$(uname -r)/build
```

Produces `driver/linux/pm8011_hba.ko`.

For persistent installation with automatic rebuilds on kernel upgrades (`Recommends: linux-headers-amd64 | linux-headers-generic | proxmox-default-headers | pve-headers`), `softdep hpsa pre: pm8011_hba` (so `pm8011_hba` binds to HBA-flashed cards ahead of `hpsa` without blacklisting `hpsa` for co-installed stock Smart Array controllers), and the initramfs hook `/usr/share/initramfs-tools/hooks/pm8011-hba` that bundles `wcs_rev*.bin` into `initrd`, build and install the DKMS package (see [`packaging/README.md`](../packaging/README.md)):

```sh
bash packaging/build-dkms.sh --version 0.2.0 --out dist
sudo dpkg -i dist/pm8011-hba-dkms_0.2.0_all.deb
```

### 3.6. `pm8011-vfio` Userspace CLI

```sh
cargo build --manifest-path driver/vfio/Cargo.toml --release
```

Produces `driver/vfio/target/release/pm8011-vfio`. See [`driver/README.md`](../driver/README.md) for all subcommands (`bar0`, `drv`, `bmic-dump`, `bmic-flash`, and VFIO mode).

### 3.7. Build Traceability

For every image flashed to hardware, record `git rev-parse HEAD` (from a clean tree), the image SHA-256, and archive the matching unstripped ELF.

## 4. Flashing, Running, and Debugging

### 4.1. Flashing and Running Firmware on the Card

| | `ila-boot` (P212 only) | `ila-payload` / `pm8011-hba` via JTAG |
|---|---|---|
| Flash modified | First 64 KiB | None (runs in DDR2) |
| Prerequisites | Full §1 including programmer rollback drill | Mapped JTAG, ILA in FFR mode |
| Launch | Flash `p212-ila-boot-8mib.bin` on programmer, verify readback SHA-256, power on | Load ELF, flush D-cache, invalidate I-cache, jump to `0x80180000` on core 2 |
| Rollback | §5 (external programmer) | Power cycle |

#### Flashing `pm8011-hba` via Stock ILA (P212, No JTAG Required)

Build a boot-capable 4 MiB HBA image from **your own** `bank1.bin` (keeping the ILA bootblock byte-identical) with `--with-wcs` (extracts WCS from `bank1.bin` into the autonomous `PM8011WC` package at `+0x300000`) and `--option-rom` (embeds the combined Legacy BIOS + UEFI x86_64 Option ROM):

```sh
pm8011-fwtool build-hba-image bank1.bin firmware/out/pm8011-hba.stripped.elf pm8011-hba-image.bin \
  --with-wcs --option-rom dist/pm8011-option-rom.bin
pm8011-fwtool verify pm8011-hba-image.bin
cmp -n 65536 bank1.bin pm8011-hba-image.bin
```

`verify` must exit `0` and `cmp` must be silent.

> **`KNOWN_WCS` verification (`--allow-unknown-wcs`):** When `--with-wcs` is passed, `pm8011-fwtool` validates the extracted `wcs_rev1.bin` and `wcs_rev2.bin` SHA-256 digests against the known HPE `6.64` (`KNOWN_WCS`) table (§1.4) and refuses to embed unrecognized tables by default. Update stock firmware to HPE `6.64` first; pass `--allow-unknown-wcs` **only** if you have independently verified the WCS pointer offsets and table integrity for another stock firmware revision.

**Preconditions:** §1 completed with off-host backups; BMIC rollback drill (§1.6) passed; card under `hpsa` with no mounted volumes and stable AC power. Perform first bringup on a bench host with no drives attached.

Flash into the inactive bank via BMIC:

```sh
sudo driver/vfio/target/release/pm8011-vfio bmic-flash /dev/sg0 pm8011-hba-image.bin
```

- Takes up to 3 minutes. **Do not interrupt** (`Ctrl-C` leaves background activity paused and flash partially written).
- **Do not pass `--allow-ila-change`**: the ILA bootblock has no redundant copy.
- On embedded controllers (`P410i`, `P711m`, `P712m`), `bmic-flash` refuses to write unless `--allow-embedded` is passed (§1.7).
- Before rebooting (while stock firmware is still running), verify the written bank:

```sh
sudo driver/vfio/target/release/pm8011-vfio bmic-dump /dev/sg0 written.bin
cmp -i 4259840:65536 -n 3670016 written.bin pm8011-hba-image.bin   # if bank 2 was written (use 65536:65536 for bank 1)
cmp -n 65536 written.bin bank1.bin
```

Both `cmp` commands must be silent. If either fails, **do not reboot** until investigated. Once verified, perform a full power-off and power-on.

#### Managing Flash Once `pm8011-hba` Is Running

Because stock IOP is halted under `pm8011-hba`, BMIC over `/dev/sg*` is no longer active. Use one of the following paths:

**1. Native kernel module (`drv`, recommended when DMA works — verified on P212):**

With `pm8011_hba.ko` bound (`dmesg` shows `self-test passed`, `/dev/pm8011_hba0` exists):

```sh
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-info
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-read 0 0x800000 before.bin
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank 1              # switch back to valid stock bank (add --allow-embedded on P410i)
# or write a new image to the inactive bank and switch to it:
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive bank1.bin  # add --allow-embedded on P410i
```

Then power-cycle the host.

**2. BAR0 emergency bank switch (`bar0`, when DMA is broken — no `vfio-pci`, verified on P212):**

```sh
sudo pm8011-vfio bar0 0000:01:00.0 probe                   # verify EMERGENCY_BANK_SWITCH capability
sudo pm8011-vfio bar0 0000:01:00.0 read-log
sudo pm8011-vfio bar0 0000:01:00.0 emergency-switch-bank 1 # target bank with valid stock image
```

Then power-cycle (if switching banks while keeping the card online on the current boot, queues halt to `READY` `0x504d0002` and can be restarted cleanly via `echo 1 | sudo tee /sys/bus/pci/devices/0000:01:00.0/controller_reset`). If the tool reports an indeterminate selector state, retry *before* removing power. Does not work if firmware halted on a panic or CPU exception (`0x009f00e1`/`0x009f00e2`); in that case use ZMR recovery (§5.1) or an external programmer (§5.3).

**3. VFIO mode (only on hosts verified safe for bus reset, §4.2):**

```sh
pm8011-vfio <group> 0000:01:00.0 flash-info --allow-bus-reset
pm8011-vfio <group> 0000:01:00.0 flash-switch-bank 1 --allow-bus-reset
pm8011-vfio <group> 0000:01:00.0 flash-update-inactive bank1.bin --allow-bus-reset
```

### 4.2. Device Access: `bar0` and `vfio-pci` Warnings

**Always start diagnostics with `bar0`.** `probe`, `read-log`, and `emergency-switch-bank` map `/sys/bus/pci/devices/<bdf>/resource0` directly without `vfio-pci`, triggering neither a bus reset nor `D3hot`:

```sh
sudo pm8011-vfio bar0 0000:01:00.0 probe
```

#### Why `vfio-pci` Can Hard-Lock Certain Hosts (SBR & `D3hot`)

On certain Intel Xeon E5 / X99 PCIe Root Ports (e.g., `8086:6f02`), opening a PM8011 card through `vfio-pci` (or passing it to QEMU) causes an immediate hard system freeze requiring full AC power removal — even though the card itself works reliably under `hpsa`, `pm8011_hba.ko`, and `bar0` mode.

Root cause observed in `lspci -vv` and Linux 6.12 `vfio-pci-core.ko`:

| PCIe Capability | Value | Effect |
|---|---|---|
| `DevCap` | `FLReset-` | No PCIe Function Level Reset |
| `PMCSR` | `NoSoftRst+` | Exiting `D3hot` does not reset the function |
| `PM Cap` | `PME(D3hot-)` | No PME events from `D3hot` |
| `reset_method` | `bus` | Kernel falls back to Secondary Bus Reset (SBR) |

In Linux 6.12 `vfio-pci-core.ko`:

1. With `reset_method = bus`, both device open and close call `pci_try_reset_function()`, executing a Secondary Bus Reset.
2. **Clearing `reset_method` does NOT protect you:** `pci_try_reset_function()` returns `-ENOTTY`, but on close `vfio_pci_core_disable()` still calls `pci_reset_bus()` unconditionally (bypassing `reset_method`; only `PCI_DEV_FLAGS_NO_BUS_RESET` would stop it, which PM8011 does not have).
3. Unless `vfio-pci` is loaded with `disable_idle_d3=1` **before binding**, the kernel transitions the idle device into `D3hot` immediately on bind.

**Built-in `pm8011-vfio` safety guards:** Before opening `/dev/vfio`, `pm8011-vfio` refuses to run if `disable_idle_d3` is not `Y`/`1` (cannot be bypassed) or if `reset_method` is empty or contains `bus` (only bypassed with `--allow-bus-reset` on hosts known to tolerate SBR). Other VFIO tools such as QEMU do **not** have this guard.

#### Binding to `vfio-pci` (Only on SBR-Safe Hosts)

Verify no mounted filesystems live on the controller (`lsblk -o NAME,SIZE,TYPE,MOUNTPOINTS,HCTL`) and check IOMMU group isolation:

```sh
ls /sys/bus/pci/devices/0000:01:00.0/iommu_group/devices/
readlink /sys/bus/pci/devices/0000:01:00.0/iommu_group
```

Bind using `driver_override` (affects only this BDF, unlike `new_id`):

```sh
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers/hpsa/unbind
sudo modprobe vfio-pci disable_idle_d3=1
cat /sys/module/vfio_pci/parameters/disable_idle_d3   # MUST be Y before binding
echo vfio-pci | sudo tee /sys/bus/pci/devices/0000:01:00.0/driver_override
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers_probe
```

Note: A Secondary Bus Reset likely wipes any JTAG-loaded DDR2 payload, so load JTAG images *after* opening VFIO/VM.

Unbind and return to `hpsa`:

```sh
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers/vfio-pci/unbind
echo | sudo tee /sys/bus/pci/devices/0000:01:00.0/driver_override
sudo modprobe hpsa
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers_probe
```

### 4.3. Passing Through to a VM (SBR-Safe Hosts Only)

VM passthrough triggers the same `vfio-pci` bus reset (§4.2). On a host that tolerates SBR, pass the card to a KVM guest with `rombar=0` to hide the HPE Option ROM:

```text
-device vfio-pci,host=0000:01:00.0,rombar=0
```

In libvirt, use `<rom bar='off'/>` inside the `<hostdev>` element. Blacklist `hpsa` inside the guest (`/etc/modprobe.d/`) so it does not stall for 120 seconds waiting for stock firmware, locate the guest BDF via `lspci -nn -d 103c:323a`, and load `pm8011_hba.ko`:

```sh
sudo modprobe -a crc32 scsi_mod sd_mod
sudo insmod pm8011_hba.ko
sudo dmesg | grep pm8011_hba
```

### 4.4. Stock Card Protection Test

Run this check before flashing custom firmware to verify `pm8011_hba.ko` never touches a stock card. With stock firmware running and `hpsa` unbound:

```sh
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers/hpsa/unbind
sudo modprobe crc32
sudo insmod driver/linux/pm8011_hba.ko
sudo dmesg | grep pm8011_hba
ls -l /sys/bus/pci/devices/0000:01:00.0/driver
```

Expected: `dmesg` prints `stock or non-PM8011-HBA firmware detected, refusing probe (...)`, `insmod` succeeds (the module stays loaded), and no `driver` symlink exists (`probe` returned `-ENODEV` using read-only BAR0 accesses). Unload `pm8011_hba`, rebind `hpsa`, and verify §5.4:

```sh
sudo rmmod pm8011_hba
echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers/hpsa/bind
```

## 5. Recovery and Rollback to Stock

Always restore from **that specific board's own full dump** (never cross-flash another board's dump or a raw 4 MiB HPE package image when using a programmer).

| Current Card State | Recovery Method |
|---|---|
| Stock running, `/dev/sg*` responsive | `bmic-flash` with your `bank1.bin` (§4.1) |
| `pm8011-hba` running, DMA works | `pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank` (or `flash-update-inactive bank1.bin`), verified on P212 |
| `pm8011-hba` running, DMA broken, `EMERGENCY_BANK_SWITCH` present | `pm8011-vfio bar0 <bdf> emergency-switch-bank <bank>` (§4.1), verified on P212 (queues recoverable via `controller_reset`) |
| `pm8011-hba` unresponsive or lacking `EMERGENCY_BANK_SWITCH` (stock ILA intact) | Remove DDR2 DIMM to boot stock ZMR mode and flash via BMIC (§5.1, **verified on P212**) |
| `ila-boot` installed, corrupted ILA, or completely dead | External TSOP-48 parallel NOR programmer (§5.2–§5.3) |

### 5.1. Programmer-Less Recovery via ZMR Mode (P212 Verified)

When the removable 256 MiB DDR2 cache DIMM is pulled, stock ILA `02.31` enters ZMR mode (`mailbox[0] = 2`) and boots the untouched stock ZMR slots (`aap1_zmr.mem`, `aap2_zmr.mem`, and uncompressed IOP), which `build-hba-image` preserves. Under ZMR, `hpsa`, `/dev/sg0`, and `bmic-flash` work normally.

Preconditions: stock ILA `02.31` is intact (not overwritten by `ila-boot`), stock 6.64 ZMR slots are intact in the active bank, and the DDR2 module is removable (not tested on P410i).

1. Shut down, remove AC power, remove the card, and disconnect any cache battery/capacitor.
2. Remove the 256 MiB DDR2 DIMM, reinstall the card with **no drives attached**, and boot.
3. Verify `hpsa` binds and responds: `sudo sg_inq /dev/sg0`.
4. Flash stock `bank1.bin` from your backup into the inactive bank:
   ```sh
   sudo driver/vfio/target/release/pm8011-vfio bmic-flash /dev/sg0 bank1.bin
   ```
5. Verify with `bmic-dump` and `cmp` (§4.1). If verification fails, do not power off.
6. Power off, reinstall the DDR2 DIMM, power on, and complete the verification checklist (§5.4).

### 5.2. Programmer Recovery Preparation

1. Power down and prepare the board per §1.1.
2. Verify your backup archive: `sha256sum -c SHA256SUMS` (fall back to the second copy on mismatch).
3. Confirm the archive matches this exact board and `dump-a.bin` is `8388608` bytes.
4. Optionally dump the current flash contents to a separate file for post-mortem analysis before erasing.

### 5.3. Programmer Write and Independent Readback

Write the entire `dump-a.bin` (8 MiB) using the TSOP-48 adapter configured for `MX29LV640EB` (Bottom Boot — note `ET` has a different sector map!) with the same byte order used during backup (§1.2).

Do not rely solely on the programmer's built-in verify step: **reseat the IC in the adapter**, read it back to `readback.bin`, and compare *before* powering on the board:

```sh
cmp dump-a.bin readback.bin
sha256sum dump-a.bin readback.bin
```

If hashes differ, **do not apply power** — investigate and retry. Persistent mismatches at fixed addresses indicate write protection or flash wear (replace the IC with a fresh `MX29LV640EB` and program the dump). Reinstall the card with **no drives attached** for the first boot.

### 5.4. Recovery Verification Checklist

Substitute your board's PCI BDF, `hostN`, and `/dev/sgN`:

| # | Command | Expected Result |
|---|---|---|
| 1 | `lspci -nn -s 01:00.0` | `[103c:323a]`, `rev 01` |
| 2 | `lspci -nn -v -s 01:00.0` | Subsystem `[103c:3241]` (P212) or `[103c:3245]` (P410i) |
| 3 | `sudo lspci -vv -s 01:00.0` | Link speed and width match baseline (e.g., `5GT/s`, `x4` on P212) |
| 4 | `sudo modprobe hpsa && readlink /sys/bus/pci/devices/0000:01:00.0/driver` | Ends with `hpsa` (confirms `BAR0+0xB0 == 0xffff0000`) |
| 5 | `sudo journalctl -k -b \| grep -i hpsa` | Controller added with expected model, zero `lockup` messages |
| 6 | `cat /sys/class/scsi_host/host0/firmware_revision` | Matches baseline from §1.1 (e.g., `6.64`) |
| 7 | `cat /sys/class/scsi_host/host0/lockup_detected` | `ld=0` |
| 8 | `sudo sg_inq /dev/sg0` | Vendor `HP`, expected model, revision, and serial number from §1.1 |
| 9 | Re-check #7 after 5 minutes | Still `ld=0` |
| 10 | `sudo dmesg \| grep -iE 'aer\|dmar'` | No new PCIe AER or IOMMU errors |

Only after all 10 checks pass should production drives be reconnected (in their original bays on P410i). Verify logical volumes appear and mount read-only first; if the controller prompts to recreate an array, decline and power down immediately.
