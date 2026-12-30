# PM8011 (P212): Early ILA Boot, MMIO Map, UART, DDR2, and IRQs

Static analysis of stock HPE Smart Array P212 `firmware.bin` 6.64 (4 MiB, SHA-256 `f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286`), with hardware-confirmed behavior noted explicitly.

## 0. Conventions and Legend

- Addresses of the form `0xbfc0xxxx` refer to ILA `02.31`: file offset = `VMA - 0xbfc00000`.
- Addresses of the form `0xe00xxxxx` refer to the uncompressed IOP image: file offset = `VMA - 0xe0000000 + 0x0b0000`.
- `0xa0000000..0xbfffffff` (`kseg1`) is the uncached physical window: `phys = VMA & 0x1fffffff`.
- **Verification tags:**
  - `[verified]` — confirmed on live hardware.
  - `[static]` — directly observed in disassembly at the cited address.
  - `[inferred]` — deduced from multiple observations; may be refined.
  - `[unverified]` — not yet established; verify before relying on it.
- Block names (MBIC, BDMA, GSM, TWI, DMC) come from source paths embedded in firmware strings (`srchal\src\mbic\mbic.c`, `../src/bdma/bdma_init.c`, etc.). Register names are working labels (no public PM8011 datasheet is available).

## 1. Essentials for Bare-Metal Bring-Up

1. **UART0 = `0xbf891400`, UART1 = `0xbf891800`** (phys `0x1f891400` / `0x1f891800`), 16550-compatible, 4-byte register stride, 32-bit `lw`/`sw` accesses. Stock console divisor is `0x44`, 8N1 `[static]`.
2. UART reference clock is **62.5 MHz** at 500 MHz CPU clock, so divisor `0x44` yields **57600 8N1**, and `0x22` yields **115200 8N1**. The constant is stored at `fw 0x179df0` (§5.5) `[static]`.
3. All three cores start at `0xbfc00000`; each core identifies itself via `[0xbca00000] & 0x3ff` (`0`, `2`, `4`). Boot core is **core 2 (AAP1)**. Cores `0` and `4` wait until released `[static]`.
4. No separate UART enable, pinmux, or clock-gate sequence appears in ILA: before `uart_init`, ILA only touches GPIO, MBIC, and TWI `[static]`, so reset defaults and/or those three steps suffice `[inferred]`.
5. Before DDR initialization, SRAM at `0x9fc1xxxx..0x9fc2xxxx` is usable; DDR2 appears at phys `0x00000000` after §6 `[static]`.
6. Diagnostics without UART: POST code on GPIO 0..7 LEDs (`0xbfc00efc`) `[static]`.

## 2. ILA Execution Trace

### 2.1. Reset Vector `0xbfc00000`

| Address | Action |
|---|---|
| `0xbfc00000` | `DESAVE = $at` |
| `0xbfc00004..14` | If `Status` bit 19 (NMI) == 1 → branch to `0xbfc00d7c` |
| `0xbfc00024..` | `Status = 0x00400002` (BEV, EXL), `WatchLo = 0`, `WatchHi = 7`, `Cause = 0`, `Count = 0`, `Compare = 0xffffffff` |
| Next | Call `0xbfc00440` (crt0); on return, infinite loop at `0xbfc00070` |

`0xbfc00080..0xbfc0043c` is filled with `nop`: there are no exception handlers at `0x100`, `0x180`, `0x200`, `0x280`, `0x300`, `0x380`, or `0x400` `[static]`. Any exception while `BEV=1` slides through `nop`s into crt0, appearing like an ILA restart `[inferred]`. Custom bare-metal code should install proper vectors.

### 2.2. crt0 `0xbfc00440`

1. If `PRId[23:16] != 0` → `Config.K0 = 3` (`kseg0` cacheable), `0xbfc0047c..48c`; initializes caches (`0xbfc00648`) and TLB (`0xbfc0070c`).
2. `Cause`, `WatchLo`, `WatchHi = 0`; `Status |= 0xf1000000`, `&= 0xffff00fe`, `&= 0xfbffffff` (`0xbfc004c4..4fc`): all interrupts masked, `IE = 0`.
3. Per-core stack and `$gp` by Core ID (`0xbfc00528..`):

| Core ID | `.data` | `sp` | `gp` |
|---|---|---|---|
| 0 | `0x9fc26000` | `0x9fc2de30` | `0x9fc2e000` |
| 2 | `0x9c414000` | `0x9c41be30` | `0x9c41c000` |
| 4 | `0x9fc1d000` | `0x9fc24e30` | `0x9fc25000` |

4. Calls `0xbfc00920` (GHS `ind_crt0`): zeros `.bss`, unpacks `.data`, applies pointer fixups, then jumps to `main` at `0xbfc02774`.

**Cache initialization (`0xbfc00648`):** Geometry read from `Config1`: `line = 2 << L`, `sets = 64 << S`, `ways = A + 1`, base `0x80000000`. I$: `TagLo/TagHi = 0`, `cache 8` (Index Store Tag I). D$: also clears `TagLo/TagHi` select 2 = 0, `cache 9`.

**TLB initialization (`0xbfc0070c`),** only when `Config.MT == 1`: `MMUSize + 1` entries, `EntryLo0/1 = 0`, `PageMask = 0`, `Wired = 0`, `EntryHi = 0x80000000 + n * 0x4000`, `tlbwi`.

**Data unpacking:** GHS `cinfo` LZSS (4096-byte ring buffer, initial write index `0xfee`, LSB-first flags where `1` = literal, 2-byte back-reference with `length + 3`):

| Destination (core 4 link view) | Source | Size (method) |
|---|---|---|
| `0x9fc1d000` | `0x9fc0eada` | `0x44` = 68 B (direct copy, pointers) |
| `0x9fc24e30` | `0x9fc0eb1e` | 4 B (direct copy) |
| `0x9fc1d5d8` | `0x9fc0eb22` | `0x12a8` (4,776 B) → 10,776 B (GHS-LZSS) |

Tables: `.bss` at `fw 0x00e9d8`, `cinfo` at `fw 0x00ea20`, pointer fixup list starting at `fw 0x00ea44`. Each core gets its own `.data` copy; `0x9fc1dxxx` addresses below refer to the link-time copy (core 4).

### 2.3. NMI Handler `0xbfc00d7c`

1. If `[0xbca00118] != 0` → `jr` to that address. The uncompressed IOP image writes `0xe00b8870` there (`0xe00b8690`).
2. Otherwise on core 0, if `[0xbf800000]` bit 16 and `[0xbf811020]` bit 0 are set: `[0xbf81101c] |= 0x01000000` `[static]` (likely placing DDR into self-refresh for Flashlight backup power `[inferred]`).
3. Infinite loop at `0xbfc00dec`.

### 2.4. `main` `0xbfc02774`

Core 2 (AAP1):

| Step | Address | Action |
|---|---|---|
| 1 | `0xbfc064d8` | GPIO, LEDs; POST 2 |
| 2 | `0xbfc06c38` | MBIC: address windows, error reset (§4.1) |
| 3 | `0xbfc05a9c` | TWI0 and TWI1, divisor `0x27`; POST 3 |
| 4 | `0xbfc0425c` | Read `boot_cfg` from SEEPROM |
| 5 | `0xbfc02818..2858` | **UART0 and UART1** (§5); POST 4 |
| 6 | `0xbfc028a0` | Check `[0xbf800024] == 2` (rev C), else `ILA ONLY SUPPORTS SRC REV C` |
| 7 | `0xbfc028e0..` | GSM reset: `0xbf813040` bits 0..1, `0xbf800000` bits `0x28` |
| 8 | `0xbfc025c8` | PCIe PHY |
| 9 | `0xbfc01c90` | Image verification, DDR (`0xbfc023c0..2498`), PCIe, release cores and launch FW |

Cores 0 (IOP) and 4 (AAP2) branch to `0xbfc02a0c`: repeat `uart_init` and load their firmware via `0xbfc016b0`. Core-to-name mapping: `0xbfc014e8` prints `CHK AAP1 FW` / `CHK IOP FW` / `CHK AAP2 FW` for cores 2 / 0 / 4 `[static]`. Even-numbered IDs and MT ASE usage (§7.3) indicate two VPEs per core `[inferred]`.

Fatal error handler is `0xbfc00f78`, assert is `0xbfc00f4c` (`di`, print, spin). Fatal error codes are written to the host scratchpad `0xbf813360`: `0x9f0000 | LED` or `0xc00000 | LED` (`0xbfc01124..1150`).

### 2.5. Releasing Secondary Cores

`0xbfc01250` → `0xbfc0115c(cpu)`; mailboxes in shared SRAM live at `0xbc400400 + off` for core 2 and `0xbfc00400 + off` for cores 0 and 4 (`0xbfc00e40` read, `0xbfc00e9c` write):

```text
core 2:                                     target cpu (0xbfc012c4..1310):
  mailbox[0x18 - 2*cpu] = 1
  core_reg(cpu, 0x418, mask -1, value 0)    # clear all NMI sources
  core_reg(cpu, 0x004) bit0 = 1   -> release
  wait mailbox[0x14 - 2*cpu] == 0x11   <-   mailbox[0x14 - 2*cpu] = 0x11
  mailbox[0x18 - 2*cpu] = 2            ->   wait 2
  wait mailbox[0x14 - 2*cpu] == 0x12   <-   mailbox[0x14 - 2*cpu] = 0x12
```

Core 4 is released when `cfg[0x20]` bit 0 is set (`0xbfc04160`), core 0 when bit 1 is set (`0xbfc0417c`). Other mailbox words: `[0]` = mode (`2` = ZMR, `0` = FFR), `[4]` = image bank number, `[8]` = initstring address `[static]`.

`core_reg(cpu, offset, mask, value)` performs `(old & ~mask) | (value & mask)` (matching `0xbfc066a8`) `[inferred]`.

`core_reg` is called indirectly via `[0x9fc1d000] = 0x9fc071c8` (alongside `0x9fc07130`, `0x9fc072b4`, and direct calls to `0x9fc07344`, `0x9fc0ba44`). Those file offsets in `firmware.bin` land in the middle of other functions, so the executed code resides elsewhere (possibly an internal mask ROM) `[unverified]`. For custom firmware, releasing secondary cores likely writes bit 0 of `+0x004` in the target core's MBIC window (§4.1) `[inferred]`.

### 2.6. Firmware Launch `0xbfc016b0`

- Bank selector: byte `[0xb8400000]` (`1` or `2`). Integrity: additive byte sum of `0x98010000..+0x380000` (bank 2: `0x98410000`) mod 256 (`0xbfc015ac..15e0`). No cryptographic signature check `[static]`.
- FFR / core 0 XIP path: maps TLB `0xe0000000` (`0xbfc02c9c`), entry point BE32 from `[initstring + 0x1058]` (`0xbfc02c1c`).
- Otherwise: LZH (`0xbfc03cf0`) or ELF (`0xbfc03600`).
- Prints `Jumping to FW entry:` → releases secondary cores → `di` → `jalr entry` (`0xbfc018b0`).
- `initstring` is identified by `0xa55a9669` at offset `+1` (`0xbfc0d0a0`), file offset `0x280000`.

## 3. Memory Map

### 3.1. Physical Address Map

| Phys | Access | Role | Evidence |
|---|---|---|---|
| `0x00000000..` | `0x80000000` / `0xa0000000`, TLB `0x40000000` | DDR2; capacity from DIMM SPD | `0xbfc06b24`, §6 |
| `0x18000000..0x187fffff` | `0x98…` / `0xb8…` | 8 MiB NOR flash, two 4 MiB banks (`+0`, `+0x400000`) | `0xbfc01364..70` |
| `0x18a10000` | `0xb8a10000` | HR timer (core 0 view) | §7.1 |
| `0x1c400000..` | `0x9c4…` / `0xbc4…` (lower 1 MiB); `0x9c6…` (High-GSM Bank 2 `0x1c600000..0x1c67ffff` — **cached `kseg0` only**) | Shared SRAM (GSM), core 2 view | `0xbfc00e6c`; 6 stock images + live P212 |
| `0x1c810000`, `0x1fc10000` | `0xbc81…`, `0xbfc1…` | HR timer (core 4 and core 2 views) | `0xe00a19bc` |
| `0x1ca00000` | `0xbca00000` | MBIC: **local** core's own registers | §4.1 |
| `0x1f800000..0x1fbfffff` | `0xbf8…` | SoC peripherals | §4 |
| `0x1fc00000..` | `0x9fc…` / `0xbfc…` | Boot window, core local SRAM | §2.2 |

**NOR flash commands via `0xb8000000`:** Reading ID, CFI, or status requires a load-completion barrier (a data dependency on the loaded value followed by `sync`, e.g., `mips::complete_load`), plus a brief delay after each command write. Without these, a live P212 returned `00c2:4081` and `f800:4081` (where `f800` and `4081` are flash array data) instead of the chip ID `[verified]`; that the trailing `0xF0` reset write overtakes in-flight reads is `[inferred]`. See [`stock-6.64-layout.md`](../firmware-layout/stock-6.64-layout.md) §3.8 for the stock NOR driver.

### 3.2. TLB Entries

| VMA | Phys | Attributes | Setup |
|---|---|---|---|
| `0xe0000000..0xe011ffff` | `0x180b0000..0x181cffff` (bank 2: `+ 0x400000`) | `0x1b`: C=3, read-only, V, G | ILA `0xbfc02c9c`, 64 KiB pages, indices 0..8, `Wired = 9`; 9..31 invalid |
| `0x40000000..0x7fffffff` | `0x00000000..0x3fffffff` | `0x17`: C=2 (uncached), D, V, G | `0xe00a1944`, 256 MiB pages, `Wired = 2`; called from IOP init `0xe009fde0` |

Row 1 proves the uncompressed IOP file-offset formula in §0 `[static]`.

### 3.3. ILA → FW Handoff Block

`0xbc4fff80..0xbc4fffbc` (seen by cores 0 and 4 at `0xbfcfffxx`):

| Address | Contents |
|---|---|
| `0xbc4fff80` | Magic `0x5a0100ab` (`0xbfc02078`) |
| `0xbc4fff88`, `8c` | PCI ID (`0xbfc02118`, `2124`) |
| `0xbc4fff90`, `98`, `a0` | Written by ILA (`0xbfc02080`, `209c`, `20c4`); meaning `[unverified]` |
| `0xbc4fff94` | `initstring` address |
| `0xbc4fff9c` | Active image bank number |
| `0xbc4fffac`, `b4` | `boot_cfg` source flags |
| `0xbc4fffb8`, `bc` | Flashlight status |
| `0xbc4ff800` | Copy of `boot_cfg` (`0xbfc0cc08`); first 8 bytes are the board's SAS address (see below) |

**Board SAS address (`aap2.mem` 6.64)** `[static]`:

- `0x803213d0`, `0x803213fc` — buffer base: `0xbc4ff800` on core 2.
- `0x8032101c` — reads 8 bytes from buffer start, checks `(byte[0] & 0xf0) == 0x50` (NAA 5, IEEE Registered), and interprets them big-endian. On HPE Smart Array boards this has the form `50 01 43 80 xx xx xx xx` (`0x50014380xxxxxxxx`, HPE OUI).

ILA populates this buffer from SEEPROM. Our firmware (`pm8011-boot`, [`handoff.rs`](../../firmware/crates/pm8011-boot/src/handoff.rs)) reads it only if the magic at `0xbc4fff80` matches, and before GSM queue initialization (a GSM reset wipes the handoff block).

**`initstring`:** Firmware accepts only two flash locations from `0xbc4fff94` (`+0x280000` and `+0x680000`), verifying the signature `00 a5 5a 96 69` and falling back to `+0x280000`. GSM queue depths are read from the same block ([`pm8011-pcie-dma.md`](pm8011-pcie-dma.md) §4.3).

Also in SRAM: `0xbc400400` (core mailbox, §2.5), `0xbc410180` (temporary DDR-training exception handler, §6.3).

## 4. MMIO Windows

### 4.1. MBIC `0xbca00000`

`0xbca00000` maps the calling core's own MBIC registers. Other cores are visible at `0xbf860000` (core 0), `0xbf870000` (core 2), and `0xbf880000` (core 4) with identical offsets. Core 2's window (`0xbf870000`) is proven directly `[static]`: core 2 clears `+0x118/418/41c` in the other two windows while the other cores wait for `0xbf870118` to become non-zero (`0xe00b86b4..8734`, `iop 0x9fc4802c..480a0`, `aap1 0x9c61e6bc..e73c`, `aap2 0x9c86dd44..ddc4`). Core 0 vs. core 4 window assignment is `[inferred]` from core numbering order. ILA clears `+0x418/458` on all three during DDR training (`0xbfc09314..93a0`, `0xbfc09654..9698`).

| Offset | Function | Evidence |
|---|---|---|
| `+000` | `bits[9:0]` Core ID; FW sets `bits[19:16]` to 1 | `0xbfc00528`, `0xe00b8340..` |
| `+004` | bit 0 — release core; bit 1 cleared during init | `0xbfc0115c`, `0xbfc06c54`, `0xe009f024` |
| `+014..064`, `+074..088` | Address windows: `(limit, base, enable)` triples | See table below |
| `+0a4`, `ac` = `0x100`; `a8`, `b0` = `0` | Configuration; meaning `[unverified]` | `0xbfc06bd4..6c04`, `0xe009efa0..efdc` |
| `+0b4` = `0x1c0`, `+0b8` = `0` | AXI MSI trigger window address, hi / lo ([`pm8011-pcie-dma.md`](pm8011-pcie-dma.md) §6.2) | `0xbfc06bd4..6c04`, `0xe009efd8..efe4`, `aap1 0x9c6197dc`, `9800` |
| `+0c0` = `0x40000000`; `+0c8` = `0x200000` (core 0) | Configuration; meaning `[unverified]` | `0xbfc06ae8`, `6b00` |
| `+104` bit 0 | Enable address windows | `0xbfc06a74` |
| `+118` | NMI handler address | `0xbfc00d7c`, `0xe00b8768` |
| `+11c`, `198`, `19c`, `400` | Error state logged on fault; `19c` also read by exception handler | `0xbfc067e4..680c`, `0xe00a188c` |
| `+120`, `128` | Error masks: `0xfffff` → `0xff7ff`; `0xfffc0` | `0xbfc06cdc..6cfc` |
| `+124` | Error status (write to clear) | `0xbfc0223c..2244` |
| `+130..133` (bytes) | Event select for CP0 PerfCnt | `0xe00a8570` (`performance_counters.c`) |
| `+138` bit 0 | Set by IOP init (`0xe00a04b0`); meaning `[unverified]` | `0xe009dc0c` |
| `+140`, `144` | Timer prescaler and modes | §7.1 |
| `+180` | DMAXOR length (20-bit) | `0xbfc06d78`, `0xe009f51c` |
| `+184`, `188`, `18c`, `190` | DMAXOR addresses | `0xbfc06d80..6d98` |
| `+194` | DMAXOR command and status (poll bit 1, bit 9) | `0xbfc06d4c`, `6da8`, `6de4` |
| `+400..474` | Interrupt controller (CICINT) | §7.2 |
| `+4c8` | NMI source status, bit layout matches mask `+418` | `aap1 0x9c61e914` |

Address windows (values in 64 KiB physical address units, written to bits `31:16` of the `limit`/`base` registers, i.e. `unit << 16`, such as `0x1c670000` / `0x1c400000`; `0xbfc06950..6bc0`, `0xe009ecbc..ef84`):

| Offsets | Limit / Base | Target |
|---|---|---|
| `14/18/1c` | `0x1f67` / `0x1f40` | `[unverified]` |
| `20/24/28` | Core 2: `0x1c67` / `0x1c40`; others: `0x1fe7` / `0x1fc0` | Shared SRAM (GSM) |
| `2c/30/34` | `0x1fef` / `0x1fe8` | GSM hardware queues |
| `38/3c/40` | `0x1fbf` / `0x1f80` | Peripherals `0xbf8xxxxx` (including **UART**) |
| `44/48/4c` | `0x1fff` / `0x1ff0` | `[unverified]` |
| `50/54/58` | `0x1ca1` | Local MBIC |
| `5c/60/64` | `0x1bff` / `0x1800` | NOR flash, HR timer |
| `74/78/7c` | Limit `0x17ff`, base 0 (core 0: `0x0c00`) | DDR |
| `80/84/88` | Core 2: `0x1fdf` / `0x1fc0`; core 4: `0x1c9f` / `0x1c80` | Boot window, local memory |

### 4.2. SPC `0xbf800000` — Global Control

| Address | Function | Evidence |
|---|---|---|
| `0xbf800000` | Block resets: `0x87ff01ff` before DDR; bits 20, 21 = PCIe; `0x28` = GSM | `0xbfc08014`, `0xbfc025d8`, `0xbfc028e0` |
| `0xbf800008` | Strap pins; **bit 25 = UART console enable** when SEEPROM absent; also bits 0..9, 13, 14, 22..24, 26 | `0xbfc048a4..4940` |
| `0xbf800024` | Silicon revision: 0 = A, 1 = B, 2 = C | `0xbfc02258`, `0xe009a3c8` |
| `0xbf800028` | Read by GSM and BDMA; meaning `[unverified]` | `0xe009e1b4`, `0xe00ac898` |
| `0xbf8000b8` | `bits[1:0]` DDR clock select: 0 = tCK 5000 ps, 1 = ≤ 4000, 2 = ≤ 3000, 3 = ≤ 2500 | `0xbfc08138..50`, `0xbfc0b6d0` |

### 4.3. BDMA `0xbf810000` (Uncompressed IOP Code, `../src/bdma/`)

| Address | Access |
|---|---|
| `0xbf810004` | RMW during init, `0xe00abdc8..be08` |
| `0xbf810020`, `24`, `28`, `2c`, `30`, `34`, `38` | Init, `0xe00abe1c..be60` |
| `0xbf81003c` | BST/SG cache flush command, `0xe009d930` (`bdma_api.c`) |
| `0xbf810070`, `a8` | Interrupts, `0xe00ac800..c8d8` |
| `0xbf810088`, `94`, `a0` | Init, `0xe00abf50..bf6c` |
| `0xbf810100`, `108`, `200` | Arbitration groups and input FIFOs, `0xe00aafac`, `0xe00ab180..b188` |

Full field breakdown is in [`pm8011-pcie-dma.md`](pm8011-pcie-dma.md) §4.2.

### 4.4. DMC `0xbf811000` and DDR PHY `0xbf812000`

| Address | Function | Evidence |
|---|---|---|
| `0xbf811000..094` | 38 parameter words; `1020` written with bit 0 cleared | `0xbfc0ac04..ac90` |
| `0xbf811008` | bit 8, bit 16 — start training / BIST | `0xbfc083c4..84dc` |
| `0xbf811014`, `1098` | RMW and write from MBIC DMA code; meaning `[unverified]` | `0xe009fc34..fc48` |
| `0xbf811018` | RMW during init | `0xbfc08070..84` |
| `0xbf81101c` | bit 24 — see §2.3 | `0xbfc00dc8..` |
| `0xbf811020` | **bit 0 — start DMC controller**; bit 24 — Flashlight recovery | `0xbfc0acd0`, `0xbfc02460` |
| `0xbf811024` | bit 8 — wait | `0xbfc08478` |
| `0xbf81102c` | `bits[17:16]` — field from SPD (ODT/Rtt `[inferred]`) | `0xbfc0ace8..ad48` |
| `0xbf811050` | `bits[13:8]` | `0xbfc083f0..8410` |
| `0xbf811070`, `10b4` | Error info: syndrome and address | `0xe00ad230..5c`, `0xbfc084c8` |
| `0xbf811078` | Status clear: `0x07ff0000` in ILA, `0x00300000` in ISR | `0xbfc07e3c`, `0xe00ad26c` |
| `0xbf811080` | Status: `0xff` errors, `0x200` ready, `0x400` DLL unlocked; ISR checks bits 1:0 and bit 5 | `0xbfc0833c..854c`, `0xe00ad2b0` |
| `0xbf8110a4`, `10a8` | Cleared to 0 before BIST | `0xbfc083b0`, `83bc` |
| `0xbf811038`, `107c`, `10ac`, `10bc`, `10c0`, `10c4`, `10c8`, `1140` | Registers saved on ECC error | `0xe00ad290..ad398`, `0xe0037704..7990` |
| `0xbf811124..115c` | 15 more parameter words; `1138` pre-written with `bits[19:16] = 7` | `0xbfc0ac54..acbc` |
| `0xbf811148` | Value computed by `0xbfc09f1c` | `0xbfc0ad54` |
| `0xbf812000`, `04`, `08`, `14`, `18`, `20`, `24`, `28`, `2c`, `30`, `34`, `38`, `a0`, `a4`, `a8`, `ac`, `b0` | DDR PHY parameters | `0xbfc0b53c..b60c` |
| `0xbf812010` | PHY state, mask `0x1ff` | `0xbfc085b8`, `91e4` |
| `0xbf8120b4..d4`, `0xbf8120d8..f8` | Delay taps across 9 byte lanes (8 data + ECC), two sets | `0xbfc0b610..b640`, `0xbfc08718` |

### 4.5. Host Interface and PCIe

| Address | Function | Evidence |
|---|---|---|
| `0xbf813000` | Control; init clears bit 1 and bit 16 | `0xbfc076f8..7708` |
| `0xbf813018` | Config value | `0xbfc076a4` |
| `0xbf813034` | RMW in `hciss.c` (inbound doorbell pending) | `0xe00955e0` |
| `0xbf813040` | GSM reset, bits 0..1 | `0xbfc028e0..` |
| `0xbf813044`, `4c`, `74` | Reset/PERST events, read in `top_isr.c` | `0xbfc01b4c`, `0xe00ad498..4d8` |
| `0xbf813070`, `78` | `0xfff`, `0xff7` — error masks | `0xbfc07688`, `7694` |
| `0xbf813100..16c` | Outbound ATU windows, 28 consecutive words | `0xbfc07238..737c` |
| `0xbf813170`, `174` | `0`, `0x1c0` (MSI window) | `0xbfc07670`, `767c` |
| `0xbf8131f8` | Read by BDMA | `0xe009d958` |
| `0xbf813200..21c`, `250..26c` | Inbound ATU windows, 8 words each | `0xbfc07450..7504` |
| `0xbf813270`, `274`, `278` | Expansion ROM ATU window | `0xbfc073a0..7444` |
| `0xbf813360` | Fatal error / ready scratchpad for host | `0xbfc01138`, `0xe00955c8` |
| `0xbf813368` | CfgTable offset in BAR (`hciss.c`) | `0xe0095470` |
| `0xbf814100..800` stride `0x100` | 8 PCIe SerDes lanes; `0xbf814108`, `940` | `0xbfc0c2ec..c384`, `0xe009d09c..d18c` |
| `0xbf818000`, `08`, `2c` | Vendor/Device ID, Class/Rev, Subsystem ID | `0xbfc075ac`, `75c4`, `75d0` |
| `0xbf818004` | PCI Command/Status | `0xe0095140` |
| `0xbf818010..024`, `30` | BAR0..5, Expansion ROM | `0xbfc07558..7594`, `7414` |
| `0xbf818040`, `7c`, `a2`, `104`, `110` | Capabilities, AER | `0xbfc076c0..76e4`, `0xe00a0408`, `0xe0097c58` |
| `0xbf818080` | Link status, width in `bits[25:20]` | `0xbfc024bc` |
| `0xbf81870c`, `728`, `72c` | Port logic; `728 & 0x3f == 0x11` = L0 | `0xbfc02694`, `24dc`, `7658` |
| `0xbf819010..024`, `30` | BAR0..5 and ROM size masks (`+0x1000` shadow `[inferred]`) | `0xbfc07510..754c`, `73c4` |

### 4.6. Other Windows

| Address | Function | Evidence |
|---|---|---|
| `0xbf820140 + n * 0x100` | Bit 15 set by `0xe00ae340`; SAS `[inferred]` | `0xe00ae340` |
| `0xbf821000`, `1008` | Code near `ps_api.c`; SAS HSST Global `[inferred]` | `0xe0097794`, `78a4` |
| `0xbf830014 + n * 0x4000` | Command: `bits[5:0]`, bit 14 = busy | `0xe00ae194` |
| `0xbf830054`, `58 + n * 0x4000` | Indirect write: data; 11-bit address with bit 31 = busy | `0xe00ae1d8` |
| `0xbf83005c`, `60 + n * 0x4000` | Read pair of words | `0xe00ae228` |
| `0xbf831000`, `832000`, `833000` | Code near `ps_api.c`; SAS PHY blocks `[inferred]` | `0xe0097910..79e4`, `7e98`, `76b0` |
| `0xbf860118/418/41c/458`, `0xbf870118/418/458`, `0xbf880118/418/41c/458` | Remote MBIC windows for cores 0, 2, 4 | §4.1 |
| `0xbf890000` | TWI, GPIO, UART | §5, §7.5–7.6 |
| `0xbfe80000 + 0x20000`, `0x22000` | GSM queues | `0xbfc07d20` |
| `0xb8a10008`, `10`, `38`, `80`, `98` | HR timer | §7.1 |
| `0xb8000004`, `0xb8010015`, `0xb8410015`, `0xb81c6000`, `0xb82b6000`, `0xb86b6000`, `0xb82b8000`, `0xb82ba000`, `0xb83fffff` | NOR flash data in both banks | `0xe00265e0`, `0xe004e3e0..`, `0xe0052470`, `0xe003a9c0`, `0xe0095248` |

### 4.7. False-Positive Addresses (Not PM8011 Registers)

- `0xbe000014`, `18`, `1c`, `3c` (byte accesses) — Green Hills runtime debug stubs for a different evaluation board (`0xbfc0db44..dda8` and copy `0xe0000fb4..1148`). **Not a PM8011 UART**: ILA initializes and prints exclusively through `0xbf8914xx/18xx`. Moreover, that stub calls through `0xbfc00204` / `0xbfc00228`, which contain `nop`.
- `0xbf800108` (`0xbfc01afc`) — static-scan artifact: two instructions earlier `$a0` is loaded from `[0x9fc1d0b8]` (a callback pointer in an in-memory PCIe config struct read at `0xbfc076a8`).
- `0xbf810001` (`0xbfc09238`), `0xbf820001` (`0xbfc0252c`) — static-scan artifacts (`$at` overwritten prior to use).
- `0xba5eba11` (`0xe008a310`), `0xbdf67899` (`0xe0012d40`, `0xe0013064`) — magic constants `[inferred]`.

## 5. UART

### 5.1. Base Addresses and Register Layout

- ILA computes `base = 0xbf890000 + (n << 10)` for `n = 0, 1` (`0xbfc02818..2820`); accesses use `base + 0x1400 + reg`.
- Uncompressed IOP uses the same bases `0xbf890000` and `0xbf890400` (`0xe00a9968..99ec`), init at `0xe009a888`.
- Source paths: `soc_io\src\uart\uart.c`, `../src/uart/uart.c`.

| Offset | UART0 | UART1 | 16550 Register |
|---|---|---|---|
| `+00` | `0xbf891400` | `0xbf891800` | THR (W) / RBR (R); DLL when DLAB=1 |
| `+04` | `0xbf891404` | `0xbf891804` | IER; DLM when DLAB=1 |
| `+08` | `0xbf891408` | `0xbf891808` | FCR (W) / IIR (R) |
| `+0c` | `0xbf89140c` | `0xbf89180c` | LCR |
| `+10` | `0xbf891410` | `0xbf891810` | MCR |
| `+14` | `0xbf891414` | `0xbf891814` | LSR |
| `+18` | `0xbf891418` | `0xbf891818` | MSR (`0xe009b52c`) |

LSR bits: `0x01` = Data Ready (DR), `0x1e` = RX line errors, `0x20` = THR Empty (THRE), `0x40` = Transmitter Empty (TEMT). All accesses are 32-bit, with data in the low byte.

### 5.2. Initialization (`0xbfc05d74`)

Arguments: `a0` port, `a1` base, `a2` data bits (5..8), `a3` stop bits, `t0` parity (0 none, 1 even, 2 odd), `t1` baud index, `t2` flow control. ILA calls with `8, 1, 0, 6, 0`.

```text
uart_init(base):                       # base = 0xbf891400 or 0xbf891800
    while (r32(base+0x14) & 0x40) == 0: pass      # 0xbfc05e24: wait for TEMT
    w32(base+0x0c, 0x83)               # 0xbfc05ecc: DLAB=1, 8N1
    # only if flow == 1: MCR: |=0x02, &=~0x10, |=0x20 (0xbfc05ee8..5f20)
    w32(base+0x08, 0x07)               # 0xbfc05f2c: FIFO enable, reset RX & TX
    w32(base+0x08, 0x87)               # 0xbfc05f38: RX trigger level
    w32(base+0x00, div & 0xff)         # 0xbfc05f84: DLL
    w32(base+0x04, div >> 8)           # 0xbfc05f90: DLM
    w32(base+0x0c, r32(base+0x0c) & ~0x80)   # 0xbfc05fa0: DLAB=0
    w32(base+0x04, 0x07)               # 0xbfc05fc8: IER; write 0x00 for polling
```

General LCR value: `((bits - 5) & 3) | 0x80`, `| 0x04` for 2 stop bits, `| 0x08` for parity, `| 0x10` for even parity. ILA's TEMT wait has no timeout; bare-metal code should bound it with a counter.

### 5.3. Transmit (`0xbfc05ff8`, loop `0xbfc060e4..612c`; IOP `0xe009acd0`)

```text
uart_putc(base, c):
    while (r32(base+0x14) & 0x20) == 0: pass      # THRE
    w32(base+0x00, c)

console_putc(c):                        # 0xbfc045cc
    if c == '\n': uart_putc('\r')
    uart_putc(c)                        # ILA writes to both UARTs
```

After a single THRE check, ILA writes up to 64 consecutive bytes, indicating a TX FIFO depth of at least 64 bytes `[inferred]`. Console printing is gated by `cfg[0]` bit 6 (`0xbfc043bc`), or by `0xbf800008` bit 25 when SEEPROM is absent; silence on stock firmware therefore does not mean the UART base is wrong. There is also a console command `uart <uart_id> <flag>` (`0xe00cd6d4`).

### 5.4. Receive (`0xe009b0a8..b1b0`)

```text
uart_getc(base):
    while (r32(base+0x14) & 0x01) == 0: pass      # DR
    return r32(base+0x00) & 0xff
```

Stock firmware clears IER bit 0 while reading. ISR is at `0xe009b2b8`, `IIR & 0xe`: `4`, `0xc` = RX; `2` = TX; `6` = line error; `0` = modem. External IRQ numbers: UART0 = IRQ 8, UART1 = IRQ 9; cleared by writing `1 << (n + 30)` to `0xbf890360` (`0xe009ac60`).

### 5.5. Baud Divisors and Reference Clock

Table in LZSS data at `fw 0x00f2fe` (`0x9fc1e616`), indexed at `0xbfc05f3c..5f78`; index 2 and all indices `>= 8` map to `0x197`:

| Index | Divisor | Baud at 62.5 MHz |
|---|---|---|
| 0 | `0x65c` (1628) | 2400 |
| 1 | `0x32e` (814) | 4800 |
| 2 | `0x197` (407) | 9600 |
| 3 | `0x0cb` (203) | 19200 |
| 4 | `0x088` (136) | 28800 |
| 5 | `0x066` (102) | 38400 |
| **6 (console)** | **`0x044` (68)** | **57600** (exact: 57444) |
| 7 | `0x022` (34) | 115200 (exact: 114890) |

**Reference clock is 62.5 MHz at 500 MHz CPU `[static]`.** Confirmed by divisor recalculation in uncompressed IOP (`0xe009aae4..ab9c`), which triggers only at 667 MHz CPU (`0x27c19cc0`), recovering baud from the table divisor and re-scaling for the higher clock:

```text
baud = trunc(62500000.0 / (16.0 * div))
div' = trunc(68175000.0 / (16.0 * baud) + 0.5)
```

| `fw` offset | Constant (`double`) | Role |
|---|---|---|
| `0x179de8` | `16.0` | 16550 oversampling factor |
| `0x179df0` | `62500000.0` | Reference clock for the divisor table |
| `0x179df8` | `68175000.0` | Reference clock at 667 MHz CPU |
| `0x179e00` | `0.5` | Rounding |

For other CPU frequencies, the table divisor is written unchanged. Both reference clocks equal `peripheral_clk / 4`: `250 / 4 = 62.5 MHz` and `272.7 / 4 = 68.175 MHz` (§7.1).

ILA performs no recalculation; at 667 MHz its divisor `0x44` would produce ~62,660 baud instead of 57600 `[inferred]`. This ILA operates at 500 MHz (`[0x9fc1d018] = 0x1dcd6500`, §7.1).

## 6. DDR2

Source paths: `ddr_init.c`, `ddr_spd.c`, `ddr_dmc.c`, `ddr_pcr.c`, `ddr_istr.c`.

### 6.1. Initialization Sequence (`0xbfc07fd0`)

SPD is read beforehand (`0xbfc098f0`): checksum in byte 63, memory type 7 (DDR) or 8 (DDR2). Then:

1. `0xbf800000 = 0x87ff01ff` (`0xbfc08014`), `udelay(cfg[0x1b0])`, `0xbf811020 &= ~1` (`0xbfc08040`).
2. SPD → DMC parameters (`0xbfc0ad6c`); timings derived from `0x1dcd6500` (`0xbfc0b2a4`).
3. PHY parameter table (`0x8c` bytes) selected by tCK speed grade and DIMM type (`0xbfc0b4c0`), copied and patched (`0xbfc0b64c`).
4. Clock select: `0xbf8000b8[1:0] = tCK_grade - 1` (`0xbfc08134..50`), grades 1..4 = DDR2-400 / 533 / 667 / 800.
5. Program DMC (`0xbfc0ac04`), then DDR PHY (`0xbfc0b53c`).
6. `0xbfc0c60c(0, 0x1f0)`, then `(0, 0x100 + cfg[0x3f])` — apply flash `initstring` records for key `0xf0` and key `cfg[0x3f]`, then repeat from SEEPROM (`0xbfc081c0`) `[static]`. Format and complete table are in [`pm8011-sas-phy.md`](pm8011-sas-phy.md) §5.12. Flash contains one DDR record at `fw 0x2817f4` (key `0xf0`): `0xbf8000c0 = 0x00006e81`, `0xbf8000cc = 0x0000ee81` `[static]`. Custom code must write these two words before step 7. Records for `cfg[0x3f]` match in flash only if `cfg[0x3f]` is 1, 2, 6, 7, or `0xf0`; the actual value comes from SEEPROM and is not in `firmware.bin` `[unverified]`.
7. Start DMC `0xbfc0acd0` (`0xbf811020 |= 1`), `udelay(cfg[0x1b0])`, finalize `0xbfc0ace8`.

Following return: training and BIST (`0xbfc0838c`), DQS calibration (`0xbfc091b4`), and DDR zero-fill via MBIC DMAXOR (`0xbfc07e00`, to initialize ECC `[inferred]`).

When DDR is disabled (`cfg[0] = 0`, `cfg[0x1b4] = 1`), steps 2..7 are replaced by `0xbf812000 |= 0x3f1c` and `0xbf811018 |= 0x10000` (`0xbfc08060..84`).

### 6.2. Errors

`Error accessing the DIMM` = type 6, `Invalid DIMM config` = 7, no DIMM = 5. In ZMR mode (`mailbox[0] = 2`), DDR is not initialized.

### 6.3. Exceptions During Training

During DDR training, ILA places `eret` (`0x42000018`) at `0xbc410180`, sets `EBase = 0xbc410000`, clears `BEV = 0` (`0xbfc02c40`), and afterward restores `BEV = 1` (`0xbfc02c84`) with all core interrupts masked (§4.1). Bus errors during training are therefore expected events, and custom DDR init needs an equivalent handler `[inferred]`.

## 7. Timers, Interrupts, Watchdog, TWI, and GPIO

### 7.1. Timers

- **500 MHz CPU:** `[0x9fc1d018] = 0x1dcd6500`. `CP0 Count` increments at `CPU / 2` = **250 MHz** (`0xbfc049e4`: `us * hz / 2000000`). Helpers: `udelay` `0xbfc04ae4`, `ticks → us` `0xbfc04b44` (supports 500, 545, 600, 667, 750 MHz).
- **MBIC timer (`tmr.c`):** `0xbca00140` prescaler (`250` → 1 MHz), `0xbca00144` mode (3 bits per timer, 3 timers, `0xe009b6c8`).
- **HR timer (`tmr_hr.c`):**

| Address | Function |
|---|---|
| `0xb8a10008` | Config, prescaler: `0x18 + 1` at 250 MHz → 10 MHz |
| `0xb8a10010`, `+0x18` (stride `0x10`) | Comparators |
| `0xb8a10038` | Counter (core 2: `0xbfc10038`, core 4: `0xbc810038`) |
| `0xb8a10080` | Status (write to clear) |
| `0xb8a10098` | Enable (`0x3f`) |

HR reference clock is 250,000,000 Hz, or 272,700,000 Hz at 667 MHz CPU (`0xe0098b74`).

### 7.2. Interrupt Controller (`cicint.c`, init `0xe00b8340`)

| Address | Function |
|---|---|
| `0xbca00400`, `410` | Status: 0 at init, then `-1` |
| `0xbca00418` | 32-bit NMI source enable mask (see below) |
| `0xbca0041c` | Cleared alongside `+418`; likely second mask `[inferred]` |
| `0xbca00420..42c` | Priority level for sources 1..32, 4 bits each: word `(irq-1)/8`, nibble `(irq-1)%8` (`0xe009db30`) |
| `0xbca00430`, `434` | `0xf`, `0x1f` |
| `0xbca00438..454` | 8 level words, initialized to bytes `0x01..0x08` |
| `0xbca00458..474` | Enable mask for 256 sources: `0x458 + 4*(irq>>5)`, bit `irq & 31` |

Functions: `register_isr` `0xe009dadc(irq, fn)`, `enable` `0xe009bb48`, `disable` `0xe009bb38`; in ILA `0xbfc0e8bc`. Default handler is assert `0xe009dac4`. Known sources: 0 = HR timer, 2 = `CP0 Compare` tick (`0xe00a38a8`), 8 and 9 = UART0 and UART1. ILA polls. For bare-metal polling: write 0 to `0x458..0x474` and keep `Status.IE = 0`.

**NMI (`nmi.c`):** `+0x418` is the NMI enable mask (not an inter-core IPI trigger) `[static]`:

- Registering handler `n` (`0xe00b8790`, `aap1 0x9c61e7e0..e84c`) stores the callback in a table (`0x9fc44000` on IOP, `0x9c622830` on AAP1) and sets bit `n` in `+0x418`; unregistering clears the bit. AAP2 enables bit 7 this way (`aap2 0x9c853710..730`).
- The dispatcher (`aap1 0x9c61e914`) evaluates `[0xbca004c8] & [0xbca00418]` and invokes the handler for each set bit.
- At startup, ILA **clears** bits `0x1ff011e0` in `+0x418` on cores 2, 4, and 0 (`0xbfc02918..2968`, mask `0x1ff011e0`, value `0`), then clears `+0x41c` on core 0 entirely (mask `-1`, value `0`, `0xbfc0296c..2980`). Arguments `[static]`, RMW behavior `[inferred]` (since `core_reg` body is external).

For bare-metal: keep `+0x418 = 0` and `+0x41c = 0` on the active core until a custom handler is installed in `+0x118`.

### 7.3. Uncompressed IOP Vectors (`0xe00ae558`)

Sets `EBase = 0x9fe34000`, `IntCtl = 0x20` (32-byte spacing), `Cause.IV = 1`, `SRSCtl = 0x40`, `SRSMap = 0x11111111`, then `BEV = 0`. Uses `MVPControl`, `VPEControl`, and TC registers (MT ASE); `m34khal\src\hal_time.c` indicates MIPS 34K `[inferred]`. Common dispatcher is `0xe00a1888`.

### 7.4. Watchdog

No hardware watchdog was found. `../src/wdg/wdg.c` (`0xe00aae1c`) touches no MMIO: it is an OS thread with a memory pool and mailbox (`WDG memory pool`, `WDG mailbox`, `WDG thread`). ILA neither pets nor disables a watchdog. Because the string `Watchdog Timer Interrupt Unexpected` exists, a hardware watchdog cannot be completely ruled out `[unverified]`.

### 7.5. TWI and SEEPROM (`soc_io\src\twi\twi.c`)

| Address | Function |
|---|---|
| `0xbf890000` | Bit `n` = port reset pulse; then bits `n` and `n+8` = enable |
| `0xbf890004` | Manual SDA/SCL bit-bang, `0x10111100 << n`; 9 SCL pulses for bus recovery (`0xbfc0521c`) |
| `0xbf89001c + 0x20*n` | Clock divisor: `0x27` ≈ 100 kHz, `9` ≈ 400 kHz |
| `0xbf890020 + 0x20*n` | Command and data (`data << 8`) |
| `0xbf890024 + 0x20*n` | Status: `2` = done, `4` = NACK; write `0x1f0f` before start |
| `0xbf890028 + 0x20*n` | Bit 0 = busy, `0x800` / `0x1000` = bus lines, `bits[31:16]` = RX data |

SEEPROM: port 0, address `0xa0`; `0x004` = `0x3c` bytes with CRC16 (`0xbfc02140`), `0x100` = `boot_cfg` (`0xbfc0ccd8`). Flashlight: port 1, address `0xc8` (`0xbfc06514`).

### 7.6. GPIO

| Address | Function |
|---|---|
| `0xbf89010c`, `110`, `114` | Pin mode, 2 bits per pin; ILA writes `0x5555` for pins 0..7 |
| `0xbf890118`, `11c`, `120` | Output set |
| `0xbf890124`, `128`, `12c` | Output clear (`0xe009b684`) |
| `0xbf890130`, `134`, `138` | `[unverified]` |
| `0xbf89013c`, `140`, `144` | Input state |

## 8. Minimal Bare-Metal Startup Checklist

1. `0xbfc00000`: check NMI, set `Status = 0x00400002`, `Compare = 0xffffffff`, clear Watch registers.
2. If `[0xbca00000] & 0x3ff != 2` → loop on `wait`.
3. Initialize I$ and D$ (§2.2) before any `kseg0` access.
4. Set stack pointer in SRAM (`0x9c41be30`).
5. Output a POST code on GPIO LEDs for UART-independent liveness indication.
6. Configure MBIC windows matching ILA (`0xbfc06c38`). Whether `0xbf8xxxxx` is open out of reset is `[unverified]`, though ILA writes GPIO before MBIC so peripherals appear accessible immediately `[inferred]`.
7. Run `uart_init` with `div = 0x44` (57600) or `0x22` (115200), `IER = 0`, and a bounded TEMT timeout.

## 9. Open Questions

| Question | How to resolve |
|---|---|
| Exact event sources behind NMI bits in `+0x418` and role of `+0x41c` (§7.2) | Not named in stock binaries |
| Purpose of `0xbfc101d8`, `0xbfc101e0` (see below) | Live card readback |
| `cfg[0x3f]` initstring key for DDR (§6.1) | Live SEEPROM dump |
| Location of external code at `0x9fc07130..07344`, `0x9fc0ba44` | Live readback of `0x1fc00000` from running core |
| Existence of a hardware watchdog | Bare-metal spin test longer than 60 seconds (§7.4) |
| Board UART header pinout | Physical board inspection |

**Observed accesses to `0xbfc101d8` and `0xbfc101e0` `[static]`:** Near core 2's HR timer (§7.1), only two sites touch this register pair:

- ILA writes the halfword at `boot_cfg + 0x105e` (`fw 0x28105e`, read by `0xbfc02bf8`) to `0xbfc101e0`, executes `sync`, reads `0xbfc101d8` (`0xbfc02210..2224`), and immediately writes `1` to `0xbca0019c` and clears error status `0xbca00124`.
- AAP1 writes `0x31` to `0xbfc101e0` as its final step before `eret` to `0xbfc00000` in the chip-reset path (`aap1 0x9c60cc5c..cc90`).

Clearing error status immediately afterward suggests an expected bus error probe, though not directly proven `[inferred]`. Their exact meaning is `[unverified]`, and custom startup code does not appear to require them `[inferred]`.

For BDMA and PCIe register details see [`pm8011-pcie-dma.md`](pm8011-pcie-dma.md); for SAS/SATA see [`pm8011-sas-phy.md`](pm8011-sas-phy.md).
