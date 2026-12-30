# PM8011 (SRC 8x6G) SAS/SATA Subsystem — Analysis of HPE P212 Firmware 6.64

Originally compiled from static analysis of the uncompressed IOP image and unpacked AAP2 and IOP images from HPE Smart Array P212 stock firmware 6.64; loading the 512-word WCS microcode table (`wcs_rev2.bin`), bringing up all 8 PHYs, `PHY_CONTROL`, IMQ/AEN event delivery, `x4` wide-port SAS expander discovery (`SMP_EXEC`, 52 B `SMP DISCOVER`), and drive identification/capacity reads (2 SATA + 3 SAS drives on an HP ProLiant DL180 G6 12-LFF 3G SAS expander backplane with `IOST` via cached `kseg0`) without `aap2.mem` executable code have since been confirmed on live P212 hardware running `pm8011-hba` `[verified]`. Sustained high-load disk I/O soak testing remains ongoing.

- **Firmware image:** `firmware.bin`, 4 MiB, SHA-256 `f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286`.
- **AAP2 (FFR):** `aap2.mem`, 441,683 B, SHA-256 `2f12c0bfb38351bfdaba7ddb36f21126898a5a66f89772a3833a4e4784907791`, ELF32 MIPS32r2 LE, entry `0x9c841a58`.
- **AAP2 (ZMR):** `aap2_zmr.mem`, 320,203 B, SHA-256 `24ee724e557962e551fd6a0dd66f10bd44c8352af3934c7e1dcd31db5efd2a25`, entry `0x9c844b1c`.
- **IOP and AAP1 (FFR):** `firmware.stp` and `aap1.mem` (SHA-256 in [`pm8011-pcie-dma.md`](pm8011-pcie-dma.md)). Their addresses are prefixed `iop` / `aap1`; unprefixed addresses refer to `aap2.mem`.
- **Chip identification (live card):** `PMCSIERA SRC 8x6G`.
- **Address conventions:** `0xe0000000 + X` = uncompressed IOP image (file offset `0x0b0000 + X`); `0xbfc00000 + X` = ILA bootblock (file offset `X`); `0x9fc…`/`0x9fe…` = cached RAM; `0x9c84…`, `0x9c85…`, `0x9c86…`, `0x8032…0x8035…` = `aap2.mem` code VMAs (basis of §§5 and 7).
- **Architecture:** MIPS32r2 LE. Uncompressed IOP `$gp = 0x9fc67800`; ILA `$gp = 0x9fc25000`.

**Verification tags:**
- `[verified]` — confirmed on live hardware or cross-checked directly against Linux `pm8001_hwi.h` / `pm80xx_hwi.h`.
- `[static]` — directly observed in disassembly or binary data at the cited address.
- `[inferred]` — deduced from stated observations; no direct proof.
- `[unverified]` — not yet established, or recalled from `pm8001_*.c` without checking source; verify before relying on it.

## 1. Executive Summary

1. **Is the `aap2.mem` executable required for custom firmware?** No `[inferred]`: AAP2 is a standard MIPS core, and every SAS hardware interaction is visible in disassembly (§§5 and 7). However, one data table from it **is** required: the 512-word HSST sequencer microcode (**WCS**) per PHY, selected by silicon revision `[static]` (§9).
2. **The SAS protocol stack (PS) runs on AAP2 `[static]`:** `aap2.mem` pops requests from ring `0x1c` (`0x9c8459c8`) and posts completions to `0x1d` (`0x9c845814..`) and events to `0x15` (`0x9c85752c`).
3. **AAP1 cannot be bypassed `[static]`:** it is the boot core executing ILA and releasing IOP and AAP2. Custom firmware starts on AAP1.
4. **OOB is hardware-driven:** AAP2 only deasserts PHY hold (`P+0x1000` bit 9) and awaits events; no software COMINIT/COMWAKE/COMSAS steps exist `[static]`, so the PHY or sequencer handles OOB `[inferred]`.
5. **FIS construction is software-driven `[static]`:** SATL inside `aap2.mem` constructs Register H2D FIS, allocates NCQ tags, and writes the 20-byte FIS into the GSM slot. IOP sends SCSI CDBs.
6. **`0xb0xxxxxx` is not MMIO:** these are word-0 frame descriptor headers (§3.4). **`0xbf8a0000` is not SERDES**, it is the RAID/XOR/crypto engine (RAAE). SERDES lives at `0xbf8201xx` and `0xbf830000 + phy*0x4000`.
7. **No internal IOMB protocol:** IOP communicates with PS via a proprietary PS API `[static]`.
8. **Payloads DMA directly to/from host RAM `[static]`:** IOST points either to a single contiguous buffer or a 16-byte-entry SGL with 64-bit host addresses (§7.8).
9. **Baseline SERDES register values live in `initstring`** (flash `0x281600`): AAP2 applies key-6 records immediately before SAS block initialization `[static]` (§5.12).

## 2. Processors and Firmware Modes

### 2.1. Core Identification

Cores identify themselves via `CP0 EBase.CPUNum` (`mfc0 $15, 1`, mask `0x3ff`) `[static]`:

| `CPUNum` | Role | Evidence |
|---|---|---|
| 0 | IOP | ILA `0xbfc014e8`: `CHK IOP FW` → type 0, gated by config bit 1 (`0xbfc0417c`) |
| 2 | AAP1 (primary) | `CHK AAP1 FW` → type 2 (unconditional); `0xe00a1028`: 2 → `Source of assert: AAP1` |
| 4 | AAP2 | `CHK AAP2 FW` → type 4, gated by config bit 0 (`0xbfc04160`); `0xe00a1118`: else AAP2 |

### 2.2. Releasing Secondary CPUs

`0xbfc01250` on CPU 2 releases CPU 4 and CPU 0 per configuration bits `[static]`. `0xbfc0115c(cpu)` (`Releasing CPU:`) uses GSM scratch at `0x400400` (`0xbc400400` on CPU 2, `0xbfc00400` on others):

1. `scratch[0x18 - 2*cpu] = 1`.
2. Write target CPU MBIC: `+0x418 ← 0`, then set bit 0 at `+0x004`.
3. Wait for `scratch[0x14 - 2*cpu] == 0x11`.
4. `scratch[0x18 - 2*cpu] = 2`, wait for `0x12`.

Target-side handshake is at `0xbfc012c4`.

### 2.3. Images and ZMR/FFR Modes

| Image | File Range | Unpacked Size |
|---|---|---|
| `firmware.stp` | `0x010100..0x0a1b00` | `0x11918d` |
| Uncompressed IOP | `0x0b0000..0x188700` | uncompressed |
| `aap2.mem` | `0x200000..0x233e00` | `0x6bd53` |
| `aap2_zmr.mem` | `0x240000..0x266000` | `0x4e2cb` |
| `aap1.mem` | `0x290000..0x29dc00` | `0x1cff5` |
| `aap1_zmr.mem` | `0x2a0000..0x2adb00` | `0x1cb53` |

- **ZMR** is printed when `scratch[0] == 2` (`0xbfc022b8`), otherwise `FFR mode` `[static]`.
- One ZMR path (config byte 0 == 5) **skips DDR initialization** (`0xbfc02338`) `[static]`.
- In ZMR, IOP is not decompressed: `0xbfc016b0` → `0xbfc01844` → `0xbfc02c9c` → entry jump `[static]`.
- `0xbfc02c9c` programs 32 TLB entries: entries 0..8 map `VA 0xe0000000` → `PA 0x180b0000` (`64 KiB` pages, `0x120000` B total; `+0x400000` for bank 2) `[static]`.

**Conclusion `[inferred]`:** The uncompressed code is the ZMR XIP IOP image. FFR unpacks `firmware.stp`, `aap1.mem`, and `aap2.mem`; ZMR uses the trimmed `*_zmr.mem` images (confirmed by §2.5 and `Disabled all devices because Expander detected in ZMR!!!`). Sections 4 and 6 analyze ZMR IOP, while §§5 and 7 analyze FFR AAP2 (`aap2.mem`); structural equivalence with `firmware.stp` is likely but not exhaustively checked `[unverified]`.

### 2.4. IOP RAM Code

Functions `0x9fe346b4`, `0x9fe34628`, `0x9fe344bc`, and `0x9fe34398` reside in RAM. Startup code `0xe00005e8..0xe0000630` passes a section table to copy routine `0xe00008c8` `[static]`, so their backing bytes lie inside the same uncompressed image (`0x0b0000..0x188700`) `[inferred]`.

### 2.5. `aap2.mem` (FFR) vs. `aap2_zmr.mem` (ZMR)

| Property | FFR | ZMR |
|---|---|---|
| File size / sections | 441,683 / 84 | 320,203 / 70 |
| Code bytes / functions | 400,472 / 1,431 | 289,624 / 938 |
| DDR `.text_*` range | `0x80320000..0x80353c50` | None |
| `.text_sat` location | `0x8033e8a4` (`0x2f9c`) | `0x9fe07c20` (GSM, `0xa8dc`) |
| `.data`, `.rodata`, `.bss` | `0x9c86e670`, `0x9c86f628`, `0x80357390` | GSM `0x9fe17c40`, `0x9fe17f00`, `0x9fe1e460` |
| `.heap` / `.app_log` | `0x80000` / `0xc000` | `0x3000` / `0x8000` |
| `src/sas/`, `src/sat/`, `src/pem/`, `src/raae/` | Present | Present |
| `raaesvr`, `ses`, `ste`, `flm`, `dbs`, `diag`, `crc32`, `raae_istr.c` | Present | Absent |
| `.text_raaesvr_raid_*`, `.text_raae_raid_xor` | Populated | Empty |

All rows `[static]`. Both images contain `sas_hsst_wcs.c`, `dfe_fw_assist.c`, `sas_init.c`, and identical frame descriptor headers (`0xb0020106`, `0xb0020116`, `0xb0020200`, `0xb0120200`, `0xb00a0200`) `[static]`. Thus ZMR is the same SAS/SATA stack without RAID server, SES, or full diagnostics, linked entirely in SRAM without DDR `[inferred]`. Addresses below refer to FFR (`aap2.mem`).

## 3. Address Map

### 3.1. Chip Aperture

`CPU_addr = 0xbf800000 + SPC_offset` `[static]` (matches Linux `pm8001` headers `[verified]`):

| CPU Address | SPC Offset | Block |
|---|---|---|
| `0xbf800000` | `0x000000` | TOP |
| `0xbf810000` | `0x010000` | PCIe / BDMA / DMC |
| `0xbf820000`, `0xbf830000..0xbf84ffff` | `0x020000`, `0x030000..0x04ffff` | SAS: HSST, SSPA, SSPL (§5) |
| `0xbf860000` | `0x060000` | MBIC CPU 0 (IOP) `[inferred]`; Linux `MBIC_AAP1_ADDR_BASE` |
| `0xbf870000` | `0x070000` | MBIC CPU 2 (AAP1) `[static]`; Linux `MBIC_IOP_ADDR_BASE` |
| `0xbf880000` | `0x080000` | MBIC CPU 4 (AAP2) `[inferred]` |
| `0xbf890000` | `0x090000` | GPIO / TWI / UART |
| `0xbf8a0000` | `0x0a0000` | RAAE: RAID/XOR, AES, SHA, PKA (§3.5) |
| `0xbfc00000` | `0x400000` | GSM RAM (on CPU 2 this is boot ROM; GSM is at `0xbc400000`) |
| `0xbfea8000` | `0x6a8000` | GSM hardware rings |
| `0xbff00000` | `0x700000` | GSM config; ring status at `+0x1000`, `+0x1800` |

`+0x418` in `0xbf86/87/88xxxx` is `MBIC_NMI_ENABLE_VPE0` (`[verified]` in Linux `pm8001` headers) — an NMI source enable mask, **not** an IPC doorbell (see [`pm8011-memory-uart-boot.md`](pm8011-memory-uart-boot.md) §7.2).

**Per-core MBIC window proof:** Identical code in all three images (`aap1 0x9c61e6bc..73c`, `aap2 0x9c86dd44..dc4`, `iop 0x9fc4802c..0a0`, ZMR `0xe00b86b4..734`) clears `+0x118/418/41c` in `0xbf880000` and `0xbf860000` on CPU 2 while the other CPUs wait for `0xbf870118 != 0` `[static]`. Thus `0xbf870000` is CPU 2 (AAP1), and `0xbf860000`/`0xbf880000` are CPU 0 and CPU 4 `[inferred]` — opposite to Linux's `MBIC_AAP1`/`MBIC_IOP` naming.

### 3.2. GSM Rings

`addr = 0xbfea8000 + ring*0x80 + sub*0x20` (`sub`: 0 = free, 1 = posted, 2 = completed). Read `0xe009e364`, write `0xe009e388`; empty returns `0xffffffff` `[static]`.

| Ring | Address | Purpose |
|---|---|---|
| `0x06` | `0xbfea8300` | Assert notification |
| `0x0b`, `0x0c`, `0x0d` | `0xbfea8580`, `…8600`, `…8680` | `cpu_msg` for AAP1, AAP2, IOP |
| `0x15` | `0xbfea8a80` | PS → IOP events (`0xe009673c`) |
| `0x1c` | `0xbfea8e00` | IOP → PS requests |
| `0x1d` | `0xbfea8e80` | PS → IOP completions (`0x9fe344bc`) |

AAP2 helpers `[static]`: pop free `0x9c844970`, push free `0x9c84498c`, pop post `0x9c8449a8`, push post `0x9c8449cc`. SAS rings store `gsm_offset >> 3` (`ptr = 0x9fc00000 | ((v << 3) & 0x7fffff)`), except rings `0x7e` and `0x7f` which store unshifted offsets.

SAS rings allocated in `0x803418b0` and seeded in `0x80341e2c..0x80342158` `[static]`:

| Ring | Slot Size | Role |
|---|---|---|
| `0x50 + port` | `0x40` | Outbound SSP, STP, SMP frames |
| `0x58 + phy` | `0x10` | Per-PHY free slots seeded at init (`0x80341eac`); consumer = sequencer `[inferred]`, contents `[unverified]` |
| `0x60` | `0x40` | Single ring seeded at init (`0x80341f0c`); contents `[unverified]` |
| `0x61`, `0x62` | `0x10` | IMQ: hardware event queues |
| `0x63 + phy` | `0x20` | BDMA descriptors: DDR → GSM (disk write from DDR) |
| `0x6b + phy` | `0x20` | BDMA descriptors: host → GSM (disk write from host RAM) |
| `0x73 + phy` | `0x20` | Third per-PHY set, GSM source `[inferred]` (no BDMA input FIFO) |
| `0x7b` | `0x20` | BDMA descriptors: GSM → DDR (disk read to DDR) |
| `0x7c` | `0x20` | BDMA descriptors: GSM → host (disk read to host RAM) |
| `0x7d` | `0x20` | Disk read to GSM `[inferred]` (no BDMA input FIFO) |
| `0x7e` | `0x60` | Received frame headers |
| `0x7f` | `0x400` | Received frame payload buffers |

**Firmware never populates descriptors in `0x63..0x7d`:** at init it only pushes empty `0x20`-byte free slots (`0x80341ff0..0x803420e4`) `[static]`. The HSST sequencer builds BDMA descriptors in these slots from IOST `[inferred]`. Directions match the BDMA group and input-FIFO tables ([`pm8011-pcie-dma.md`](pm8011-pcie-dma.md) §4.2) `[static]`. DDR rings (`0x63+phy`, `0x7b`) are seeded only when config byte `+0xe == 0` (`0x80341ffc..0x80342044`) `[static]`.

**IMQ rings `0x61` and `0x62` `[static]`:** events are popped from the post port (`+0x20`, `0x9c8449a8`, `QueueOp::Post`), processed, and returned to the free port (`+0x00`, `0x9c84498c`, `QueueOp::Free`).

### 3.3. All MMIO Windows Accessed by `aap2.mem`

| Window | Block | Example VMA Sites |
|---|---|---|
| `0xbca00000` | Local core MBIC: IRQ, timers, PerfCnt (90 regs) | `+0x014..064` `0x9c850be4..da4`; timers `+0x148/14c/150` `0x9c8419e4..`; IRQ `+0x458..474` `0x9c840230..310` |
| `0xbc400400`, `0xbc4fff94`, `0xbc4fffac` | GSM in AAP view | `0x9c846fd4`, `0x80321464`, `0x80320b80` |
| `0xbf800024` | Silicon revision (`& 0xff`) | `0x80343a3c`, `0x8034705c`, `0x8034e41c` |
| `0xbf800028`, `058`, `0b8`, `0xbf80e6f4` | TOP; meaning `[unverified]` | `0x9c84f1a8`, `0x9c85024c`; `0x9c851a24`, `0x9c86db50`; `0x9c84702c`; `0x9c84f8fc` |
| `0xbf810004..03c` | BDMA setup `[inferred]` | `0x80352654..ec`, `0x9c84f8d8` |
| `0xbf810070`, `0a8` | BDMA IRQs/status `[inferred]` | `0x9c84f110..1b4`; `0x9c84f1e0`, `f1e8` |
| `0xbf810100`, `108`, `200` | BDMA groups/FIFOs `[inferred]` | `0x803519a8`, `1eb0`; `17c4`; `19a0` |
| `0xbf813000`, `3044` | PCIe wrapper `[inferred]` | `0x9c850f2c`, `1154`; `0x9c850884` |
| `0xbf814100..4940`, `8000` | PCIe SerDes / DBI `[unverified]` | `0x80320c8c..dc`, `0x80320d7c` |
| `0xbf820000..0908` | SAS common & analog | §5.2 |
| `0xbf821000..1048` | HSST Global | §5.2 |
| `0xbf830000..0xbf84ffff` | PHY 0..7 | §5.3 |
| `0xbf860118`, `418`, `41c` | Remote MBIC (NMI init only) | `0x9c86dd60`, `dd78`, `dd80` |
| `0xbf870118` | Remote MBIC (NMI init only) | `0x9c86ddc4` |
| `0xbf880118`, `418`, `41c` | Remote MBIC (NMI init only) | `0x9c86dd50`, `dd5c`, `dd68` |
| `0xbf890194`, `19c`, `1a0` | GPIO event/edge/mask (bits `16 + phy`) | `0x9c85b9d0`, `ba04`, `0x80346be8`; `0x8034276c`; `0x9c85ba24`, `c87c`, `c894`, `0x80342778`, `5d94`, `5dac` |
| `0xbf8a0000..0f18` | RAAE | §3.5 |
| `0xbfea8000`, `0xbff01000` | GSM rings & status | `0x9c84446c..`; `0x9c850458`, `0484`, `079c` |

### 3.4. `0xb0xxxxxx` — Frame Descriptor Word 0, Not MMIO

Loaded via `lui`/`ori` and stored (`sw`) as data into word 0 of GSM TX slots; never dereferenced as an address `[static]`:

| Constant | VMA | Frame Type |
|---|---|---|
| `0xb0020106` | `0x9c8417b8..c0` | SSP COMMAND |
| `0xb0020116` | `0x9c85c15c..60`, `0x9c860088..8c` | SSP TASK |
| `0xb0020200` | `0x9c860488..8c` | STP Register H2D FIS |
| `0xb0120200` | `0x9c8604a4..a8` | STP H2D FIS for PACKET (protocol 9) |
| `0xb00a0200` | `0x9c86068c..6e0` | STP Data FIS (`0x46`) carrying ATAPI CDB (§7.5) |
| `0xb0000000 \| type` | `0x9c86084c..54` | SMP inline request |
| `0xb0000002` | `0x9c867b00` | Non-SAS constant `[unverified]` |

Low byte matches SSP frame type (`0x06` COMMAND, `0x16` TASK), and `bits[9:8]` encode protocol: `0` = SMP, `1` = SSP, `2` = STP `[inferred]`. `0xba000001`, `0xba000002`, `0xbabababa`, `0xbad1bad1` are likewise constants `[inferred]`.

### 3.5. `0xbf8a0000` — RAAE (Unrelated to PHY)

Accessed from `../src/raae/raae_istr.c` (`0x9c8532d4`) and `raae_int.c` (`0x9c853408`) `[static]`:

| Offset | Observed Usage | VMA |
|---|---|---|
| `+0x004`, `+0x008` | Control; writes `0xa` to `[3:0]` | `0x9c853244..50`, `3fdc`, `418c`, `4344`; `45e4` |
| `+0x0e0..0x0ec` | Four engine registers | `0x9c854060`, `43d8`, `4074`, `44b0` |
| `+0x0f0..0x0fc` | Error statuses | `0x9c85333c`, `3330`, `3340`, `35bc` |
| `+0x100..0x12c` | Engine queues | `0x9c853e24..e50`, `4020..398` |
| `+0x200..0x210` | Per-operation parameters | `0x9c8539c8..9f0`, `3ca8..cd0` |
| `+0xe00`, `+0xf10` | `[unverified]` | `0x9c853e98`; `0x9c85408c`, `44cc` |
| `+0xf18` | Error causes | `0x9c853448` |

Not needed for a pure HBA without RAID `[inferred]`.

## 4. IOP ↔ AAP Communication

### 4.1. `cpu_msg` Control Channel

Module `0xe00a0590..0xe00a1118` `[static]`. Word format: `(CPUNum << 29) | (is_req ? 1 << 28 : 0) | code`. Codes `1, 3, 4, 5` = parameterized requests, `2` = sync, `7` = halt. Startup barrier: `0xe00a0984(stage)`.

### 4.2. PS API Data Channel

Source path: `../src/ps/ps_api.c`. IOP pushes a DDR message **pointer** into ring `0x1c`, calling `0xe0095638` beforehand (cache writeback `[inferred]`).

- Init `0xe0098244`/`0xe009829c`: 4,096 messages × `0xa0` B plus `0x64` × `0x120` B for synchronous requests `[static]`.
- Alloc `0xe0095d38`, free `0xe00969c8`, enqueue `0xe00b8330` → `0x9fe34398`, sync send `0xe00966e0` (`PSAPI_IMM_RSP_SEM`).
- AAP2 consumes `0x1c` at `0x9c8459c8`, pops `0x1d` free at `0x9c845814..1c`, posts events to `0x15` at `0x9c85752c` `[static]`.

Message header `[static]`:

| Offset | Field |
|---|---|
| `+0x00` | Freelist next |
| `+0x04` | Internal IOP type |
| `+0x08` | IO request pointer |
| `+0x18` | SAS device / context |
| `+0x20` / `+0x24` | PS opcode byte (short / descriptor requests) |

Opcodes: `0` = start, `1` = IO/TMF, `2` = config (`0x4e0101`, `0x4e0105`, `0x4e0107`), `4` = handle op, `5` = `[unverified]`, `6` = query by SAS address, `8` = `SetAdapterPhy` (AAP2 `0x9c860dec`).

### 4.3. PAL → PS Dispatch Table

Populated at `0xe0097ee4` in adapter context `0x9fc6db60` (stride `0x158`) `[static]`:

| Offset | Function | Role |
|---|---|---|
| `+0x58` | `0x9fe346b4` | `StartIO(root, req+0x354)` (called from `0xe00173ac`) |
| `+0x90` | `0x9fe34628` | Alloc IO message (`0xe0016980`, stored in `req+0x350`) |
| `+0x60` | `0xe0096a04` | Start device scan (`Protocol device %d scan devices`) |
| `+0x64` / `+0x68` | `0xe0096e20` / `0xe0096f74` | `ABORT TASK` `0x01` / `ABORT TASK SET` `0x02` |
| `+0x6c` / `+0xb4` | `0xe0097014` / `0xe0096ff8` | `LOGICAL UNIT RESET` `0x08` / `CLEAR TASK SET` `0x04` |
| `+0xb0` | `0xe0096fc0` | `I_T NEXUS RESET` `0x10` |
| `+0xb8` / `+0xbc` / `+0xc0` | `0xe0096f90` / `…6fa4` / `…6fdc` | `QUERY TASK` `0x80` / `TASK SET` `0x81` / `ASYNC EVENT` `0x82` |
| `+0x7c` | `0xe00973fc` | Controller reset |
| `+0x8c` | `0xe0096abc` | Query by SAS address |
| `+0xa8` | `0xe0097e78` | Read PHY error counters |
| `+0xac` | `0xe00970d8` | `SetAdapterPhy` |

### 4.4. "MPI" in ILA

`MPI:` in ILA is merely a board/ASIC identity header (`Board id / Format rev / Cur rev / Asic rev`, `Invalid MPI: Config bypassed`, `0xbfc0cba4`) `[static]` — unrelated to Linux `pm8001` MPI/IOMB queues.

## 5. PHY 0..7

### 5.1. MMIO Layout

Per-PHY base: `P = 0xbf830000 + phy * 0x4000` (PHY 4..7 map to `0xbf840000..0xbf84ffff`, stride `sll phy, 14`) `[static]`.

| Address | Block | Known Contents |
|---|---|---|
| `0xbf820140 + phy*0x100` | Common SERDES | Bits 14, 15 = eye capture control (`0xe00ae340`) |
| `0xbf821000..0xbf821048` | HSST Global | `+0x08`: `bits[21:0] << 3` = ITCT table base |
| `P+0x0000` | SERDES / DFE | `+0x14`, `+0x54..+0x60` |
| `P+0x1000..+0x107c` | SSPL (link) | Link control, events, error counters |
| `P+0x2000..+0x20e0` | SSPA (PHY/analog) | PHY reset/status/broadcast |
| `P+0x3000..+0x30e4` | HSST Transport | Sequencer WCS, SAS addr, SM debug (`+0xc8` index, `+0xcc/+0xd0` data, `0xe009766c`) |

ITCT entry size is `0x60` B; word 0 bit 30 distinguishes SAS (`1`) vs. SATA (`0`) (`0xe0097774`) `[static]`.

DFE sampler: `+0x54` and `+0x58[10:0]` sample count, `+0x58[31]` start, `+0x5c/+0x60` result, `+0x14[14]` busy, `+0x14[5:0]` parameter (64-phase sweep at `0xe00ae38c`) `[static]`.

### 5.2. Common SAS Registers: `0xbf820000` and `0xbf821000`

| Address | Function | VMA |
|---|---|---|
| `0xbf820000` | `0x10000000` during init, `0` at completion | `0x80341c18`, `0x80342380` |
| `0xbf820008` | `← 0x00200020` | `0x80342160` |
| `0xbf820010` | `bits[23:16] ← 0x32` | `0x80342184` |
| `0xbf820018 + i*0x14` (`i < 7`) | Error status: bit 0, mask `0x330` | `0x80342944`, `0x80342ae4` |
| `0xbf820020 + phy*0x14` | PHY error status: `[13:12]`, `[5:4]`, mask `0xf0f` | `0x803429c4`, `0x80342b60` |
| `0xbf8200b8` | `← 0x10000` | `0x80342174` |
| `0xbf8200d8` | Bits `16 + phy`: diagnostic mode `[inferred]` | `0x9c851504..20`, `544..64`, `588` |
| `0xbf820100 + phy*0x100` | TX analog settings (CLD word, §5.6) | `0x80347170` W, `0x80347534` R |
| `… + 0x108` | HSST pre-adaptation config | `0x9c85ee5c..74` |
| `… + 0x110`, `0x114` | DFE taps; `+0x110[10:0]` | `0x9c85cc60..cd0c`, `dbac..ec`; `ceb8..f8` |
| `… + 0x120` | Diagnostic bits | `0x9c851704..1c`, `744`, `77c`, `7b8` |
| `… + 0x12c` | Bit 6 = PHY power-down | `0x80341d50`, `0x80345d38` |
| `… + 0x130` | DFE read during adaptation | `0x9c85e7ec..818` |
| `… + 0x138` | DFE bit 7 | `0x9c85cdd4..e8`, `d094..a4` |
| `… + 0x140` | `bits[11:8]` and eye-capture bits 14, 15 | `0x9c85ce2c`, `eb88..bc`, `ecd8..d10`, `f854..6c` |
| `… + 0x144` | DFE result read | `0x9c85ea00..10` |
| `… + 0x150` | `bits[1:0]` = DFE start/stop | `0x9c85d96c`, `f48c..a4`, `f564..7c`, `f7e8..fc` |
| `… + 0x180` | Bit 4 = SERDES status | `0x803434dc`, `0x80346548`, `0x80346f30` |
| `0xbf820908` | `\|= 0xc00` during DFE adaptation; bit 10 cleared while measuring phase via local TX (shared across all PHYs, §5.13) | `0x9c85ee44`, `f0f0`, `f4ac`, `f8a0` |
| `0xbf821004` | `← 0x000c8000`: IOST base (`SPC 0x640000 >> 3`) | `0x80341dbc` |
| `0xbf821008` | `← ITCT_base >> 3` | `0x80341dac` |
| `0xbf821010 + phy*4` | `← 1 << port`: bind PHY to port | `0x80341dd0..e24`, `410c`, `4168`, `4bec`, `9078`, `9294` |
| `0xbf821034` | `← 1 << (phy + 8)`, poll until clear: PHY transport reset (clears sequencer in-flight state `[inferred]`, §7.7) | `0x803444f4`, `44fc`, `aba4` |
| `0xbf821040` | `← 0x000d5140`: `SPC 0x6a8a00 >> 3`, ring `0x14` `[inferred]` | `0x80341d90` |
| `0xbf821048` | `← 0x10000 \| iost`, poll bit 16 clear: invalidate IOST cache | `0x9c85bf4c` |

### 5.3. Per-PHY Registers (`P = 0xbf830000 + phy * 0x4000`)

| Offset | Function | VMA |
|---|---|---|
| `+0x0014..+0x0068` | DFE taps, calibration, eye sampler (§5.13) | IOP `0xe00ae38c`; AAP2 `0x9c85e7ec..ed10` |
| `+0x1000` | Bit 9 = hold/restart PHY; `[14:12]` = enabled rates G1/G2/G3; bit 7 | `0x80341d20`, `3234..58`, `383c..4c`, `5c94`, `5eb4..c4`, `7408..10`; diag `0x9c86d734`, `d798` |
| `+0x1004` | `\|= 0x01000008`; overridable via param `0x1301` | `0x80341d30`, `0x80352e74`, `0x9c851804`, `186c`, `0x9c86d740`, `d7a8` |
| `+0x1010` | `[2:0]` = link rate (`1`, `2`, `4`); bit 7 = SAS link `[inferred]` | `0x803470dc`, `0x803473f0` |
| `+0x1014` | `[31:16]` = timer (`0x12c` or `0x14`) | `0x80346fa0..fe0`, `0x9c851fb0`, `2070` |
| `+0x101c` | `\|= 0x100` — link layer operating with DFE `[inferred]` | `0x9c85f844..4c` |
| `+0x1020` | Event mask for `+0x1024` | `0x80345d74`, `621c..28`, `6dc4..cc`, `0x9c85f4d0`, `f554`, `f734`, `f92c` |
| `+0x1024` | Events (W1C): bit 2 hot-plug timeout, 3 link down, 9 OOB & 30 speed-negotiation step (DFE, §5.13), 10 signal, 31 loss of dword sync `[inferred]` | `0x8034642c`, `6470`, `52c8`, `6200`, `0x9c851c54`, `eb10`, `f4cc`, `f550`, `f758`, `f8f8` |
| `+0x1028` | Bit 3 = link ready | `0x80346024`, `0x80346dd8` |
| `+0x1030` | Error counter latch/clear | `0x9c85199c..9c0`, `1a58` |
| `+0x1034..0x1048` | Six error counters (§5.4) | `0x9c851adc`, `b1c`, `b5c`, `b9c`, `bdc`, `c1c` |
| `+0x1050` | Pattern generator/checker control `[inferred]` | `0x9c8518ec..f3c`; `db80`, `e950` |
| `+0x1054`, `0x1058`, `0x1060..0x106c` | Pattern parameters & data `[inferred]` | `0x9c851d30`, `d3c`, `efc`, `e4c..58` |
| `+0x1070` | `\|= 1` before `0x80341bd0` (`0x803424fc → 0x80345b70`) | `0x80345ba8`, `0x80345c44` |
| `+0x1074`, `0x1078` | Read on DFE completion | `0x9c85f590`, `f598` |
| `+0x107c` | `[17:0] = 0xa4cc`; overridable via param `0x1305` | `0x80352eb0`, `0x9c85d058..68`, `da94..a4` |
| `+0x2000` | Bit 27 = latch state into `+0x2008`; bit 26 = op `0x10`; bit 31 = reset pulse | `0x9c8412b0`, `0x9c85c8a8`, `0x80346060`, `47fc`; `0x9c86d768..da9c` |
| `+0x2004` | `\|0x401`, `\|0x100` = transmit `HARD_RESET` (self-clearing) | `0x80347420..34` |
| `+0x2008` | `[26:24]`: `3`, `4`, `7` = PHY busy | `0x9c84132c`, `1354`, `15f0`, `160c`; `0x80344818`; `0x9c85c8c8` |
| `+0x2018` | `\|= 0x100` | `0x9c85c8e4..ec` |
| `+0x201c`, `+0x2020` | Mask and status, bits `0xc00` | `0x80345d84`, `70a0`, `0x9c85c8f8`; `0x80346898`, `709c`, `0x9c85c8f4` |
| `+0x2024`, `+0x2028` | Zeroed on start `[unverified]` | `0x80345d88`; `0x9c86d9c4`, `da28` |
| `+0x202c`, `+0x2030` | Mask and status: `0x10000` BROADCAST `[inferred]`, `0x80000` `[unverified]` | `0x80345d8c`, `7054`, `68bc`; `5bb8`, `68a8`, `69d0` |
| `+0x2078`, `0x207c`, `0x2080` | Diagnostics | `0x9c86db94`, `dc60`; `db7c`; `dc14` |
| `+0x209c`, `+0x20a0` | `\|= 0x1fe00000`, `\|= 0x50000`; `+0x20a0 ← config` | `0x80341d44`, `2340`, `2348`, `0x9c851820`, `188c`, `0x9c86d75c`, `d7c8` |
| `+0x20c0` | Bit 3 | `0x8034b584`, `0x9c86d998`, `da10` |
| `+0x3000` | Transport control (`0` during WCS load) | `0x803423a4`, `23b4` |
| `+0x3004` | Bit 5 = pause port; init `0x70000` | `0x803422c0`, `2c10`, `2c30`; `0x9c846820`, `686c` |
| `+0x3008`, `+0x300c` | Local SAS address lo, hi | `0x803422b4`, `22bc`; `5f8c`, `5f90` |
| `+0x3010`, `+0x3014` | `← 0xffffffff`, `← 9` | `0x803421f4`, `21fc` |
| `+0x3020`, `+0x3024`, `+0x3028` | WCS: address, data, mode (§5.7) | `0x803423b8`, `3adc`; `3af8`; `23d0`, `3a7c`, `3ac4` |
| `+0x302c`, `+0x3034` | `← 1`, `← 0xffffff` | `0x80342328`, `232c` |
| `+0x3030` | Sequencer commands: `0x20`, `0x90`, `1`, `0x10` with bit 31 | `0x9c846830..68`; `0x8034b678`, `684`, `738`, `744` |
| `+0x3038` | `[31:16]` = active IOST | `0x8034771c` |
| `+0x303c` | `[31:16]` = active ITCT; write `1` to release connection | `0x8034429c`, `4c58`, `8cd8..e8`, `bcd4` |
| `+0x304c` | `\|= 0x101b` | `0x803421e4..ec` |
| `+0x3050`, `0x3054`, `0x3058`, `0x30b4`, `0x30b8`, `0x30bc`, `0x30d4` | Buffering and timers (values in §5.7) | `0x80342318`, `2320`, `2358`, `2364`, `2334`, `2354`, `2308` |
| `+0x3060` | IDENTIFY frame address `>> 3` | `0x80342210` |
| `+0x3064` | ITCT and generation of device on PHY (direct SATA and SAS; `0` for expanders) | `0x80342d6c..9c`, `0x8034615c`, `0x9c860cb0` |
| `+0x30c4` | `[3:0]` = in-flight BDMA count; bit 9 = pause | `0x9c8414d0`, `1684`, `0x803449b8` |
| `+0x30c8`, `0x30cc`, `0x30d0` | Sequencer RAM index & data | `0x80347730..4c`, `b32c`, `b390` |
| `+0x30d8`, `+0x30e0` | Active connection ITCT tags | `0x80348cc8`, `bbdc`; `bbec` |

### 5.4. PHY Error Counters

Function `0xe0097e78`, console command `read_phy_errors` (`0xe00adcdc`) `[static]`:

| Offset | PHY 0 Address | Counter |
|---|---|---|
| `+0x1030` | `0xbf831030` | Control: latch / clear |
| `+0x1034` | `0xbf831034` | Invalid Dword |
| `+0x1038` | `0xbf831038` | Running Disparity Error |
| `+0x103c` | `0xbf83103c` | Not read by `0xe0097e78`; code violation in `pm8001` `[unverified]` |
| `+0x1040` | `0xbf831040` | Loss of Dword Sync |
| `+0x1044` | `0xbf831044` | PHY Reset Failed |

```c
/* Reconstructed from 0xe0097e78 (bounded timeout added). */
#define PHY(p)  (0xbf830000u + (p) * 0x4000u)
w32(PHY(p) + 0x1030, clear ? 2 : 0);
w32(PHY(p) + 0x1030, 1);
while ((r32(PHY(p) + 0x1030) & 1) && --budget) { }
```

### 5.5. PHY Enable & Configuration: `SetAdapterPhy`

Path `0xe0041b48` → `+0xac` → `0xe00970d8` → PS op 8. Checks `phy < 8` and sets a wait bit in context `+0x148` `[static]`.

PAL request (`0x30` B):

| Offset | Field |
|---|---|
| `+0x00` | PHY index |
| `+0x02` | Flags: bit 0 analog present; 1 SAS G2; 2 SAS G3; 3 SATA G1; 4 SATA G2; `0x100`/`0x200` skip SAS/SATA; `0x800` SAS address present |
| `+0x04`, `+0x08` | Analog CLD words: SAS G2, G3 |
| `+0x14`, `+0x18` | Analog CLD words: SATA G1, G2 |
| `+0x24`, `+0x25` | Max / min link rate |
| `+0x28` | SAS address |

Rate codes: `8` = 1.5, `9` = 3.0, `0xA` = 6.0 Gbit/s, `1` = disabled, `0` = unknown (codes `8..A` match SAS negotiated link rate). PS message layout: `+0x2c` phy, `+0x2e/+0x2f` max/min, `+0x30` flags, `+0x38/+0x3c` SAS, `+0x40/+0x44` SATA, `+0x48` SAS addr.

Completion (`0xe0095a20`): `+0x2c` phy, `+0x2d` rate (`0xfe` disabled, `0xff` suppress), clears wait bit.

Startup `PAL_CO_AdapterPHYInit` (before `0xe0004100`) reads the skip mask from NVRAM (`0x110`, `0x1c` B), fetches analog params (`0xe0005850`), invokes `SetAdapterPhy` for PHY 0..7, and waits up to 1,000 ticks for `+0x148 == 0` (`SetAdapterPhy timed out`). Earlier during PS start, op 2 (`0x4e0105`) sets each PHY's SAS address (`0xe0098048..0xe00981cc`) `[static]`.

### 5.6. CLD Table and Trace Loss Factor

"Phy Loss" in firmware is electrical trace attenuation (loss factor, LF) used to choose TX pre-emphasis, not link loss `[inferred]`.

- **Index lookup:** NVRAM records type 4 (`0x158`) and type 5 (`0x138`), `0x20` B each; starting at `+8`, 3 bytes per PHY (`b0[3:0]` SATA G1, `b0[7:4]` SATA G2, `b1[3:0]` SAS G2, `b1[7:4]` SAS G3). Indices from both records are summed `[static]`.
- **CLD tables:** Flash `0xb82b8000` (file `0x2b8000`), four tables × `0x8c` B. Word 0: `[15:0] = 0xCAFE`, `[21:16] = 0x20`, `[25:22]` = type (`0` SATA_G1, `1` SATA_G2, `2` SAS_G2, `3` SAS_G3). 32-bit entries start at `+0x0c` `[static]`.
- **Backplane LF:** Flash `0xb82f0000 + PIC_ID * 16` (`0xe00061a8`) `[static]`.

AAP2 unpacks the CLD word into `A = 0xbf820100 + phy*0x100` at `0x80347160` (readback at `0x8034752c`) `[static]`:

| CLD Bits | SATA G1 | SATA G2 | SAS G2 | SAS G3 |
|---|---|---|---|---|
| `[1:0]` | `A+28[9:8]` | `A+28[11:10]` | `A+28[3:2]` | `A+28[5:4]` |
| `[3]` | `A+28[24]` | `A+28[25]` | `A+28[21]` | `A+28[22]` |
| `[5:4]` | `A+00[27:26]` | `A+04[27:26]` | `A+04[11:10]` | `A+08[11:10]` |
| `[7:6]` | `A+20[27:26]` | `A+20[29:28]` | `A+20[23:22]` | `A+20[25:24]` |
| `[11:8]` | `A+00[23:20]` | `A+04[23:20]` | `A+04[7:4]` | `A+08[7:4]` |
| `[15:12]` | `A+00[19:16]` | `A+04[19:16]` | `A+04[3:0]` | `A+08[3:0]` |
| `[19:16]` | `A+34[7:4]` | — | `A+34[3:0]` | — |

Offsets are hexadecimal. Physical meaning of each analog field (swing/pre-emphasis) is `[unverified]`. Baseline register values before CLD come from `initstring` (§5.12).

### 5.7. SAS Block Initialization Sequence

Function `0x80341bd0` (called from `0x803425e8` inside `0x80342418`). Strictly prior to `0x80341bd0`, stock `aap2.mem` executes in exact order: `0x803424f4 → 0x80352e24` (`boot_cfg[0x1300..0x1309]` when flag `0x1300 == 1`), `0x803424fc → 0x80345b70` (`P+0x2030 ← 0x10000`, `P+0x1070 |= 1`), `0x803425cc → 0x80321094(0, 0x106)` (flash `initstring` key 6 from `boot_cfg+0x1608`, overriding `0x80352e24`!), and `0x803425dc → 0x80321094(1, 0x6)` (SEEPROM `initstring` key 6 from `0xbc4ff808` when `(*(0xbc4fffac) & 3) == 0`, §5.12). Steps `[static]`:

1. Load default config `0x80358b24` (`0x80341840`): 256 ITCT, 1,024 IOST, 8 PHYs, disabled mask `0`, `ITCT[1][15:0] = 0x000a`, `P+0x30b8 = 5`. Apply big-endian overrides `boot_cfg[0xb00..0xb20]` (`0x80343928`: on P212 `0x0b1c = 0x0014`, `0x0b1e = 0x0005`); read board SAS address via `0x8032101c`.
2. When `boot_cfg[0x1300] == 1` (`0x80352e24`): `P+0x1004 ← boot_cfg[0x1301]` (on P212 `0xd732_2400`), `P+0x107c ← boot_cfg[0x1305]` (on P212 `0x0500_4800`).
3. `0x80345b70`: `P+0x2030 ← 0x10000`, `P+0x1070 |= 1`.
4. `0x80321094(0, 0x106)` (flash `boot_cfg+0x1608`; on P212 overwrites `P+0x1004 = 0x5732_2408` and `P+0x107c = 0x0520_2933`), then `0x80321094(1, 0x6)` (SEEPROM `0xbc4ff808` when `(*(0xbc4fffac) & 3) == 0`, `0x8032114c: ori $5, $zero, 8`).
5. `0xbf820000 ← 0x10000000`. Zero ITCT and IOST tables (the free IOST list starts at index `1`, `0x80342530`).
6. For each PHY (`0x80341cf8..0x80341d44`): `P+0x1000 |= 0x7280` (`PHY_HOLD | PHY_RESET | rates`; `start_phy` releases `PHY_HOLD`), `P+0x1004 |= 0x01000008` (on P212 final value is `0x5732_2408`, bit 31 = `0`), `P+0x209c |= 0x1fe00000`. For disabled PHYs: `0xbf82012c + phy*0x100 |= 0x40`.
7. HSST Global: `0xbf821040 ← 0x000d5140`, `0xbf821008 ← ITCT >> 3`, `0xbf821004 ← 0x000c8000`, `0xbf821010..102c ← 0`.
8. Seed GSM rings (§3.2).
9. `0xbf820008 ← 0x00200020`, `0xbf8200b8 ← 0x10000`, `0xbf820010[23:16] ← 0x32`.
10. For each PHY: `P+0x304c |= 0x101b`, `+0x3010 ← 0xffffffff`, `+0x3014 ← 9`, `+0x3060 ← IDENTIFY >> 3`, `+0x3008/+0x300c ←` SAS addr lo/hi, `+0x3004 ← 0x70000`, `+0x30d4 ← (hi << 24) | (lo << 8)` and `+0x3050 ← min(lo, 8)` from ring `0x7f` depth (`s4 = depth_7f - 80`, `hi = min(s4/(2*N) - 1, 5)`, `lo = (s4 - (hi+1)*N)/N - 1`, `0x803421a4`, `0x803422c4..0x80342318`; for 256/8: `0x0500_0f00` and `8`), `+0x3054 ← 4`, `+0x302c ← 1`, `+0x3034 ← 0xffffff`, `+0x30b8 ← boot_cfg[0x0b1e]` (`5`), `+0x209c |= 0x50000`, `+0x20a0 ← 0x00200000`, `+0x30bc |= 0x83040080`, `+0x3058 ← 0`, `+0x3064 ← 0`, `+0x30b4 ← 0x19`.
11. `0xbf820000 ← 0`.
12. For each PHY: `P+0x3000 ← 0`; load WCS; `P+0x3000 ← 0`; `P+0x3020 ← 0x80000000` and poll bit 31 clear; `P+0x3028 ← 0x80000001` (start sequencer). Register IRQs: `0x38 + phy` (`0x9c85b954`, `P+0x1024`), `0x30 + phy` (`0x9c85bac0`, `P+0x2020/2030`), `0x11` (GPIO, `0x9c85b9a4`), timers, and IMQ.

**IDENTIFY frame (`0x20` B):** word `0x000e0010` (end device, SSP/STP/SMP initiator), ASCII `"PMCS8010"`, big-endian SAS address at `+0x0c`, PHY index at `+0x14` `[static]`.

**WCS microcode loading (`0x80343a28`, `sas_hsst_wcs.c`) `[static]`:**

```c
/* Reconstructed from 0x80343a28..0x80343b10 (bounded timeout added). */
w32(P + 0x3028, 2);                              /* load mode */
for (i = 0; i < 512; i++) {
    w32(P + 0x3020, 0x80000000u | i);
    while ((r32(P + 0x3020) >> 31) && --budget) { }
    w32(P + 0x3024, 0x80000000u | wcs[i]);
    while ((r32(P + 0x3024) >> 31) && --budget) { }
}
```

Table selection uses `rev = 0xbf800024 & 0xff` (`1` or `2`, else assert `0x1a016`), reading pointer `0x9c870f64 + (rev - 1)*4` (`0x80343a44..94`) `[static]`. Each table is 512 `u32` LE words (`0x800` B):

| `rev` | Silicon Rev | Pointer | Table VMA | File Offset in `aap2.mem` | Table SHA-256 |
|---|---|---|---|---|---|
| 1 | B | `0x9c870f64` | `0x9c871788` | `0x31c50..0x32450` | `0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534` |
| 2 | C | `0x9c870f68` | `0x9c870f88` | `0x31450..0x31c50` | `0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a` |

Note the **reverse file order**: rev 2 (C) comes first in `aap2.mem` `[static]`. P212 requires rev 2 (ILA asserts `rev == 2`, `0xbfc028a0`). Custom builds extract this table from the user's own stock image and verify SHA-256; vendor microcode words are not committed to this repository.

### 5.8. PHY Start, OOB, and Link Rate

Function `0x80345cfc` `[static]`:

1. Clear `0xbf82012c` bit 6; prepare DFE (`0x9c85f828`).
2. `P+0x1020 ← 0`; `P+0x201c`, `+0x2024`, `+0x202c ← 0`; configure GPIO mask `0xbf8901a0`.
3. Clear stale events: `P+0x1024 ← 0x8000040c`, then `0x40000600`.
4. `P+0x1000 |= 0x200` (hold PHY).
5. Write allowed speeds to `P+0x1000[14:12]` (`0x80345c8c`): bit 12 = 1.5, 13 = 3.0, 14 = 6.0 Gbit/s.
6. `P+0x1020 ← 0x404` or `0x400`, then `|= 0x40000600`; enable interrupts.
7. `P+0x1000 &= ~0x200` (release hold — hardware/sequencer executes OOB and speed negotiation `[inferred]`).

Event handler `0x80346394` `[static]`: bit 10 (signal) → state 3, restart with configured speeds; bit 3 (loss) → restart; bit 2 → hot-plug timeout (`0x80346234`; timers 2000, 3000, 5000, likely ms `[inferred]`). Bits 9 and 30 trigger DFE adaptation (`0x9c85f700`, `dfe_fw_assist.c`, `0x9c85d040..f4ec`).

Negotiated rate: `P+0x1010[2:0]` = `1, 2, 4` maps to `8, 9, 0xA` (`0x803470cc`) `[static]`. Stop PHY: `0x80345eac` (set bit 9 of `P+0x1000`); stop DFE: `0x9c85f7d4`.

### 5.9. SAS vs. SATA Link Discrimination

Link ready (`0x80346dd8`): `P+0x1028` bit 3 set → clear `P+0x1024` bit 3, set timer `P+0x1014`, enable `P+0x202c ← 0x90000`, clear `P+0x1000` bit 7 `[static]`. An IMQ event then arrives with opcode `3` and status `0x80000040`; bit 16 of received frame header word 0 decides:

| Bit 16 | Received Frame | Handler | Extracted Fields |
|---|---|---|---|
| 1 | IDENTIFY (`0x1c` B) | `0x80348edc` | Device type `(hdr+0x10)[6:4]`, BE SAS addr `hdr+0x1c/0x20`; port `0x80343b2c` |
| 0 | Initial D2H FIS (20 B) | `0x803491a0` | Full 20-byte FIS signature; port `0x80343dd8`; SATA flag in `state+0x3b` |

Both emit upper event `0x1a0031` (for SATA, `+0x15 = 1` plus FIS copy) `[static]` and bind the PHY to its port via `0xbf821010 + phy*4`.

### 5.10. PHY Resets

PHY control `0x80343060`, opcode in `req+0x1a` `[static]` (codes 1, 2, 3 match SMP PHY CONTROL `[inferred]`):

| Code | Operation | Hardware Action |
|---|---|---|
| 1 | Link Reset | Set bit 7 and toggle bit 9 of `P+0x1000` |
| 2 | Hard Reset (`0x8034735c`) | SAS (`P+0x1010` bit 7): `P+0x2004 \|= 0x401`, `\|= 0x100`, wait link down, restart PHY |
| 2 | Hard Reset (SATA) | Toggle bit 9 with bit 7 set (fresh OOB = COMRESET `[inferred]`) |
| 3 | Disable | Stop PHY |
| `0x10` | `P+0x2000` bit 26 (`0x80346050`) | `NOTIFY (ENABLE SPINUP)` `[static]` (`pem_ssu.c` `0x80339638..0x80339b48`, `0x80337cf4`, `0x803433cc`, `0x80346050`); `[verified]` on live P410i with 4 direct-attach 6G SAS drives (spins up drives out of `02/04/11`, staggered up to 2 PHYs per 2 s) |
| `0x11` | Change SAS address | Update `P+0x3008/0x300c` (`0x80345f84`) |
| `0x12` | Enable | Start PHY (§5.8) |

SATA soft reset (SRST without link reset) uses an H2D FIS (§7.5).

### 5.11. PS → IOP Events

Ring `0x15` (`u16` at `+0`) `[static]`:

| Code | Event |
|---|---|
| `0x1070` | Device added |
| `0x1220` | Device removed |
| `0x2000` | Freeze Control: high byte = rate, low 24 bits = I_T nexus handle |
| `0x2001` | PHY change: `+4` 8-PHY mask, `+8` rate, `+0x10/+0x14` expander PHY mask, `+0x18` handle |
| `0xBAE0` | Discovery complete / topology change `[inferred]` |

`0x1070` body from `msg+8`: `+0` type (`0, 1` end device; `2, 3` expander), `+1` initiator bits, `+2` target bits, `+4` rate, `+8` SAS addr, `+0x10` handle, `+0x30` PHY. Fields mirror SAS IDENTIFY, showing PS parses IDENTIFY / SATA signature and delivers normalized results to IOP `[inferred]`.

### 5.12. `initstring`: Baseline Hardware Register Overrides

Table at `firmware.bin` `0x281600..0x281810` inside the `0x280000` `boot_cfg` block (`0xa55a9669` at `+1`). All numbers are **big-endian**. Valid when byte `0x160b` of the block equals `0xa5` (`0xbfc0c9b8`) `[static]`.

**Record format `[static]`** (walk `0xbfc0c554` / `0xe009d36c`, apply `0xbfc0c448` / `0xe009d2d8`, write pairs `0xbfc0c26c` / `0xe009d060`):

| Offset | Field |
|---|---|
| `+0` | Record length in 32-bit words including header (`0` = end of table) |
| `+1` | Key |
| `+2` | Repeat count minus 1 |
| `+3` | Unused |
| `+4..5` | `u16` address stride per repeat |
| `+6..7` | `0` |
| `+8…` | `(u32 addr, u32 value)` pairs |

Scanning starts at `0x281608` (max 255 records). Each pair is written to `addr + i * stride` for each repeat `i`. Matching records apply in order, so later records override earlier ones `[static]`.

Hardcoded exclusions `[static]`: address `0`, `0xbf818000..0xbf818fff`, and `0xbf814n00` (`n = 1..8`) are skipped. Writing `0xbf814108 + i*0x100` additionally copies `value[25:22]` into nibble `i` of `0xbf814940`.

**Keys and consumers `[static]`** (flash calls add `0x100` to key; missing `0x100` returns error 8, `0x80321120..3c`):

| Key | Consumer & Stage | VMA |
|---|---|---|
| `0xf0` | ILA, before DDR start | `0xbfc08170` |
| `cfg[0x3f]` | ILA, before DDR start | `0xbfc08180` |
| `0` | ILA, after DDR | `0xbfc024a4`, `24b0` |
| `7` | ILA, PCIe bring-up | `0xbfc01634`, `1678` |
| `3` | IOP | `0xe00a03ac`, `03b8` |
| **`6`** | **AAP2, before SAS init** | `0x803425cc..e0` (`0x80321094`) |

P212 flash contains keys `1, 2, 6, 7, 0xf0`. SEEPROM records (applied after flash) are board-specific and may override flash entries `[unverified]`.

**Key 6: SAS SERDES and PHY `[static]`** (`P = 0xbf830000 + phy*0x4000`, `A = 0xbf820100 + phy*0x100`):

| Record | Repeats, Stride | Register ← Value |
|---|---|---|
| `0x28162c` | 8, `0x4000` | `P+0x107c ← 05002dc6` (overridden by `0x281654`) |
| `0x28163c` | 1 | `0xbf820920 ← 1c001c00`, `0xbf820924 ← 1a001800` (overridden by `0x281664`) |
| `0x281654` | 8, `0x4000` | `P+0x107c ← 05202933` |
| `0x281664` | 1 | `0xbf8000d8 ← 8990c016`, `0xbf8000dc ← 00000004`, `0xbf820908 ← 00008422`, `0xbf820910 ← 2c002c00`, `0xbf820914 ← 2a302830`, `0xbf820920 ← 24002400`, `0xbf820924 ← 22302030`, `0xbf820930 ← 1c001c00`, `0xbf820934 ← 0a000800` |
| `0x2816b4` | 8, `0x100` | `A+00 ← 8402800b`, `A+04 ← 8403800b`, `A+08 ← 800b905d`, `A+10 ← 3f753f75`, `A+14 ← 2f55af55`, `A+20 ← 00000000`, `A+28 ← 00000b0b`, `A+34 ← 02000224`, `A+38 ← 00000600`, `A+40 ← 80000700`, `A+50 ← 02000004` |
| `0x281714` | 8, `0x4000` | `P+0x1c ← 00146161`, `P+0x24 ← 0002baeb`, `P+0x28 ← 000228a2`, `P+0x2c ← 0001a69a`, `P+0x30 ← 00493827`, `P+0x34 ← 00483726`, `P+0x3c ← 000a0f5a`, `P+0x40 ← 4000001f`, `P+0x4c ← 43432654`, `P+0x50 ← 00000080`, `P+0x1074 ← 00003f03`, `P+0x1004 ← 57322408`, `P+0x1008 ← 00000060` |

`A+00..A+34` bitfields are later updated per-PHY by CLD (§5.6).

**Other keys `[static]`** (PCIe & SPC):

| Record | Key | Repeats, Stride | Register ← Value |
|---|---|---|---|
| `0x281608` | 1 | — | Table signature, no register pairs |
| `0x281610` | 2 | — | 20 raw bytes (not addr/val pairs); meaning `[unverified]` |
| `0x281784` | 7 | 8, `0x100` | `0xbf814100 ← 22c00001` (skipped by code), `0xbf814108 ← 11ad116e`, `0xbf81410c ← 00010000`, `0xbf814114 ← 00007753`, `0xbf814118 ← 00007553`, `0xbf814134 ← 00070000`, `0xbf814138 ← 00070000` |
| `0x2817c4` | 7 | 1 | `0xbf814010 ← 00000090`, `0xbf814940 ← 44444444` |
| `0x2817dc` | 7 | 8, `0x100` | `0xbf81413c ← 10001211`, `0xbf81405c ← 32b03fbc` |
| `0x2817f4` | `0xf0` | 1 | `0xbf8000c0 ← 00006e81`, `0xbf8000cc ← 0000ee81` |
| `0x28180c` | — | — | End sentinel |

### 5.13. 6 Gbit/s Receiver DFE Adaptation (`dfe_fw_assist.c`)

Disassembled from stock HPE `6.64` `aap2.mem` (`0x9c85cc58..0x9c85f92c`) `[static]` and hardware-verified on live P410i with 4 direct-attach 6.0 Gbit/s SAS drives (zero PHY errors) `[verified]`. `P = 0xbf830000 + phy*0x4000`, `A = 0xbf820100 + phy*0x100`.

| Register | Purpose |
|---|---|
| `P+0x0014` | DFE tap access: bit 14 busy, bit 13 read, bits `[12:8]` tap index, `[5:0]` value |
| `P+0x0018`, `P+0x001c` | Calibration clears `0x80808080` and `0xffff8080` `[unverified]` |
| `P+0x0034` | `[3:0]` loop gain (`5` during adaptation) |
| `P+0x004c` | Calibration control: `[27:24] = 3`, start bit 31, ready bit 30 |
| `P+0x0050` | Mode; calibration writes `0x40` to `[15:0]` |
| `P+0x0064`, `P+0x0068` | Slicer pair samples: start/busy bit 31, data `[19:0]` |
| `P+0x1000` bit 25 | Reset polarity inversion during phase measurement |
| `P+0x1004` bit 27, `P+0x1024` bit 1 | Eye-error enable and event |
| `P+0x1050` bit 20 | Disconnect receiver from line during calibration |
| `A+0x40` | Bit 16 phase capture, bit 15 step direction, bit 14 step strobe, `[11:8]` phase offset (bit 8 sign, `[11:9]` magnitude) |
| `A+0x44` | Receiver phase: `[2:0]` quadrant, `[6:3]` interpolator code |
| `A+0x50[1:0]` | Loop freeze / start |
| `A+0x80` bit 4 | Signal present on line |
| `0xbf820908` bit 10 | Measure phase via local TX |

**Stock `aap2.mem` routines `[static]`:**

| Address | Function |
|---|---|
| `0x9c85d108..d2a4` | Read and decode DFE taps (`dlev`, `h1..h5`) |
| `0x9c85cc58..cd88` | Save and restore PHY fields (`A+0x10 & 0x7ff`, `A+0x14 & 0x100017e0`, `A+0x38 & 0xf080`, `A+0x40 & 0x0f00`, `P+0x34 & 0xf`) |
| `0x9c85cdf4..ce78` | Write phase offset |
| `0x9c85db34..e9f4` | Calibrate slicers |
| `0x9c85e9f8..eac8` | Read 32-position circular phase (`quad = raw & 7`, `code = (raw >> 3) & 0xf`; `quad` 0/3 → `15 - code`, `quad` 1/2 → `16 + code`) |
| `0x9c85ead0..ee0c` | Measure phase center and eye edges |
| `0x9c85ee10..f1b0` | Measure phase via local TX |
| `0x9c85f218` | Timer-driven DFE state machine step (MBIC Timer 2 tick ≈ `202–207 µs` on live P410i `[verified]`) |
| `0x9c85f42c`, `f4ec`, `f700` | PHY event handlers (mask/clear `0x40000600`) |
| `0x9c8720f0` | `dlev` correction table |

**Speed-negotiation trigger (`P+0x1024` bits 9 and 30):**
- Bit 9 (OOB) is handled once, then masked.
- Bit 30 (speed negotiation step) inspects `common = ((P+0x1074 & P+0x1078) >> 8) & 0xff`:
  - `0x20` or `0x10` (6 Gbit/s): sets `P+0x107c[17:0] ← 0xa4cc` and launches DFE adaptation.
  - `0x08`/`0x04` (3 Gbit/s) or `0x02`/`0x01` (1.5 Gbit/s): leaves the window at `0x2933`.
- **CTLE gain sweep:** values `0x0a`, `0x13`, `0x1d`, `0x26`, `0x25` (6 Gbit/s starts at `0x1d`). A tap is saturated when `dlev == 31`, `|h1| >= 31`, `|h2| >= 15`, or `|h3|/|h4|/|h5| >= 7`.

## 6. I/O Submission: IOP Side

### 6.1. Upper-Level Request

`0xe001e740` builds the request; `0xe0016440` checks queue depth and submits to PS `[static]`. SAS and SATA share one path.

| Offset | IOP Request Field |
|---|---|
| `+0x50` | 16-byte CDB |
| `+0x88` / `+0x98` | Data length / direction (`bit 0 == 1` = write to drive, `iop 0x98a356d0..a78`) |
| `+0x90` / `+0x94` | 64-bit flag; non-zero = host memory buffer (space 1, §7.8) |
| `+0x9c` | SGL entry count |
| `+0xa0` | SGL continuation if `count > 0x20` (data starts at `+4`) |
| `+0xa8` | Inline SGL: 16-byte entries (`addr_lo`, `addr_hi`, `len`, flags §7.8) |
| `+0x2f4` | Timeout (`0x14` default, `0x3c` for `> 0x400` blocks, `0x258` for `WRITE BUFFER 0x3b`; likely seconds) |
| `+0x301` | Submit status (`0` accepted, `1` no resources, `5` queue full, `6` no path) |
| `+0x302` | Device index |
| `+0x305` / `+0x306` | Mapped IOP status / raw PS status |
| `+0x308` | Residual byte count |
| `+0x318` | Sense data |
| `+0x350` | Allocated PS message |
| `+0x354` | PAL block: `+0` root, `+4` type (`1`, `2`, `4`), `+8` request, `+0xc` device handle |

Local SGL addresses are masked to 29 bits (physical address) `[static]`.

### 6.2. SSP

- **Command:** `StartIO` (`iop 0x98a356d0..a78` in `firmware.stp` FFR; RAM `0x9fe346b4` in ZMR) populates `req` at `msg + 0x40` `[static]`:

| `req` Offset | Field |
|---|---|
| `+0x00` / `+0x02` | `u16` type = `1` / `0` |
| `+0x08` / `+0x0c` | Back-pointer / device handle |
| `+0x10` / `+0x1c` / `+0x2c` | 8-byte LUN / CDB / task attribute |
| `+0x2e` | Direction: `1` = read, `2` = write |
| `+0x30` | Data length |
| `+0x34`, `+0x35` | Buffer kind, address space (§7.8) |
| `+0x38`, `+0x3c`, `+0x40` | `addr_hi` (or BST SGL ref), `addr_lo`, `0` |

- **Task management (`0xe0096c54`):** op `1` at `+0x24`; descriptor at `+0x44`: `+0` type `2`, `+8` back-pointer, `+0xc` handle, `+0x10` 8-byte LUN, `+0x1a` TMF function, `+0x1c` target IO pointer `[static]`.
- **TMF reply:** `+0x3c` status (`2`, `3` = error), `+0x5e` len, `+0x64` data (response code at byte 3 when len == 4) `[static]`.

### 6.3. SMP

`0xe0095b18` builds a type-5 descriptor at `msg + 0x20` (`PSAPI: MBIC PCIE Access for Indirect SMP Request`) `[static]`:

| Offset | Field |
|---|---|
| `+0x00` | `u16` type = `5` |
| `+0x08`, `+0x0c` | Back-pointer, handle |
| `+0x10` | Up to `0x28` B inline request; else length, with addr hi/lo at `+0x18`/`+0x1c` |
| `+0x38` | Inline length (`0` = indirect) |
| `+0x3c`, `+0x44`, `+0x48` | Response length, addr hi, addr lo |
| `+0x15`, `+0x41` | Address space: `0` = local (`0xa0000000`), `1` = PCIe |

### 6.4. STP / SATA

IOP treats SATA drives as SCSI targets through PS. For example, `0xe0009be0` reads SMART attribute `0xAD` by issuing ATA PASS-THROUGH(16) (`85 08 0e 00 D1/D0 00 00 00 00 00 4F 00 C2 00 B0 00`, `0x200` B PIO Data-In, SMART `0xB0`) via `0xe001e740`, copying `0x16` B of sense (8 B header + 14 B ATA Return Descriptor, `0xe005ac2c`) `[static]`. Register H2D FIS (`0x27`), NCQ tags, and response decoding live in `aap2.mem` (§§7.5–7.6). Without `aap2.mem`, custom HBA firmware needs SATL either in firmware or in the host driver `[inferred]`.

### 6.5. Completions

Handler `0xe0095d7c` `[static]`. Word `msg + 0x34`: `0x4c0020` = SCSI command, `0x4c0022` = inline reply (SMP `[inferred]`).

For `0x4c0020`:

| Field | Meaning |
|---|---|
| `+0x38` | `0` = device response; `1` = transport delivery error |
| `+0x39` | SCSI status or delivery error code |
| `+0x3a` | Sense length (`<= 0x38`) |
| `+0x3c` | Residual |
| `+0x60` | Sense data → `req + 0x318` |

When `+0x38 == 0`: statuses `0x02`, `0x08`, `0x18`, `0x28`, `0x40` map to `req+0x305 = 4` (`0x02` without sense → `0x10`; others → `0x31`). Success (`GOOD`) is handled by the RAM fast path `[inferred]`.

When `+0x38 == 1`, table `0xe0095f6c` maps PS delivery codes (hex) `[static]`:

| PS Code | `req+0x305` |
|---|---|
| `50`, `68`, `69` | `02` |
| `51` | `22` (preserves residual) |
| `52`, `5a`, `5d`, `5e`, `72` | `ff` |
| `53`, `59` | `02` + expander path check |
| `54`, `57`, `58`, `5b`, `5c`, `5f..63`, `66`, `6a`, `73`, `74`, `79` | `14` |
| `55`, `6f`, `f0` | `17` |
| `56` | `06` |
| `64`, `65`, `6b`, other | `30` |
| `67`, `6e` | `27` |
| `6c`, `6d`, `70` | `0b` if aborted (`req+0x66 != 0`), else `02` |
| `71` / `75` / `f1` | `0f` / `12` / `0e` |

No symbolic error names exist in the binary (`[unverified]`; values do not numerically match Linux `IO_*` codes). For `0x4c0022`, reply bytes start at `+0x5c` with length at `+0x5a`.

## 7. Transport Layer: AAP2 and Hardware Sequencer

### 7.1. Overview

1. Requests enter `0x9c840a9c`, dispatching on `u16 req+0`: `1` = SSP (`0x9c841768`), `6` = SATA (`0x9c8603f4`), others (`2` TMF, `5` SMP, `8, 9, 0xa`) = `0x9c861258` `[static]`.
2. Software allocates an IOST, fills it, pops a `0x40`-byte slot from `0x50 + port`, writes the frame, flushes D-cache (`cache 0x15`), and pushes the slot to post `[static]`.
3. Hardware transmits the frame, moves data via IOST/SGL/BDMA, and posts a completion event to IMQ (`0x61`, `0x62`) `[inferred]`.
4. IMQ is processed by `0x9c840d70` → `0x9c85c48c` (error/complex cases: `0x8034b774`). PHY selection within a wide port is done by hardware using `0xbf821010` `[inferred]`.

### 7.2. ITCT — Device Context (`0x60` B)

Base `gp - 0x7834`; create `0x80342ccc`, delete `0x80342f4c` `[static]`:

| Offset | Field |
|---|---|
| `+0x00` | Bit 31 valid; bit 30 SAS (`0` SATA); bit 29 `[unverified]`; `[27:24]` rate; `[15:0]` `0xffff` or request field |
| `+0x04` | `[31:30]` generation; low bits `0xa` |
| `+0x08`, `+0x0c` | SAS address lo, hi |
| `+0x10` | STP active NCQ tag mask; bit 8 set before `PACKET` (`0x9c8604ac..b8`); bit 31 during recovery (`0x80348984`) |
| `+0x14..0x5f` | Zeroed on creation |

Device tag: `[15:0]` ITCT index, `[22:19]` port, bit 23 SATA. Generation increments on deletion so stale hardware events are discarded `[inferred]`.

### 7.3. IOST — Command Context (`0x40` B, 1,024 Entries)

Address: `0x9fe40000 + idx * 0x40` on core 4 (AAP2) and `0x9c640000 + idx * 0x40` on core 2 (AAP1) — High-GSM Bank 2 (`AXI 0x00600000..0x0067ffff`, 512 KiB). Alloc `0x9c846884`, free `0x9c8468ec`, per-device list `0x9c846970`/`0x9c8469c0` `[static]`.

**Cached `kseg0` only + explicit D-cache operations `[verified]`:** across all six stock images (`ILA`, `aap1.mem`, `aap1_zmr.mem`, `aap2.mem`, `aap2_zmr.mem`, `firmware.stp`), High-GSM Bank 2 is accessed **exclusively** via `kseg0` (`0x9c6x`/`0x9fex`, 680+ accesses) and **never** via uncached `kseg1` (`0xbc6x`/`0xbfe0..7`, 0 accesses). On live P212 hardware (HP ProLiant DL180 G6 12-LFF), writing `IOST[21]` through `kseg1` (`0xbc640540`) did not persist (readback returned garbage `0 0 200140 10c`, whereas `ITCT[11]` in Low-GSM `0xbc470420` read back bit-for-bit accurately), causing HSST to immediately return to `IDLE` and report `IMQ op0 w2=0x8000` across all attached targets (SAS, SES, and SATA). Stock `aap2.mem` writes back the cache line with `cache 0x15` after writing (`0x9c84187c..9c841964`, `0x9c860514`, `0x9c86076c`) and invalidates it with `cache 0x11` before reading `IOST[3]` (`0x80347b6c`, `0x80347fd8`, `0x80348378`, `0x80349490`). Only the first `0x20` bytes are cache-flushed (words `+0x20..+0x2c` are also zeroed on creation, `0x9c841918..24`), defining the hardware portion `[inferred]`:

| Offset | Hardware Portion |
|---|---|
| `+0x00` | SSP COMMAND `0xc00c0000`; STP `0xc0040000`; TMF/SMP `0xc0100000` (flags below) |
| `+0x04` | `[31:16]` ITCT + gen; bit 8 = SGL mode; `[3:2]` gen; `[1:0]` data address space (`0` DDR, `1` host, `2` GSM) |
| `+0x08` | Transfer length (`req+0x30`) |
| `+0x0c` | Bytes transferred (`residual = +0x08 - +0x0c`; initialized to `0`) |
| `+0x10` | Data `addr_lo` (`req+0x3c`), or `0` for SGL |
| `+0x14` | Data `addr_hi` (`req+0x38`), or BST SGL reference (§7.8) |
| `+0x18` | `req+0x40` (`0` in all traced calls) |
| `+0x1c` | `0` |

Word `+0x00` flag bits `[static]`:

| Bit | Meaning |
|---|---|
| 29 | Data-In / read from drive (`req+0x2e == 1`) |
| 20 | Non-data: `len == 0`, plus STP protocols 1, 2, 4 (`0x9c8602dc..318`) |
| 21 | `req+0x2d` bit 0 (`0x9c860320..38`); set by SATL for ATA PASS-THROUGH `CK_COND` (`0x9c8633c0..cc`, `3540..4c`) `[verified]`: for Non-Data and DMA commands hardware delivers `op0 0x80000200` with D2H FIS (`hdr+0x2c` + `0x7f`); for PIO Data-In (SATA 3.x §11.7 has no trailing Register D2H FIS) hardware delivers `op0 0x00000200` without a frame (stock fast-path `0x9c85c39c` → `fis_len = 0`, SATL `0x9c8641c4..0x9c8642b4`) |
| 28 | Always set for SSP COMMAND (`0x9c8418a4`), never set for STP (`0x9c860528..48`); exact HW effect `[unverified]` — replicate verbatim |

| Offset | Software Portion |
|---|---|
| `+0x28`, `+0x2c` | TMF target and function |
| `+0x30`, `+0x31` | Reply queue, generation |
| `+0x32` | Flags (bit indices): 0 active, 1 TMF, 2 SMP, 3 aborting, 4 SATA, 5 NCQ, 6 `READ LOG EXT` |
| `+0x33` | Error code |
| `+0x34` | Upper-layer context |
| `+0x38` | Retry counter (`< 3`) |
| `+0x3a`, `+0x3c`, `+0x3e` | LUN, next, prev |

Hardware caches IOST entries. On free/abort (`aap2.mem` `0x9c85bf3c..0x9c85bf78`), invalidate strictly **after** reading any needed fields and zeroing word 0: `IOST[0] ← 0`, `cache 0x15`, wait until `(0xbf821048 & 0x10000) == 0`, write `0xbf821048 ← 0x10000 | idx`, wait until bit 16 clears `[static]`. Stock firmware never touches `0xbf821048` before writing a new command or before reading `IOST[3]`.

### 7.4. SSP Frames

**COMMAND (`0x9c841768`) `[static]`:**

| Slot Offset | Contents |
|---|---|
| `+0x00` | `0xb0020106` |
| `+0x04`, `+0x06` | `u16` ITCT and IOST (each with generation in `[15:14]`) |
| `+0x08` | `0xffff001c` (28-byte IU length; `0xffff` = Target Port Transfer Tag `[inferred]`) |
| `+0x0c` | `u32` ITCT with generation (`0x9c8417f0`) |
| `+0x10` | 8-byte LUN (`req+0x10`) |
| `+0x18` | Task attribute `[10:8]`, priority `[14:11]` (`req+0x2c`, `req+0x2d`) |
| `+0x1c` | 16-byte CDB (`req+0x1c`) |

Direction and transfer length come from IOST (`+0x00` bit 29, `+0x08`), not the frame slot. Max CDB length is 16 bytes.

**TASK (`0x9c85fedc`) `[static]`:** `+0x00 = 0xb0020116`, `+0x0c` = `u32` ITCT with generation (`0x9c8600b4`), LUN at `+0x10`, TMF function at `+0x18[23:16]`, managed task tag at `+0x1c..+0x1d` in **16-bit big-endian** (`0x9c860120..30`, e.g., tag `0x8011` stored as bytes `80 11`, unlike the device ITCT tag in `+0x0c` which is LE for the sequencer; leave `+0x1e/+0x1f` zero `[inferred]`). On command error, AAP2 issues `ABORT TASK` (`0x9c85c094`).

**Response IU (`0x803485a4`):** buffer `+0x0a[1:0]` DATAPRES, `+0x0b` SCSI status, `+0x10` sense length, `+0x14` response length, payload at `+0x18` (up to `0x20` B sense propagated upward) `[static]`.

### 7.5. STP: Register H2D FIS

Submission at `0x9c8603f4` `[static]`:

| Slot Offset | Contents |
|---|---|
| `+0x00` | `0xb0020200` OR protocol bits |
| `+0x04`, `+0x06` | ITCT and IOST with generation |
| `+0x08` | Length `0x14`; for NCQ, OR `tag << 16` |
| `+0x0c` | `u32` ITCT with generation (`0x9c860504`) |
| `+0x10` | 20-byte FIS from `req+0x10` |

Protocol codes (`req+0x2c`):

| Code | Protocol | Evidence | Slot / IOST Differences |
|---|---|---|---|
| 1 | SRST assert (C=0, Control=4) | `0x803410f4..1130` | `\|0x800000`, non-data |
| 2 | SRST deassert (C=0, Control=0) | `sat_events.c`, `0x9c863f8c..4008` | `\|0x80000` (`\|0x800` if NCQ error), non-data |
| 4 | Non-data (`EF`, `B0`, `40`, `E7`/`EA`, `E0`, `E5`) | `0x8033f1d4..`, `f2b4..`, `407fc..`, `40fa0..` | IOST non-data |
| 5 | PIO (`EC`, `A1`, `E8`, `92`) | `0x9c86796c..`, `76ac..`, `3788..`, `395c..` | None |
| 6 | DMA (`C8`/`CA`, `25`, `35`, `3D`) | `0x9c861f60..2048`, `240c..450` | None |
| 7 | NCQ (`60`/`61` FPDMA QUEUED) | `0x9c861e78..f2c` | `\|0x00200000`, `tag << 16` in `+0x08` |
| 8 | `DEVICE RESET` (`08`) | `0x80341198..1b0` | `\|0x80000`, aborts all device commands |
| 9 | `PACKET` (`A0`) | `0x9c861660..a8`, `7834..48` | `0xb0120200`, `ITCT+0x10 \|= 0x100` |

`req+0x2e`: `1` = read, `2` = write. Code `3` not observed. ATA PASS-THROUGH maps protocol via table `0x9c872454` (16 halfwords `[unverified]`). `READ LOG EXT` (`0x2F`) during NCQ error recovery adds `|0x80800` to slot word 0 and flag `0x40` to IOST (`0x9c860284..a8`) `[static]`.

**PIO and DMA are identical to hardware `[static]`:** codes 5 and 6 emit identical slots and IOSTs — the sequencer follows the drive's PIO Setup or DMA Activate FIS automatically `[inferred]`.

**ATAPI CDB delivery `[static]`:** the `0xA0` FIS saves the 16-byte CDB in SATL context `+0xd8` (`0x9c861668..a0`); on event `0x4c0028` (`0x9c866a80..90`), `0x9c86905c` sends a Data FIS (`0x46` + CDB at byte 4) with slot word 0 `0xb00a0200`, reusing the `PACKET` command's IOST and setting `+0x08 = cdb_len + 4` (`0x9c86068c..e0`).

**NCQ FIS (`sat_cmd.c`, `0x9c861e78..f2c`) `[static]`:**

| FIS Byte | Value |
|---|---|
| 0, 1 | `0x27`, `0x80` (C bit) |
| 2 | `0x60` read, `0x61` write |
| 3, 11 | Sector count lo, hi |
| 4..6, 8 | LBA `[7:0]`, `[15:8]`, `[23:16]`, `[31:24]` |
| 7 | `0x40` (`0xC0` with FUA) |
| 12 | `tag << 3` |

**NCQ tag allocation is software-driven (`0x9c866ca8`) `[static]`:** SATL tracks queue depth mask (`+0x00[4:0]`), active count (`+0x04`), and a 32-entry table (`+0x34`), rotating from the last tag (`0x9c866e98..eb0`), writing byte 12 at `0x9c866edc`, and serializing NCQ vs. non-NCQ commands (`0x9c866d3c..e2c`). Hardware tag equals `FIS[12] >> 3` (`0x9c8605d0..600`).

### 7.6. SMP Frames

`0x9c86070c`: inline request uses `0xb0000000 | type` (first 4 bytes in the slot header, up to 52 B total payload excluding the 4-byte hardware CRC); indirect uses `0x90000000 | …` (up to 1028 B via DDR) with source flag `0x40000000` (GSM) or `0x48000000` (PCIe) `[static]`. Replies decoded by `0x80348334`: hardware strips the 4-byte trailing CRC and places the first 4 bytes at `hdr+0x2c`, so a SAS-1.1 3G `SMP DISCOVER` response (56 B on wire) is delivered as 52 B `[verified]`.

### 7.7. IMQ Events and Completions

16-byte IMQ entry `[static]`: `+0x00` opcode `[4:1]` & PHY `[10:8]`; `+0x04` ITCT; `+0x06` IOST + gen; `+0x08` status (bit 31 = received frame attached); `+0x0c` frame header offset (ring `0x7e`). Frame header: `+0x00[15:0]` length, `+0x04` bit 30 = payload buffer present, `[22:0]` buffer offset (ring `0x7f`). Return both slots after handling.

**SATA FIS stitching `[verified]`:** For SATA FISes (`D2H`, `SDB`, etc.) on both direct SATA links and behind a SAS expander, the first 4 bytes reside in `hdr+0x2c` and the remaining bytes in the ring `0x7f` buffer (same split as SMP replies, `0x80348334..0x80348468`). Note that `hdr[0]` bit 16 marks a physical SAS link (not the frame protocol), so hardware sets bit 16 = 1 on STP FISes arriving through a SAS expander as well; stock `aap2.mem` only tests bit 16 on unsolicited frames (`op3 0x80000040`, `0x8034ab1c`), never on command responses (`0x80347c0c..cb4`, `0x80348dd8`, `0x80348b9c`). IDENTIFY frames reside inline in the header starting at `+0x10`; SSP responses reside wholly in the ring `0x7f` buffer.

| Opcode | Handler | Meaning |
|---|---|---|
| 0 | `0x80349458` | Command completion or received frame |
| 1, 2, 5 | `0x80349af0`, `9ffc`, `afa8` | Connection or transfer error |
| 3 | `0x8034aa64` | IDENTIFY, initial D2H FIS, SMP response, async SDB |
| 4 | `0x8034b2a4` | Sequencer fault: dumps `P+0x30c8..d0`, issues `P+0x3030`, resets link |
| 6 | `0x8034b250` | Stalled BDMA descriptor slot (code `0x65`); alternate layout below |

**Opcode 6 (`0x8034b250` → `0x803477b8..86c`) `[static]`:** `+0x04` holds the ring `0x7b..0x7d` slot (not ITCT/IOST), `+0x08` status (only `1` seen `[inferred]`). Reads IOST tag from slot `+0x18` and returns the slot to free ring `0x7b` (DDR), `0x7c` (host), or `0x7d` (GSM) per `IOST+0x04[1:0]`.

**Opcode 0 statuses:**

| Status | Event | Handler | Upper Message |
|---|---|---|---|
| `1` | SSP GOOD (no frame) | `0x9c846a3c` | `0x4c0020` |
| `0x200` | SATA success | `0x9c85c39c` | `0x4c0023` + residual |
| Bits `4:1` | SSP Response or TMF reply frame | `0x803485a4`, `7f80` | `0x4c0020` |
| Bit `8` | Error D2H or SDB (`0xA1`) FIS | `0x80348dd8` | `0x4c0024` (code `0x64` + full FIS) |
| Other | Unknown | `0x803479dc` | `0x4c0025` |

**Opcode 0 status priority (`0x80349458..0x803496d8`) `[static]`:** checked strictly in order; first match wins:

1. `0x200` or `1` — success;
2. bit 17 — SSP response or TMF reply (error if no frame attached);
3. bits `4:1` with frame — SSP response or TMF reply;
4. bit 8 — ATA error (D2H or SDB `0xA1` FIS);
5. bits `5, 6, 7` — success (for SATA, bit 6 is delivery error `0x51`; on an expander port with bit 6, wait for connections to drain via `P+0x2000` bit 11, `P+0x2008[26:24]` not in `{3, 4, 7}`, and `P+0x30c4[3:0] == 0`, then clear bit 11);
6. otherwise — do not complete the command; return frame slots only.

**Deferred-error events `[static]`:** Some error opcodes are followed by a final command completion from the sequencer; the IOST must not be freed until that final completion arrives:

| Opcode | Status | Action |
|---|---|---|
| 1 | `0x22` (no frame) | Success |
| 1 | `0x24`, `0x25` | Ignore |
| 1 | `0x21` | Complete only if non-SATA |
| 1 | `0x1224`, `0x1322`, `0x1622` | Record deferred error; wait for completion |
| 2 | `0x25`, `0x3034` | ATA error |
| 2 | any other with entry word 0 bit 11 set | Record deferred error; wait for completion |
| 5 | `0x55` | Complete only if SATA |
| 5 | `0x1352`, `0x1554` | Record deferred error; wait for completion |
| 1, 2, 5 | all others | Complete command with error |

**Opcode 3 (`0x8034aacc..0x8034af80`) `[static]`:** two exact matches first, then bit checks strictly in priority order ("error" completes the command, or records a deferred error if bit 21 is also set):

| Status / Bit | Meaning |
|---|---|
| `0x80010040` | SMP response |
| `0x80000040` | Unsolicited frame: IDENTIFY, initial D2H FIS, async SDB |
| Bit 26 | Sequencer dropped PHY commands → transport reset (`0xbf821034`) |
| Bit 1 | Record deferred error; wait for completion |
| Bit 5 | Ignore |
| Bit 9 | Error |
| Bit 11 | Error during NCQ recovery → clear device NCQ-error flag, handle as error |
| Bit 10 | Error |
| Bit 13 | Recovery aborted → clear NCQ-error flag, transport reset (`0xbf821034`) |
| Bit 14 | Ignore |
| Bit 15 | Error |
| Bits 17..19, 22..25 | Ignore |
| Bit 27 | Async SDB (with bit 21 and non-SDB frame → ATA error) |
| Bit 21 | ATA error (dropped if no frame and no command, `0x8034af3c`) |

**NCQ error (`0x80348b9c`):** sets device NCQ-error flag, locates the PHY carrying the connection (on a wide port, any lane where `P+0x30d8[15:0]` equals the ITCT tag and `P+0x303c` bit 1 is set), releases the connection by writing `1` to `P+0x303c`, and sends the FIS up so SATL issues `READ LOG EXT` (`0x2F`) `[inferred]`.

Hardware status → delivery code (`msg+0x39`, §6.5, all hex) `[static]`:

- **Opcode 1:** `21→52`, `22→ok`, `23→5e`, `26→55`, `123→73`, `223→5d`, `423→5c`, `823→56`, `1023→5b`, `1124→5f`, `1224→a1`, `1322→a2`, `1324→54`, `1524→66`, `1622→a3`, `1624→55`, `1a24→63`, `1c24→62`, `2023→6a`, `4023→5a`, `8023→59`, `10023→58`, `20023→57`.
- **Opcode 2:** `21→68`, `22/24→a4`, `23→5e`, `25→64|5e`, `26→55`, `30→52`, `31→a5`, `39→75`, `1123→59`, `1134→5f`, `1223→5a`, `1234→a1|60`, `1323→6a`, `1334/1335→54`, `1423→5b`, `1523→56`, `1534→66`, `1623→5c`, `1634/1636→55`, `1723→5d`, `1823→55`, `1923→58`, `1a23→57`, `1a34→63`, `1b34/2034→65`, `1b37/1c34→61`, `3034→SATA error w/ FIS`.
- **Opcode 5:** `53→5e`, `55→68`, `57→55`, `58→6b`, `1153→59`, `1154→5f`, `1253→5a`, `1254→a1`, `1352→a2`, `1353→6b`, `1354→54`, `1453→5b`, `1553→56`, `1554→66`, `1652→a3`, `1653→5c`, `1654→55`, `1753→5d`, `1754→6b`, `1853→55`, `1953→58`, `1a53→57`, `1a54→63`, `1b53→6a`.

Symbolic names (`OPEN_REJECT`, `BREAK`, `NAK`, etc.) are absent from the binary `[unverified]`.

### 7.8. Data Buffers, SGLs, and Address Spaces

Identical for SSP (`0x9c841768`) and STP (`0x9c8603f4`); constructed in IOP `StartIO` (`iop 0x98a356d0..a78`) `[static]`.

**Address space (`req+0x35` → `IOST+0x04[1:0]`):** applies to the entire command (cannot mix spaces in one SGL `[inferred]`):

| Code | Memory | Address Encoding |
|---|---|---|
| 0 | Controller DDR | `addr & 0x3fffffff`, `hi = 0` |
| 1 | Host RAM (PCIe) | Full 64-bit `lo` / `hi` |
| 2 | GSM | `addr & 0x007fffff`, `hi = 0` |

**Buffer kind (`req+0x34`):**

| Code | Meaning | IOST Fields | Reference |
|---|---|---|---|
| 0 | Single contiguous buffer | Bit 8 = 0; `+0x10` lo, `+0x14` hi | `iop 0x98a359bc..d4` |
| 1 | No data | `+0x08 = 0`, word `+0x00` bit 20 set | `iop 0x98a35a00` |
| 2 | SGL | Bit 8 = 1; `+0x10 = 0`, `+0x14 = BST ref` | `iop 0x98a35950` |

`+0x10` in SGL mode is likely an initial byte offset into the list (matching BDMA descriptors `[inferred]`); stock always writes `0`.

**SGL entry (16 B, little-endian, `iop 0x98a3586c..e8`) `[static]`:**

| Offset | Field |
|---|---|
| `+0x0` | `addr_lo` |
| `+0x4` | `addr_hi` |
| `+0x8` | Length in bytes (up to `0x00ffffff`, `text_set_sg` `iop 0x98a33938`) |
| `+0xc` | Flags: bit 30 (`0x40000000`) = last entry; bit 31 (`0x80000000`) = chain link; `0` = normal |

- **Last entry:** bit 30 (`0x40000000`) terminates the SGL.
- **Chain link:** bit 31 (`0x80000000`): `+0x0 = next_seg_addr & 0x3fffffff`, `+0x4 = 0`, `+0x8 = next_seg_entries * 16` (carries no payload).
- **Segment limit:** `0x40` entries (63 data + 1 chain entry into a second segment, `iop 0x80878094..27c`). More than two segments is untested `[unverified]`.
- **Discard address `ffffffff:ffffffff`:** passed unmasked on reads (likely sink/discard `[inferred]`); substituted with DDR `0x02000000` for write opcodes `2A`, `8A`, `0A` `[static]`.
- Stock firmware keeps the SGL itself in DDR even when data buffers reside in host RAM `[static]`.

**BST reference allocation (`iop 0x98a27e50`) `[static]`:**

1. Allocate an 8-byte BST entry in pool 0 (DDR table at `0xbf810028/2c`), type 0.
2. Uncached write `lo = sgl_addr & 0x3fffffff`, `hi = 0` (`sgl_addr` must be 4-byte aligned).
3. Form `ref = (type << 23) | (pool << 21) | index` (equals `index` for pool 0, type 0).
4. Write `0xbf81003c ← ref | 0x01000000` and poll until bit 24 clears.
5. Store `ref` in `req+0x38`. On completion, free entry (`lo = next | 1`, `hi = 0`, `iop 0x98a36878`).

**Cache maintenance `[static]`:** write back SGL (`N * 16` B, `iop 0x98a36c04`) and first `0x20` B of IOST (`cache 0x15`) before posting; invalidate hardware IOST cache before reuse (§7.3); write back/invalidate any DDR data buffers `[inferred]`.

```c
/* Reconstructed from iop 0x98a356d0..a78 and 0x9c8603f4..5b4. */
struct sgl_elem { u32 lo, hi, len, flags; };              /* LE; 0x40000000 last, 0x80000000 chain */

/* n <= 0x40; data buffers in host RAM */
for (i = 0; i < n; i++)
    sgl[i] = (struct sgl_elem){ lo32(seg[i].pa), hi32(seg[i].pa), seg[i].len, i == n - 1 ? 0x40000000u : 0 };
dcache_wback(sgl, n * 16);

bst[idx].lo = (u32)sgl & 0x3fffffff;  bst[idx].hi = 0;     /* uncached store */
ref = idx;                                                 /* pool 0, type 0 */
w32(0xbf81003c, ref | 0x01000000);
while ((r32(0xbf81003c) & 0x01000000) && --budget) { }     /* bounded timeout */

iost->w0 = 0xc0040000 | (is_read ? 0x20000000 : 0);        /* SSP: 0xd00c0000 | ... */
iost->w1 = (itct_tag << 16) | 0x100 | (gen << 2) | 1;      /* SGL, space 1 = host */
iost->len = total;  iost->done = 0;
iost->lo = 0;  iost->hi = ref;  iost->w6 = 0;  iost->w7 = 0;
dcache_wback(iost, 0x20);
```

For a single contiguous buffer, omit BST and bit `0x100` in `w1`, placing `addr_lo` / `addr_hi` directly in `iost->lo` / `iost->hi`.

Because the sequencer posts BDMA descriptors into rings `0x63..0x7c` (§3.2) `[inferred]`, BDMA and hardware input FIFOs `0..17` ([`pm8011-pcie-dma.md`](pm8011-pcie-dma.md) §4.2) must be initialized before the first data transfer. Stock firmware detects stalls in watchdog `0x9c841248` via `P+0x2008[26:24]`, ring `0x7b`/`0x7c` fill, and `P+0x30c4` bit 9 `[static]`.

## 8. Comparison with Linux `pm8001`

| Topic | P212 Stock Firmware | Linux `pm8001` | Match |
|---|---|---|---|
| MBIC windows | `0xbf860000`, `0xbf870000` | `0x060000`, `0x070000` `[verified]` | Same offsets |
| GSM RAM / cfg | `0x400000` / `0x700000` | `0x400000` `[unverified]` / `0x700000` `[verified]` | Same |
| PHY windows | `0x30000`, `0x40000`, stride `0x4000` | Same offsets `[unverified]` | Same |
| PHY counters | `0x1030..0x1044` | From `0x1034` `[unverified]` | Same |
| PHY enable | PS op 8 | IOMB `PHYSTART=4`, `PHYSTOP=5` `[verified]` | Different protocol |
| Link / hard reset | AAP2 `0x80343060` codes 1, 2 (§5.10) | `LOCAL_PHY_CONTROL=0x19` `[verified]` | Same role, different protocol |
| PHY up / down | `0x2001`, `0x1070`, `0x1220` | `HW_EVENT` 4, 5, 7 `[verified]` | Different protocol |
| SSP I/O | GSM slot + IOST (§7.4) | `SSPINIIOSTART=6` `[verified]` | Different protocol |
| SATA I/O | SCSI CDB from IOP, FIS built on AAP2 | `SATA_HOST_OPSTART=23`, host FIS `[verified]` | Opposite side SATL |
| TMF | Type-2 descriptor | `SSPINITMSTART=7` `[verified]` | Similar fields, different format |
| SAS / SATA type | Mask in `0x1070` | SAS/SATA PHY UP events `[verified]` | Same distinction |

Conclusion: **`pm8001` is useful as a hardware register reference, not as a description of P212's internal firmware protocol.** Hardware blocks are shared; the IOMB queue protocol belongs to PMC's standard HBA firmware rather than HPE's Smart Array stack.

## 9. Custom Firmware Architecture: Is `aap2.mem` Required?

**No `[inferred]`:** Custom Rust firmware does not need to run the `aap2.mem` executable. However, it still requires the 512-word **WCS** microcode table extracted from the user's own stock image (`rev 2` at `aap2.mem` offset `0x31450`, §5.7) `[inferred]`.

Why the `aap2.mem` executable is unnecessary:
- AAP2 is an ordinary MIPS32r2 core with no exclusive SAS MMIO: `0xbf82…`, `0xbf83…`, GSM, and rings are globally accessible (IOP reads PHY registers directly, §5.4) `[static]`.
- Every PHY bring-up and frame submission step is plain MMIO + GSM struct manipulation (§§5 and 7).
- Polling `P+0x1024` and IMQ rings avoids per-core IRQ routing complexity `[inferred]`.

Required board/vendor inputs:

| Input | Source | Handling |
|---|---|---|
| WCS (512 words per silicon rev) | User's `aap2.mem` (`0x31450` for rev 2, §5.7) | Extract locally, verify SHA-256; never commit to repo |
| CLD & backplane LF tables | Flash `0x2b8000`, `0x2f0000` | Read from card flash (§5.6) |
| Baseline SERDES overrides | `initstring` key 6 (§5.12) | Apply before SAS block init |
| BDMA BST & input FIFOs `0..17` | Firmware-managed (§7.8) | Initialize before first data command |
| Board SAS address | `boot_cfg` / handoff | Read from card |
| GSM ITCT, IOST, and rings | Firmware-managed | Respect ILA's queue #9 slot range |

Incremental bring-up sequence `[inferred]`:

1. Read-only probe: `0xbf800024`, `P+0x1028`, `P+0x1010`, error counters (§5.4).
2. Apply `initstring` key 6 (§5.12), SAS block init, and WCS load (§5.7) on one PHY (verify `P+0x3020` bit 31 clears).
3. Start PHY at 1.5 Gbit/s (§5.8) (verify `P+0x1028` bit 3, then IMQ opcode 3).
4. SATA: non-data command, single-sector READ to DDR (protocol 6, space 0), then to host RAM (space 1), then via SGL (§7.8).
5. SAS: SSP `TEST UNIT READY` and `INQUIRY`.
6. Enable 3.0 and 6.0 Gbit/s with DFE and CLD, then NCQ.

## 10. Open Questions

**Requires live hardware testing:**

1. SGL limits beyond stock: `> 2` segments, `> 0x40` entries per segment, SGL stored in host RAM, unaligned buffers, and `ffffffff:ffffffff` discard address (§7.8).
2. Effect of `IOST+0` bit 28 (always set on SSP, never on STP, §7.3).
3. Board-specific `initstring` records stored in SEEPROM (§5.12).

**Not recoverable from static disassembly alone:**

4. HSST WCS sequencer instruction set architecture (tables and boundaries are known, §5.7; opcodes are not).
5. Contents of rings `0x58 + phy` and `0x60` (seeded at startup and never touched by CPU afterward, §3.2).
6. Symbolic names for IMQ error codes (§7.7) and exact physical meaning of `P+0x1024`, `P+0x2000`, `P+0x2030`, and analog bitfields (§§5.6, 5.12).

**Recoverable statically (lower priority):**

7. ATA PASS-THROUGH protocol table at `0x9c872454` (32 bytes `.rodata`).
8. Instruction-level diff of `aap2_zmr.mem` and ZMR RAM stubs (`0x9fe34628`, `0x9fe344bc`).
