# HPE Smart Array P212 Stock Firmware 6.64 Image Map and Format

Engineering specification of the 4 MiB `firmware.bin` image from the official HPE package `CP027071` (`hp-firmware-smartarray` 6.64).

- **File:** `firmware.bin`, 4,194,304 B (`0x000000..0x3fffff`).
- **SHA-256:** `f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286`.
- **Methodology:** Strictly static analysis (without executing the image or `ccissflash`), supplemented by live-card readback checks where explicitly marked.
- **Tooling:** Parsing, checksum verification, unpacking, and image assembly are implemented in `pm8011-fwtool` ([`tools/rust/crates/pm8011-fwtool/`](../../tools/rust/crates/pm8011-fwtool/)).

All numeric offsets are file offsets unless explicitly labeled `VMA`.

**Verification tags:**
- `[verified]` — confirmed on live hardware.
- `[static]` — directly observed in disassembly or binary dump.
- `[inferred]` — deduced from multiple observations; not directly proven.
- `[unverified]` — not yet established or hypothesis; verify before relying on it.

---

## 1. Overall Partition Map

| Offset | Size | Contents |
|---|---|---|
| `0x000000` | 64 KiB | **ILA bootblock** `02.31` (MIPS32r2 LE), VMA `0xbfc00000` |
| `0x00e9d8` | — | ILA `.bss` zero-fill table |
| `0x00ea20` | 36 B | ILA `cinfo` table: 3 copy/decompress entries for `.data` (§4) |
| `0x010000` | 256 B | `SANDMAN\n\rBB=2.00\n\rFW=6.63` header + copyright |
| `0x010100..0x0a1abd` | 596,414 B | **CPQ_LZH `firmware.stp`** — IOP core ELF (FFR) |
| `0x0afd00..0x188700` | ~887 KB | Uncompressed MIPS image, VMA `0xe0000000` |
| `0x1c0000..0x1c0a11` | 2,578 B | **CPQ_LZH `HOSTINIT.TMP`** — x86 Option ROM |
| `0x1c6000..0x1db01a` | 86,043 B | **CPQ_LZH `orca.tmp`** — ORCA configuration utility |
| `0x1e5f00`/`0x1f6000` | 256 B | Markers; `0x1f6000` = ASCII `"FFFFFFFF" \r\n` |
| `0x200000..0x233d6f` | 212,336 B | **CPQ_LZH `aap2.mem`** — AAP2 core ELF (FFR) |
| `0x240000..0x265f76` | 155,511 B | **CPQ_LZH `aap2_zmr.mem`** — AAP2 core ELF (ZMR) |
| `0x280000` | ~16 KiB | **initstring / `boot_cfg`** `00 a5 5a 96 69 …`: platform parameters for ILA |
| `0x290000..0x29db0b` | 56,076 B | **CPQ_LZH `aap1.mem`** — AAP1 core ELF (FFR) |
| `0x2a0000..0x2ada35` | 55,862 B | **CPQ_LZH `aap1_zmr.mem`** — AAP1 core ELF (ZMR) |
| `0x2b0000` | 16 B | ASCII `"FFFFFFFF" \r\n` |
| `0x2c0000..0x2e6190` | 156,049 B | **CPQ_LZH `flash.tmp`** — Flashlight FPGA bitstream |
| `0x300000..0x33ffff` | 256 KiB | Empty (`0xFF`) |
| `0x340000..0x369bff` | 171,008 B | **PCI Option ROM** (Legacy x86 + EFI), matches live card Expansion ROM dump `[verified]` |
| `0x37ff00`/`0x38ff00` | 1 B | End-of-64-KiB-sector service bytes (`0x64`, `0xd1` at `0x37ffff`/`0x38ffff`) |
| `0x3f0000` | 256 B | Copy of `SANDMAN BB=2.00 FW=6.63` header |
| `0x3fffdf`/`0x3fffff` | 1 B | Service marker bytes (`0xdf`, `0x1f`) |

Remaining regions are filled with `0xFF` (erased NOR flash) or `0x00`.

### Why ILA Searches for Preferred / Alternate Images

ILA (Initial Loader/Authenticator `02.31`) is the first code executed at `0xbfc00000` (MIPS reset vector). Unpacked `.rodata` strings show the image selection logic:
`Preferred img:`, `Found Flashlight`, `Preferred image verification failed`, `Both preferred and alternate images failed verification - ABORTING`. ILA verifies the checksum of the preferred image; on failure, it falls back to the alternate bank (second flash bank at base `0x98410000` vs. `0x98010000`, see §3). Key headers and tables relied upon by ILA:

- `0x00e9d8` / `0x00ea20` — crt0 tables: `.bss` zeroing and `cinfo`, which populates ILA strings and initialized data into SRAM at `0x9fc1d000+` (§4).
- `0x010000` / `0x3f0000` — ASCII `SANDMAN` headers with BB/FW versions.
- `0x280000` — `boot_cfg` / initstring: ILA recognizes it by `0xa55a9669` at offset `+1` (`0xbfc0d0a0`) and reads the FFR/IOP entry point from `+0x1058` (BE32); see [`pm8011-memory-uart-boot.md`](../registers/pm8011-memory-uart-boot.md) §2.6.

---

## 2. CPQ_LZH Container Format

The image contains 8 CPQ_LZH containers. The magic is exactly 7 ASCII bytes `43 50 51 5f 4c 5a 48` (`"CPQ_LZH"`). Any apparent 8th character (such as `H`, `a`, `f`) is simply the first letter of the component filename (`HOSTINIT`, `aap…`, `firmware`), not part of the magic.

Besides the 8 containers, the image contains 4 string literals `"CPQ_LZH\0"` (for example, `0x00eae6` in ILA `.data`). A real container is distinguished by a non-empty printable ASCII NUL-terminated filename starting at `+0x07` and a non-zero unpacked size at `+0x19`.

### 2.1. Header (29 bytes before compressed stream)

| Rel. offset | Type | Field |
|---|---|---|
| `+0x00` | `char[7]` | `magic` = `"CPQ_LZH"` |
| `+0x07` | `char[13]` | `name` — NUL-terminated and NUL-padded component name |
| `+0x14` | `u8` | Varies; semantics unknown (§7) |
| `+0x15` | `u16` | `0x0000` in all 8 containers |
| `+0x17` | `u16 LE` | `0x307b` in `.stp` and all `.mem`; `HOSTINIT.TMP` `0x30e5`, `orca.tmp` `0x2c61`, `flash.tmp` `0x3a59` |
| `+0x19` | `u32 LE` | **Uncompressed size in bytes** |
| `+0x1d` | … | Compressed bitstream |

Decompressing all 8 containers yields the exact size recorded at `+0x19` `[static]`:

| `name` | Container | Uncompressed | Stream length | End (exclusive) |
|---|---|---|---|---|
| `firmware.stp` | `0x010100` | `0x11918d` = 1,151,373 | `0x0919a1` | `0x0a1abe` |
| `HOSTINIT.TMP` | `0x1c0000` | `0x002000` = 8,192 | `0x0009f5` | `0x1c0a12` |
| `orca.tmp` | `0x1c6000` | `0x033e65` = 212,581 | `0x014ffe` | `0x1db01b` |
| `aap2.mem` | `0x200000` | `0x06bd53` = 441,683 | `0x033d53` | `0x233d70` |
| `aap2_zmr.mem` | `0x240000` | `0x04e2cb` = 320,203 | `0x025f5a` | `0x265f77` |
| `aap1.mem` | `0x290000` | `0x01cff5` = 118,773 | `0x00daef` | `0x29db0c` |
| `aap1_zmr.mem` | `0x2a0000` | `0x01cb53` = 117,587 | `0x00da19` | `0x2ada36` |
| `flash.tmp` | `0x2c0000` | `0x031278` = 201,336 | `0x026174` | `0x2e6191` |

Independent boundary verification: every stream end lands within the final 256 bytes of its non-empty image region (`0x0a1b00`, `0x1c0b00`, `0x1db100`, `0x233e00`, `0x266000`, `0x29dc00`, `0x2adb00`, `0x2e6200`), followed by padding. There is no compressed stream length field in the header. A buffered bit reader may read up to 1–2 trailing bytes beyond the exact bit end, so tooling verifies stream lengths within a 2-byte tolerance and validates output by SHA-256.

### 2.2. Decompression Algorithm: LZHUF (1989)

The uncompressed runtime image locates containers by scanning for `"CPQ_LZH"` in `sub_e0052404` (VMA `0xe0052404`, string `"CPQ_LZH"` at `0xe00524bc`, 7-byte `memcmp` over the partition), then invokes the decompressor (`jal 0xe006f2a8` → `jal 0xe0095184`). In ILA, LZH decompression is at `0xbfc03cf0` `[static]`.

The algorithm is classic adaptive **LZHUF** (Haruyasu Yoshizaki, 1989): LZSS with symbols encoded by an adaptive Huffman tree. Confirmed by decompressing all 8 containers `[static]`:

| Parameter | Value |
|---|---|
| Ring buffer `N` | 4096 bytes, pre-filled with `0x20` |
| Initial write index `r` | `N - F` = 4036 |
| Max match length `F` / `THRESHOLD` | 60 / 2 (match lengths 3..60) |
| Symbol alphabet `N_CHAR` | 314: `0..255` literals, `256..313` length `c - 253` |
| Tree nodes `T`, root `R` | 627, 626 |
| `MAX_FREQ` | `0x8000`: tree is rebuilt when root frequency reaches this value |
| Bit order | MSB-first within each byte |

Symbol decode descends from `son[R]`: while `node < T`, `node = son[node + bit]`. The tree is updated after each symbol.

Back-reference decode: after a length symbol, read 8 bits `i`. The upper 6 bits of the distance are `d_code[i]`; then read `d_len[i] - 2` more bits so the lower 6 bits of the accumulated `i` form the lower 6 bits of the distance. Source index is `(r - pos - 1) & 0xfff`.

| `i` | `d_code` | `d_len` |
|---|---|---|
| `0x00..0x1f` | 0 | 3 |
| `0x20..0x4f` | 1..3 (step 16) | 4 |
| `0x50..0x8f` | 4..11 (step 8) | 5 |
| `0x90..0xbf` | 12..23 (step 4) | 6 |
| `0xc0..0xef` | 24..47 (step 2) | 7 |
| `0xf0..0xff` | 48..63 (step 1) | 8 |

Manual spot-check example: the `HOSTINIT.TMP` stream starts with `f0 9b 65`; the first 9 bits `1 1110 0001` decode to `0x55` on the initial tree, and the next 8 bits decode to `0xaa`. All five ELF streams begin with `0b`, decoding to `0x7f`.

---

## 3. Checksums and Integrity Verification (ILA)

### 3.1. `CHK checksum of img:` — 8-Bit Additive Checksum

`0xbfc01590..0xbfc015e4` prints `CHK checksum of img:` and computes a byte sum `[static]`:

```mips
0xbfc015ac  lui   $v0,0x9841          ; alternate base = 0x98410000
0xbfc015b4  bne   $s1,1, +            ; if image #1 (preferred):
0xbfc015bc  lui   $v0,0x9801          ;   base = 0x98010000
0xbfc015c4  addiu $v0,$v0,1           ; loop
0xbfc015cc  lbu   $t2,-1($v0)         ; image byte
0xbfc015d4  addu  $s0,$s0,$t2         ; sum += byte
0xbfc015d8  sltu  $a2,$t7,0x380000    ; while counter < 0x380000 (3.5 MiB)
0xbfc015dc  bnez  $a2, 0xbfc015c4
0xbfc015e0  andi  $s0,$s0,0xff        ; result = (sum & 0xFF)
```

The result is the low byte of the additive sum over `0x380000` bytes. Since flash base is `0x98000000`, the covered file range is `0x010000..0x38ffff`: ILA itself is excluded. The final byte of this range is the isolated byte `0x38ffff = 0xd1`, likely a checksum balance byte `[inferred]`.

**The sum must equal 0.** `sub_0xbfc014e8` returns this byte as an error code (`0xbfc015e0..0xbfc015e4`), and callers treat only `0` as success (`0xbfc01fdc`, `0xbfc02044`) `[static]`. There is no stored reference value: the image itself must include a balance byte that brings the sum modulo 256 to zero.

Base selection: argument `1` → `0x98010000`, any other value → `0x98410000`.

### 3.2. `CHK AAP1/AAP2/IOP FW` — 32-Bit Sub-Image Verification

Verification order is set by `sub_0xbfc014e8` `[static]`: AAP1 (`$a1 = 2`, always) → IOP (`$a1 = 0`, if `0xbfc0417c` returns 1) → AAP2 (`$a1 = 4`, if `0xbfc04160` returns 1) → 8-bit image sum. `$a1` is the core ID. The first error aborts verification.

`sub_0xbfc01324` checks a single sub-image `[static]`:

1. `0xbfc02b78` (call `0xbfc01348`) reads four BE32 words `w0..w3` from `boot_cfg` at `0x1010 + idx * 0x18` (`fw 0x281010 + idx * 0x18`): `w0` is the flash address and `w1` is the slot length; `w2` and `w3` are zero in stock images. The next two words (`w4` and `w5` at `+0x10`, `+0x14`) are read by `0xbfc02b28` (`0xbfc013c0`, its only caller) into `0x18($sp)` and `0x1c($sp)` and immediately overwritten by step 6 (`0xbfc01458..0xbfc0145c`).
2. Requires non-zero address and length, and `address - 0xb8000000 < 0x800000`. For bank 2 (`mailbox[4] == 2`), adds `0x400000` to the addresses.
3. Calls `[0x9fc1d008]`(`$a0` = address, `$a1` = slot length) → length `N`. If `N > 0xd0000`, the image is rejected (`0xbfc013d8..0xbfc013e0`). The cap applies to `N = slot_len - 0x210`, not the raw slot length.
4. Calls `0x9fc07344`(`$a0` = address, `$a1` = slot length) → **pointer to the stored checksum**, replacing `w2` at `0x10($sp)` and pairing it with size `0x100` in `0x14($sp)` (`0xbfc01428..0xbfc01430`).
5. Calls `[0x9fc1d008]` again → `N`.
6. Calls `0x9fc0ba44` → **computed 32-bit checksum**:

   | Argument | Value |
   |---|---|
   | `$a0` | Flash address of sub-image |
   | `$a1` | `N` |
   | `$a2` | `0` |
   | `$a3`, `$t0` | `1`, `1` |
   | `0x18($sp)` | `0x9fc1dfc4` — data pointer |
   | `0x1c($sp)` | `[0x9fc1d014]` |

7. Reads the stored value as a **big-endian uint32** from the pointer returned in step 4 (`0xbfc01478..0xbfc014a0`) and compares: `beql $v0,$a1` (`0xbfc014a4`).

In step 1, `idx` is not taken from `$a1` but from `[0x9fc1d0b4]`: core 2 → 0, core 4 → 1, core 0 → 2 (`0xbfc02788..0xbfc027c8`) `[static]`. There are no other writes to that variable in ILA.

P212 entries (`hexdump -C -s 0x281010 -n 72 firmware.bin`) `[static]`:

| `idx` | Offset | Address | Length | Slot |
|---|---|---|---|---|
| 0 | `fw 0x281010` | `0xb8290000` | `0x00010000` | `aap1.mem`, `0x290000..0x29ffff` |
| 1 | `fw 0x281028` | `0xb8200000` | `0x00040000` | `aap2.mem`, `0x200000..0x23ffff` |
| 2 | `fw 0x281040` | `0xb8010100` | `0x0009ff00` | `firmware.stp`, `0x010100..0x0affff` |

Words `w2..w5` are zero in all three entries `[static]`.

**Unpack buffers live in a separate table immediately before the slot entries `[static]`.** `0xbfc02ad0` (called from `0xbfc01718` in `sub_0xbfc016b0`) takes the same `idx`, computes `off = (idx == 0) ? 0 : 8` (`0xbfc02ae4..0xbfc02ae8`), and reads BE32 `boot_cfg + 0x1000 + off` (address) and `+ 0x1004 + off` (size) into `0x18($sp)` and `0x1c($sp)`. `0xbfc01744..0xbfc01760` converts the address to `kseg0` and passes both to the decompressor; the container flash address comes from `0xbfc02b78` (`0xbfc016e0`).

| Offset | Core | Address | Size |
|---|---|---|---|
| `fw 0x281000` | AAP1 (`idx == 0`) | `0x804a0000` | `0x00050000` |
| `fw 0x281008` | AAP2 & IOP (`idx != 0`) | `0x804a0000` | `0x00160000` |

Bytes `0x281000..0x281057` are identical in stock HPE `6.64` dumps from both P212 and P410i `[static]`.

**Swapping the AAP1 slot with AAP2 or IOP.** Custom HBA firmware occupies `aap1.mem` while the other two FFR slots hold tiny sleep stubs. Because the unpack buffer is chosen by core index rather than flash slot, entry 0 can be swapped verbatim (24 bytes) with entry 1 or entry 2 `[inferred]`. Each slot keeps its own trailer and CRC-32/BZIP2.

| Slot for `aap1.mem` | Swap | Max Container | `N` (limit `0xd0000`) | Status |
|---|---|---|---|---|
| `0x290000..0x29ffff` (64 KiB) | none | `0xfdef` (`65,007 B`) | `0xfdf0` | `[verified]` on P212 |
| `0x200000..0x23ffff` (256 KiB) | `0 <-> 1` (`aap2.mem`) | `0x3fdef` (`261,615 B`) | `0x3fdf0` | `[verified]` on P410i (Bank 2) and P212 |
| `0x010100..0x0affff` (639 KiB) | `0 <-> 2` (`firmware.stp`) | `0x9fcef` (`654,575 B`) | `0x9fcf0` | `[static]` (live boot pending) |

`pm8011-fwtool build-hba-image --aap1-slot <auto|keep|wide|max>` manages this automatically: `auto` (default) uses the smallest fitting slot (`64 KiB -> 256 KiB -> 639 KiB`), `wide` targets the 256 KiB slot, `max` targets the 639 KiB slot, and `keep` leaves `boot_cfg` untouched. Rebuilding on top of an already-swapped base image never shrinks the slot.

**Expanding the AAP1 unpack buffer.** Both unpack buffers share the same base address `0x804a0000`, and ILA reads the ELF loader's reserved range (§3.6) from the same table. Raising `boot_cfg + 0x1004` to match `boot_cfg + 0x100c` expands the unpacked AAP1 ELF ceiling from `0x50000` (320 KiB) to `0x160000` (1.375 MiB) `[inferred]`. `build-hba-image` performs this expansion automatically whenever the ELF exceeds the current buffer size (unless `--aap1-slot keep` is passed), reserving `0x004a0000..0x005fffff` for decompression. Live boot of the expanded `0x160000` buffer is not yet hardware-verified `[inferred]`.

**Per-bank `boot_cfg` on fallback `[static]`.** In `0xbfc01fa8..0xbfc0203c`, ILA updates `[0x9fc1d03c]` unconditionally via `0xbfc0d02c(0, $s4)` when switching from bank 2 (`0xb8680000`) back to bank 1 (`0xb8280000`), so swapping slots in bank 2 never breaks automatic fallback to an untouched stock bank 1.

Because the index comes from `[0x9fc1d0b4]` (core 2's own slot index), all three calls on core 2 appear to read entry 0 despite printing different sub-image names `[inferred]`, meaning only the AAP1 slot gets the 32-bit check while IOP and AAP2 are covered only by the 8-bit sum. Custom firmware tooling should not rely on this quirk and should write a valid CRC into every modified slot.

**Algorithm: CRC-32/BZIP2.** Brute-force parameter matching against `firmware.bin` matched the stored checksum across all six slots in §3.3 `[static]`:

| Parameter | Value |
|---|---|
| Polynomial | `0x04c11db7` |
| Initial value | `0xffffffff` |
| Input / output reflection | None (`false` / `false`) |
| Final XOR | `0xffffffff` |
| Covered range | `[slot_start .. E - 0x210)` (byte `E - 0x211` is included) |
| Storage | BE32 at `E - 0x208` |

Standard check value for ASCII `"123456789"` is `0xfc891918`. Note this is **not** zlib/IEEE CRC-32 (which reflects input and output).

That `0x9fc0ba44` specifically computes this CRC is `[inferred]`: the code for `0x9fc0ba44`, `0x9fc07344`, and `[0x9fc1d008]` is not present at those file offsets in `firmware.bin` (see [`pm8011-memory-uart-boot.md`](../registers/pm8011-memory-uart-boot.md) §2.5). Evidence is six exact matches out of six slots plus the BE32 comparison in visible code. Correspondingly, `[0x9fc1d008]` returns slot length minus `0x210` bytes, and `0x9fc07344` returns `E - 0x208` `[inferred]`.

There is no cryptographic key: this is a plain CRC, not a signature.

### 3.3. Slot Trailers

Six slots end with an identical `0x211`-byte trailer, where `E` is the exclusive end of the slot `[static]`:

| Offset | Size | Contents | Meaning |
|---|---|---|---|
| `E - 0x211` | 1 | Balance byte | Brings 8-bit sum to 0 `[inferred]`; included in CRC `[static]` |
| `E - 0x210` | 8 | `00 00 00 00 00 00 00 38` | Identical in all 6 slots; meaning unknown `[unverified]` |
| `E - 0x208` | 4 | **CRC-32/BZIP2, BE32** | Over `[slot_start .. E - 0x210)` `[static]`; reference for §3.2 `[inferred]` |
| `E - 0x204` | `0x1fc` | Zeros | Together with the CRC forms a `0x200`-byte field; purpose unknown `[unverified]` |
| `E - 0x008` | 4 | **Length, BE32** | In 5 of 6 slots, distance from slot start to this length field `[static]` |
| `E - 0x004` | 4 | Zeros | |

| Slot | CRC start | `E` | Balance | CRC | Length |
|---|---|---|---|---|---|
| `firmware.stp` | `0x010100` | `0x0b0000` | `fd` | `2c652213` | `0x0009fef8` |
| Uncompressed IOP | `0x0b0000` | `0x1c0000` | `2d` | `93ed7abb` | `0x000cfff8` |
| `aap2.mem` | `0x200000` | `0x240000` | `73` | `27dd4be4` | `0x0003fff8` |
| `aap2_zmr.mem` | `0x240000` | `0x280000` | `86` | `df02e6ef` | `0x0003fff8` |
| `aap1.mem` | `0x290000` | `0x2a0000` | `94` | `372b539e` | `0x0000fff8` |
| `aap1_zmr.mem` | `0x2a0000` | `0x2b0000` | `28` | `1dea77c0` | `0x0000fff8` |

- **Length field:** For the five compressed containers, `length = (E - 8) - container_start` `[static]`. For the uncompressed IOP slot, CRC matches starting from `0x0b0000` (which would give length `0x10fff8`), yet the stored value is `0x0cfff8` (distance from `0x0f0000`). The reason is unknown `[unverified]`.
- The uncompressed IOP slot exceeds ILA's `0xd0000` length cap, and does not appear in the §3.2 table: this ILA does not CRC-check it `[inferred]`.
- **Balance byte:** Visible ILA code does not inspect per-slot balance bytes individually; it only requires a zero 8-bit sum over the full `0x380000`-byte region (§3.1). Whether every individual slot also sums to zero is not established `[unverified]`.
- `HOSTINIT.TMP` and `orca.tmp` lack the `0x211`-byte trailer and have only a single trailing byte at the end of their slots (`0x1c5fff = 0x10`, `0x1fffff = 0x47`), similar to `0x37ffff = 0x64`, `0x38ffff = 0xd1`, `0x3fffdf = 0xdf`, `0x3fffff = 0x1f` — likely balance bytes `[inferred]`.
- The zero-padded `0x200`-byte region after the CRC (with ILA pairing the pointer with size `0x100`) resembles a reserved signature area `[unverified]`, but visible code consumes only 4 bytes.

**Building a slot accepted by stock ILA `[inferred]`** (example: `aap1.mem` at `0x290000..0x29ffff`):

1. Pack the ELF into a CPQ_LZH container at slot start and fill remaining bytes up to `E - 0x211` with `0xff` (maximum container size `0xfdef` bytes).
2. Leave `E - 0x211` at any fixed value (e.g., `0xff`); ILA only checks the whole-image 8-bit sum.
3. Write `0x38` at `E - 0x209`, length `0x0000fff8` at `E - 8`, and zeros in the rest of the trailer.
4. Compute CRC-32/BZIP2 over `[0x290000..0x29fdf0)` and write it BE32 at `0x29fdf8`.
5. **Last**, adjust the whole-image 8-bit sum using byte `0x38ffff` (outside all CRC-protected slots, so no slot CRC changes).

Do not adjust the whole-image sum via `E - 0x211` after computing the slot CRC, because `E - 0x211` is covered by the CRC itself.

### 3.4. CRC16

ILA includes `..\..\..\pmcfw_shared\src\crc16\crc16.c` — CRC16 is applied to SEEPROM `boot_cfg` and DIMM SPD (`CRC check … OK/FAILED`, `Bad SPD CRC`), not to firmware image payloads `[static]`.

### 3.5. Dual-Bank Selection: Byte `[0xb8400000]`

Flash offset `0x400000` is the first byte of bank 2. ILA reads it in two places: `0xbfc01f50` (normal boot) and `0xbfc00ffc` (emergency path). ILA never writes to this address `[static]`.

| Value | Normal boot behavior `[static]` |
|---|---|
| `0x01` | Bank 1 |
| `0x02` | Bank 2: shifts initstring address by `+0x400000` and re-reads it; its validation result is ignored (`0xbfc01fb0`) |
| `0x00`, `0xff`, any other | Prints `… is bad(1)`, selects **bank 1** (`0xbfc01f84`) |

Subsequently `[static]`:

1. The selected bank number is written to `mailbox[4]` and verified (`0xbfc01fc8` → §3.1, §3.2).
2. On verification failure: prints `Preferred image verification failed`, switches to the **other** bank (1 → 2 or 2 → 1, `0xbfc01fec..0xbfc0200c`), and re-verifies.
3. On second failure: prints `Both preferred and alternate images failed verification - ABORTING` and enters emergency path `0xbfc00f78` (which shifts initstring by `+0x400000` only if the byte is `0x02`, otherwise uses bank 1).

Two invariants do not depend on the selector byte `[static]`:

- The initial initstring is always read from bank 1 (`0x280000`). If invalid, ILA prints `Invalid initstring - ABORTING` before reaching bank selection.
- ILA always executes from the beginning of flash (`0x000000`). There is no jump to a bank-2 ILA in the disassembled bootblock `[inferred]`.

On P212, flash is 8 MiB and bank 2 is distinct physical memory: live readback showed `0x400000` = `01 ff ff ff …` (bank 1 active) while `0x000000` holds the start of ILA `[verified]`.

**Manual bank-2 flashing notes `[inferred]`:**

- The selector byte sits inside bank 2, but outside its 8-bit checksum range (which starts at `0x410000`), so toggling it does not invalidate any checksum.
- An erased bank 2 (`0xff`) or a raw `firmware.bin` written starting at `0x400000` selects bank 1 (because the first byte of ILA is neither `0x01` nor `0x02`).
- To test a custom image in bank 2: program `0x410000..0x7fffff`, read back to verify, and only then program `0x400000 = 0x02` (`0xff → 0x02` only clears bits, no sector erase required). To revert, erase that sector back to `0xff` (bank 1).
- Never overwrite a working stock bank 1 (`0x000000..0x00ffff` and initstring `0x280000` have no boot fallback).
- Automatic fallback to bank 1 only triggers if bank 2 **fails checksum verification**. If checksums pass but the custom code hangs, ILA will not roll back automatically; clearing `0x02` requires an external programmer or recovery path.

Verified against ILA `02.31` from the P212 package; verify the bootblock version on other boards (e.g., P410i) before flashing.

### 3.6. ILA ELF Loader

Validation is at `0xbfc0303c..0xbfc035f8`, field reading at `0xbfc029f8..0xbfc02a98`, core launch at `0xbfc016b0..0xbfc018b0`. All details below are from ILA `02.31` disassembly `[static]`.

An ELF is accepted only if:

- It is ELF32 little-endian, `ET_EXEC`, `EM_MIPS`; `e_flags` is not checked.
- `p_align` is `< 3` (alignment check skipped) or (`0xbfc032dc..0xbfc03334`):
  - `p_align` is a power of two (otherwise error `0xaa000015`); and
  - `(p_vaddr & (p_align - 1)) == (p_offset & (p_align - 1))` (otherwise error `0xaa000016`).
  `pm8011-hba` links as a single `PT_LOAD` segment (`p_vaddr = 0x80180000`, `p_offset = 0x80`, `p_align = 64`), satisfying both checks. `pm8011-fwtool check-elf` enforces the exact same rule.
- No segment overlaps memory reserved by ILA (`0xbfc03408`), **only when `p_filesz != 0`**: when `p_filesz == 0`, the reserved-range check is skipped (`0xbfc03424: beqz $a2, 0xbfc03540`), as are copying and zero-filling (`0xbfc03358: beqzl $a2, 0xbfc03384`). This explains the 11th segment in stock `firmware.stp` at `0x804a0000` (`p_filesz = 0`, `p_memsz = 0x1ef800`).

| Core | Reserved ranges |
|---|---|
| AAP1 | `0x1c400000..0x1c42ffff`, `0x004a0000..0x004effff` |
| AAP2, IOP | `0x1fc00000..0x1fc2ffff`, `0x004a0000..0x005fffff` |

`0x004a0000` is the decompression buffer, limiting the unpacked ELF to `0x50000` bytes for AAP1 and `0x160000` bytes for AAP2 and IOP `[inferred]`. Both values come from `boot_cfg` (§3.2) `[static]`: with an expanded AAP1 unpack buffer, AAP1 shares the `0x160000` ceiling and reserved range `[inferred]`.

Each `PT_LOAD` segment with `p_filesz != 0` is copied to `p_vaddr` (`p_filesz` bytes), with the remainder up to `p_memsz` zero-filled. Confirmed on live P212 and P410i hardware that stock ILA `02.31` accepts and boots the custom `pm8011-hba` ELF (both in the default 64 KiB slot and swapped into the 256 KiB slot) `[verified]`.

In FFR mode (`mailbox[0] == 0`, `0xbfc01730`), core 2 loads `aap1.mem`, core 4 loads `aap2.mem`, and core 0 loads `firmware.stp`. Core 2 loads its own ELF, releases cores 4 and 0 (`0xbfc01250`), disables interrupts, and executes `jalr` to its entry point. Therefore, a custom image replacing `aap1.mem` must also provide stub/custom ELFs in the other two slots, or the stock IOP and AAP2 images will start alongside it.

These checks are mirrored in `pm8011-fwtool check-elf` and `build-hba-image`. If an AAP1 ELF exceeds `0x50000` bytes, `check-elf` validates it against the `0x160000` expanded buffer and warns that `boot_cfg` expansion will be required.

### 3.7. Flash Access via BMIC: `0xF6` and `0xF7`

Stock firmware reads and writes flash via vendor-specific BMIC commands sent over SCSI generic (`SG_IO`, ioctl `0x2285`). Host-side commands come from `ccissflash` (`BMICCommandHandler::SendBMICCommand` `0x78c010`, `WriteFlashArrayControllerFirmware::visit` `0x736850`), and card-side handlers from the uncompressed IOP image (VMA `0xe0000000`) `[static]`.

10-byte CDB: `[0x26 read | 0x27 write, 0, p0, p1, p2, p3, cmd, len_be16_hi, len_be16_lo, 0]`.

| Command | Action | `p0..p3` |
|---|---|---|
| `0x98`, `0x99` | Pause / resume controller background activity | 0 |
| `0xD3` | Free image buffer; returns error if no buffer allocated | 0 |
| `0xD2` | Append chunk up to `0x4000` B; final chunk flashes NOR (timeout up to 180 s) | total_hi, chunk_1based_hi, total_lo, chunk_1based_lo |
| `0xF6` | Read NOR flash | offset BE32 |
| `0xF7` | Finalize flash write and return accumulated status (timeout up to 180 s) | 0 |

**Image buffer** `[static]` (uncompressed IOP SHA-256 `7e4d63e5…08afec` and `ccissflash` SHA-256 `d99e8cee…677ff0`):

- `0xD3` (`0xe00b16a0`): if no buffer is allocated (`-0x7914($gp) == 0`), IOP writes status `0x10` to `0x2($a0)` (`0xe00b16e4`), which `hpsa` maps to `DID_NO_CONNECT` (`host_status = 0x0001`). Confirmed on a live P212 `[verified]`. `ccissflash` (`0x736c5c`) ignores the result of `0xD3`.
- `0xD2` (`0xe00b13ac..0xe00b169c`): assembles chunks into 64 KiB blocks; on the 256th (final) chunk, `0xe00b1630` calls `0xe00b19cc` to program and verify flash.
- `0xF7` (`0xe0064018`): completes the write and returns the accumulated status from `-0x7f60($gp)`.

**Read (`0xe0064004` → `0xe00b18d4`)** `[static]`:

- Computes `0xb8000000 + offset`, plus `0x400000` when running from bank 2: offsets are relative to the **active** bank.
- No upper-bounds check: when running from bank 2, bank 1 is readable at offset `0xffc00000` (32-bit wrap), while `0x400000` addresses past the end of flash. Behavior when reading past end of flash is unknown `[unverified]`.

Verified on a live P212 via `/dev/sg0` `[verified]`:

| Offset | Readback |
|---|---|
| `0x000000` | First 64 bytes match `firmware.bin` 6.64: `00 f8 81 40 …` |
| `0x010000` | `SANDMAN\n\rBB=2.00\n\rFW=6.63…` |
| `0x400000` | `01 ff ff ff …` — selector sector, bank 1 active |

Two full 8 MiB `bmic-dump` reads on the live card matched byte-for-byte `[verified]`.

**Write (`0xe00b19cc..0xe00b2000`)** `[static]`:

1. Requires exactly 4 MiB buffer, `SANDMAN` at `0x010000`, and zero 8-bit sum (§3.1). IOP does **not** verify slot CRC-32 values: an image with a bad slot CRC will be flashed and later rejected by ILA at boot.
2. Compares the first 64 KiB against `0xb8000000`. If identical, ILA is untouched. **If different, ILA is erased and rewritten**, with no backup copy.
3. Programs `0x010000..0x38ffff` of the inactive bank (for bank 2, `0x410000..0x78ffff`), then verifies byte-for-byte (`0xe00b17c8`).
4. Rewrites the selector sector at `0xb8400000`: byte `[0]` = new bank number, `[1..0xfffe]` = `0xff`, `[0xffff]` = checksum balance byte (`0xe00b188c`).

Implications `[inferred]`:

- An error or timeout on the last `0xD2` chunk does not mean flash was untouched — programming may already have started.
- After a BMIC flash, bank 2 is not a complete 4 MiB mirror: `0x400000..0x40ffff` holds the selector sector rather than ILA, and `0x790000..0x7fffff` is not written. Compare only `0x410000..0x78ffff`.
- Whether IOP switches its read window immediately after `0xF7` or only after reboot is not established `[unverified]`.
- ILA falls back to the previous bank only on checksum failure (§3.5). A broken image with valid checksums stays selected, and BMIC is unavailable without stock IOP.

Implementation: [`driver/vfio/src/bmic.rs`](../../driver/vfio/src/bmic.rs); flashing and recovery procedures: [`docs/getting-started.md`](../../docs/getting-started.md) and [`docs/recovery.md`](../../docs/recovery.md).

### 3.8. NOR Flash Driver in IOP

Located in `firmware.stp` at file offsets `0x98354..0x985a4` `[static]`. Uses AMD/Fujitsu command set with 16-bit halfword writes (`sh`) at base `0xb8000000`. Byte command offsets: `0xAAA` (`0x555 << 1`) and `0x554` (`0x2AA << 1`).

| Operation | Sequence |
|---|---|
| Reset | `0x00F0` → `0xAAA` |
| Autoselect | `AA`, `55`, `90` |
| Sector Erase | `AA`, `55`, `80`, `AA`, `55`, then `0x0030` → sector address |
| Word Program | `AA`, `55`, `A0`, then halfword → target address |

Disassembly of unpacked `firmware.stp` 6.64 (SHA-256 `8e21066bcda1ead913eacf0c0351b0826743a3d618aba34ba829a74daf251747`), addresses in VMA `[static]`:

| VMA | Description |
|---|---|
| `0x808db1f0` | CFI command set dispatch table: `0x0002` (AMD) → `0x808db84c`, `0x0003` (Intel) → `0x808db728` |
| `0x808db84c` | AMD ops table: autoselect, erase, program, reset (in order below) |
| `0x808db728` | Intel ops table: `0x80896928`, `0x80896aac`, `0x80896b24`, `0x80896c40` |
| `0x80896e2c` | AMD autoselect: `AA`, `55`, `90`, reads `+0`, `+2`, `+6`, reset. First halfword is immediately stored (`sh v1, 0(s1)`), creating a load-use dependency |
| `0x80896f88` | AMD erase: 6 cycles, poll loop `0x80896efc` starting with `udelay(1000)`, unconditional reset afterward |
| `0x80897014` | AMD program: 4 cycles, DQ7/DQ5 poll, unconditional reset afterward |
| `0x80896e1c` | AMD reset: `F0` → `0xAAA` |
| `0x808962e4` | CFI byte read: `F0` and `FF` → `0`, `98` → `0xAA`, read `word << 1`, `F0` and `FF` → `0xAAA`; calls `udelay(1)` (`0x8088c624`) before each bus access |
| `0x808964a4..0x808968f0` | CFI table parser (see below) |
| `0x8089691c` | Empty stub (`nop; jr ra`): driver writes no NOR controller registers |

Autoselect, erase, program, and CFI read execute entirely with interrupts disabled (`di`) through the final reset.

**CFI parsing (`0x808964a4..0x808968f0`)** `[static]` (word indices in CFI table; 2-byte numbers are little-endian):

| Word | Meaning |
|---|---|
| `0x10..0x12` | `QRY` |
| `0x13`, `0x14` | Primary command set ID |
| `0x15`, `0x16` | Primary extended table address (read only for command set `0x0002` and address `>= 0x33`) |
| Primary `+0..+2` | `PRI` |
| Primary `+0x0f` | `3` = Top Boot (boot sectors at top): erase region order is reversed |
| `0x27` | Device size = `1 << n` bytes |
| `0x2c` | Number of erase block regions (1–16) |
| `0x2d + 4*r` | `u16`: sector count in region minus 1 |
| `0x2f + 4*r` | `u16`: sector size in 256-byte units (`0` = 128 bytes) |

For the Intel command set, primary `+0x0f` has a different meaning and region order is not reversed.

**Intel command set (`0x808db728`, ID `0x0003`)** `[static]`:

| VMA | Description |
|---|---|
| `0x80896928` | Autoselect: `90`, read `+0` (manufacturer) and `+2` (device), `FF` |
| `0x80896aac` | Erase (all at sector address): `60`, `D0` (unlock), `20`, `D0`, status poll, `50`, `FF` |
| `0x80896b24` | Program (all at word address): `60`, `D0`, `40`, word, status poll, `50`, `FF` |
| `0x80896c40` | Reset: `FF` |

Status poll waits for bit `0x80`; success is `(status & 0xfe) == 0x80`. `50` clears error bits.

Our bare-metal driver ([`firmware/crates/pm8011-hba/src/flash_cfi.rs`](../../firmware/crates/pm8011-hba/src/flash_cfi.rs)) issues a double reset (`F0`, then `FF`) after each operation, inserts a 1 µs delay after every command write (stock only delays during CFI reads), waits 100 µs before the first AMD erase poll, also maps command set `0x0001` to the Intel path, and supports up to 8 erase regions. The Intel path is mock-tested only `[unverified]`; the AMD path is hardware-verified on P212 `[verified]`.

This matches the NOR flash IC populated on the P212 board: Macronix `MX29LV640EBTI-70G`, parallel 4M×16 Bottom Boot NOR `[verified]`.

---

## 4. GHS-LZSS (ILA Strings and Data)

ILA initializes its SRAM data and strings at boot via the `cinfo` table starting at `0x00ea20`: 12-byte entries `{u32 dst, u32 src, u32 size}` (VMA addresses; `src` points inside the image) `[static]`:

| # | `dst` (VMA) | `src` (VMA / fw) | `size` | In RAM | Method |
|---|---|---|---|---|---|
| 0 | `0x9fc1d000` | `0x9fc0eada` / `0x00eada` | 68 | 68 | Direct copy |
| 1 | `0x9fc24e30` | `0x9fc0eb1e` / `0x00eb1e` | 4 | 4 | Direct copy |
| 2 | `0x9fc1d5d8` | `0x9fc0eb22` / `0x00eb22` | 4,776 | 10,776 | GHS-LZSS |

Entries 0 and 1 are uncompressed: for entry 0, `+0x18` in the file is `00 65 cd 1d` (`0x1dcd6500` = 500 MHz, read by code from `[0x9fc1d018]`), `+0x00` is `0x9fc071c8` (`[0x9fc1d000]`), and `.bss` begins immediately after at `0x9fc1d048` (`0x00ea08`). Entry 1 is four zero bytes. Entry 2's unpacked length is confirmed by the next `.bss` boundary: `0x9fc1d5d8 + 10776 = 0x9fc1fff0` (`0x00ea14`). The exact flag crt0 uses to distinguish raw copy from GHS-LZSS has not been isolated `[unverified]`.

GHS-LZSS algorithm (`0xbfc0d8ec`) `[static]`:

- 4096-byte zero-initialized ring buffer, write pointer starting at `0xfee`.
- Flag byte read LSB-first: `1` = literal byte, `0` = 2-byte back-reference.
- Back-reference `b0, b1`: `length = (b1 & 0x0f) + 3`, ring position `pos = b0 | ((b1 & 0xf0) << 4)`.
- Equivalent without ring buffer (where `t7` is the current ring write index): `src = len(out) + pos - t7 - (0x1000 if pos >= t7 else 0)`; negative indices yield `0x00`.

The Green Hills crt0 routine (`0xbfc005b8..0xbfc00640`, `jalr` via PIC offset `0x4d8`) reads `{s1=dst, s2=src, s3=size}` from the table. Unpacking block `0x9fc1d5d8` yields all ILA diagnostic strings, including `CHK checksum of img:`, `Unpacking`, `ELF: Invalid ELF header`, and `PMC ILA: Preferred image verification failed`.

---

## 5. Secure Boot Assessment

**There is no cryptographic signature verification of firmware images `[static]`.** Integrity checks are strictly non-cryptographic:

- ILA: 8-bit additive sum over `0x380000` bytes (§3.1) + 32-bit CRC-32/BZIP2 per sub-image (§3.2) + CRC16 for SEEPROM/SPD (§3.4).
- Unpacked ILA strings contain no references to `RSA`, `DSA`, `ECDSA`, `SHA`, `signature`, or public keys.
- `ccissflash` (host tool): uses zlib `crc32` (`z_crc32.c`, `crc_table`); `signature` strings refer to disk RIS/MBR signatures, and `Encryption`/`Crypto officer` strings refer to SED drive encryption, not firmware signing.

### How `ccissflash` Validates and Uploads an Image

- `Operations::WriteFlashArrayControllerFirmware::ReadFileData` reads the firmware file.
- `Operations::WriteFlashArrayControllerFirmware::visitOld` (`0x007341d0`) constructs `BmicCommand` requests in `0x200`-byte chunks with `ControllerCommand<PauseBackgroundActivityTrait>` over CISS/BMIC (`ConcreteBMICDevice::sendBMICCommand`, `ProcessBMICCommand`).
- `Operations::WriteFlashArrayControllerFirmware::visit` (`0x00736850`) implements the 4 MiB flash path: 256 chunks of `0x4000` B via command `0xD2`, followed by `0xF7` (§3.7).
- No cryptographic check occurs during upload; integrity is checked by ILA on the next boot (§3).

**Implication `[inferred]`:** Custom firmware can boot directly under stock ILA provided the 8-bit image sum and slot CRC-32/BZIP2 trailers are computed properly (§3.3).

---

## 6. Contents of Unpacked Files

| File | SHA-256 | Contents |
|---|---|---|
| `firmware.stp` | `8e21066bcda1ead913eacf0c0351b0826743a3d618aba34ba829a74daf251747` | ELF32 MIPS LE, IOP FFR, 147 sections, entry `0x80800320` |
| `aap1.mem` | `bb79a24a48506209c4c1475c1c2fb7bb3b6aa6779d478945c80138651bb3613b` | ELF32 MIPS LE, AAP1 FFR, 51 sections, entry `0x9c60b4ec` |
| `aap1_zmr.mem` | `4aab8654e54d742d16f1acd531eb0bbf0cd1647e75e1416bc2099a9a12625d39` | ELF32 MIPS LE, AAP1 ZMR, 55 sections, entry `0x9fc235c0` |
| `aap2.mem` | `2f12c0bfb38351bfdaba7ddb36f21126898a5a66f89772a3833a4e4784907791` | ELF32 MIPS LE, AAP2 FFR, 84 sections, entry `0x9c841a58` |
| `aap2_zmr.mem` | `24ee724e557962e551fd6a0dd66f10bd44c8352af3934c7e1dcd31db5efd2a25` | ELF32 MIPS LE, AAP2 ZMR, 70 sections, entry `0x9c844b1c` |
| `HOSTINIT.TMP` | `fa9bef4e5c028bc59262b67ee17b71a4f7000c7cfe862c26e91b03042aaa571c` | x86 Option ROM: `55 aa 0b e9`, string `COMPAQ` |
| `orca.tmp` | `be84d3aedecd7f273c4e9204128e7a06b0a40488984f1e66dda4050c1606c70c` | ORCA BIOS UI; starts with `cb`, then `ff` |
| `flash.tmp` | `ba670940ff550488ae8335f4ba25c25fb23baad23ef942a7c6a0431c5bbe02ad` | Bitstream `Flashlight FPGA Image Rev=0x38` |

### 6.1. Common Properties of the Five ELFs

- Stripped of symbols, but section names are preserved. `e_flags = 0x02040000` `[static]`.
- **CPU core: MIPS 34K.** All five images contain `.m34khal_event_counter_data_{iop,aap1,aap2}`, `aap2.mem` includes `.text_threadx34k`, and `aap2_zmr.mem` includes `.text_m34khal` `[static]`. Synthesizable **MIPS 34Kc** is `[inferred]` pending `PRId` readback.
- AAP2 runs a ThreadX port for MIPS 34K (from `.text_threadx34k`) `[inferred]`.
- Common system sections: `.image_vec_*` (32-byte-spaced exception/interrupt vectors), `.nmi_text`, `.iddata` (ILA → FW handoff block at `0xbc4fff80` on AAP1, `0xbfcfff80` on IOP/AAP2), and `.cpu_sync` (`0x78` bytes immediately preceding `.iddata`).

### 6.2. `firmware.stp` (IOP, FFR)

| Section | VMA | Size | Notes |
|---|---|---|---|
| `.image_vec_*` | `0x98a20000` | `0x320` | Vectors in IOP fast memory |
| `.text_<fn>` (61…145) | `0x98a20320..0x98a3762b` | `0x1730c` | Hot functions: `Parse_NewList`, `HAL_CO_CISS_NewCommand`, `parity_mapper`, `execute_logical_request`, `Flush_Task` |
| `.text` | `0x80800320` | `0xd8504` | Main code in DDR2 |
| `.data` / `.rodata` | `0x808d9a38` / `0x808dd7b8` | `0x3d7e` / `0x20d48` | |
| `.bss` | `0x808ff4c8` | `0xe4d8a` | |
| `.i2o_reg_shadow_sdk` | `0x806a0000` | `0x1000` | I2O register shadow (by name; unused in runtime code) |
| `.config_tbl_sdk` | `0x806a1000` | `0x1000` | CISS config table (by name; unused in runtime code) |
| `.i2o_dma_sdk` | `0x806a2000` | `0x3e000` | I2O DMA queue area (by name; unused in runtime code) |
| `.msix_table_sdk` | `0x806e0000` | `0x2000` | MSI-X table (by name; unused in runtime code) |
| `.lpram_sdk` | `0x809e6280` | `0x1000000` | 16 MiB |
| `.shram_sdk` | `0x819e6280` | `0x800000` | 8 MiB |
| `.xrram_sdk` | `0x821e6280` | `0x4d00000` | 77 MiB, ends at `0x86ee6280` |

The four `*_sdk` sections starting at `0x806a0000` are all `NOBITS`; static analysis of `firmware.stp` and `aap1.mem` shows they are reserved placeholders not accessed by the active host path (see [`pm8011-pcie-dma.md`](../registers/pm8011-pcie-dma.md) §6.2).

### 6.3. `aap1.mem` and `aap1_zmr.mem` (AAP1)

| Section | FFR: VMA / Size | ZMR: VMA / Size |
|---|---|---|
| `.image_vec_*` | `0x9c608000` | `0x9fc20000` |
| `.text_fastmem` | `0x9c608320` / `0x1bf0` | `0x9fc20320` / `0x1cc4` |
| `.text_fastmem_aap` | `0x9c609f10` / `0x15dc` | `0x9fc21fe4` / `0x15dc` |
| `.text` | `0x9c60b4ec` / `0x1319c` | `0x9fc235c0` / `0x1464c` |
| `.data` / `.rodata` | `0x9c61eb54` / `0x9c61eeb0` | `0x9c650000` / `0x9c650360` |
| `.text_soc_srv`, `.text_socio`, `.text_slowmem` | DDR2, `0x80180000..0x8018199b` | Only `.text_slowmem`, `0x9fc37c0c` |
| `.bss`, `.stack`, `.heap`, `.free_mem` | DDR2, `0x801819a0..0x803150bf` | SRAM, `0x9c653cc8..0x9c66110f` |

### 6.4. `aap2.mem` and `aap2_zmr.mem` (AAP2: SAS and RAID Engine)

| Section | FFR: VMA / Size | ZMR: VMA / Size |
|---|---|---|
| `.image_vec_*` | `0x9c840000` | `0x9c840000` |
| `.text_raaesvr_raid_bdma_src_*` | `0x9c840340` / `0x298`, `0x138` | Empty |
| `.text_raae_raid_xor` | `0x9c840710` / `0x38c` | Empty |
| `.text_sas_scsi_queue_process` | `0x9c840a9c` / `0x2d4` | `0x9c840340` / `0x274` |
| `.text_sas_event_imq_process` | `0x9c840d70` / `0x25c` | `0x9c8405b4` / `0x25c` |
| `.text_sas_thread_main_loop_nor…` | `0x9c840fcc` / `0x27c` | `0x9c840810` / `0x26c` |
| `.text_sas_bdma_tmr_callback` | `0x9c841248` / `0x520` | `0x9c840a7c` / `0x520` |
| `.text_sas_scsi_cmd_start` | `0x9c841768` / `0x220` | `0x9c840f9c` / `0x230` |
| `.text` | `0x9c846e88` / `0x26e94` | `0x9c844b1c` / `0x31f18` |
| `.text_sas` | `0x80341840` / `0xb5d8` | None |
| `.text_pem` / `.text_ste` / `.text_ses` | `0x8032a96c` / `0x80339c74` / `0x80327794` | None |
| `.text_sat` / `.text_rmw` | `0x8033e8a4` / `0x8034ce18` | `0x9fe07c20` / `0x9fe124fc` |
| `.text_raae` | `0x8033df5c` / `0x948` | None |
| `.text_src8x6g` / `.text_srchal` | `0x8034de34` / `0x80350d98` | None |

Section names `.text_sas*`, `.text_sat` (SATA translation), `.text_smp_src`, `.text_ses`, `.text_src8x6g`, and `.text_srchal` confirm that the SAS/SATA protocol stack and PHY drivers reside in the AAP2 image `[inferred]`.

### 6.5. Memory Map Derived from ELF Sections

DDR2 partitioning in FFR (non-overlapping):

| Physical range | Owner |
|---|---|
| `0x00000000..0x0017ffff` | `.sal`: AAP1, AAP2, IOP (`0x80000` each), accessed via `0xa0000000` |
| `0x00180000..0x003150bf` | AAP1 |
| `0x00320000..0x0046c6bf` | AAP2 |
| `0x004a0000..0x006e1fff` | IOP: `.free_mem`, `.app_log`, `.heap`, `*_sdk` |
| `0x00800320..0x06ee627f` | IOP: code, data, `.lpram/.shram/.xrram_sdk` |

SRAM windows:

| Window | Role |
|---|---|
| `0x9c400000` / `0xbc400000` (AAP1) = `0x9fc00000` / `0xbfc00000` (IOP, AAP2) | Shared SRAM (GSM). Identical offsets: event counters `+0x2000c0`, `.cpu_sync` `+0xffec0`, `.iddata` `+0xfff80` |
| `0x98a20000` | IOP fast memory |
| `0x9fc20000` (from AAP1 view) | AAP1 fast memory (used in ZMR) |
| `0x9c840000` | AAP2 fast memory |

`.free_gsm` in FFR: IOP `+0x30000..0x4637f`, AAP1 `+0x50000..0x6e37f`, AAP2 `+0x70000..0xfe37f`. In ZMR: AAP1 `+0x1000..0x1c3ff`, AAP2 `+0x1c400..0x373ff`. Equivalence of the two GSM views and per-core fast memory ownership are `[inferred]` from matching section offsets and HR timer addresses ([`pm8011-memory-uart-boot.md`](../registers/pm8011-memory-uart-boot.md) §3.1).

### 6.6. FFR vs. ZMR

The mode is set in `mailbox[0]`: `0` = FFR, `2` = ZMR (`FFR mode` / `ZMR mode` in ILA). ZMR likely stands for Zero Memory RAID `[inferred]`.

| Property | FFR | ZMR |
|---|---|---|
| Loaded images | IOP + AAP1 + AAP2 | AAP1 + AAP2 + uncompressed XIP IOP (`0xe0000000`) |
| DDR2 | Initialized; holds code and data of all three cores | Not initialized by ILA |
| Memory placement | Hot code in SRAM, remainder in DDR2 | Code and data in SRAM |
| RAID accelerator | `.text_raae*` populated | `.text_raae*` empty |

In ZMR images, only `NOBITS` sections extend outside SRAM: `.sal` (`0xa0000000` on AAP1, `0xa0040000` on AAP2) and `.free_mem_sgl` (`0x88010400`, `0x200` B). What backs those addresses without DDR2 is unknown `[unverified]`.

**Design implication `[inferred]`:** In ZMR mode, the PM8011 SAS stack is linked entirely in SRAM with no DDR2 code or data — making it the closest stock reference for a minimal HBA firmware.

---

## 7. Open Questions

- Semantics of CPQ_LZH header bytes `+0x14..+0x18`. Hypothesis: `+0x15` and `+0x17` are DOS time/date fields (all four `+0x17` values decode as valid DOS dates: `0x307b` = 2004-03-27, `0x30e5` = 2004-07-05, `0x2c61` = 2002-03-01, `0x3a59` = 2009-02-25, though these predate firmware 6.64).
- Exact discriminator crt0 uses to choose raw copy vs. GHS-LZSS in `cinfo` (§4).
- Meaning of byte `0x38` and the `0x200`-byte zero-padded field in slot trailers (§3.3).
- Why the uncompressed IOP slot trailer stores length `0x0cfff8` instead of `0x10fff8` (§3.3).
- Behavior of BMIC `0xF6` beyond end of flash and whether IOP switches its read window immediately after `0xF7` or only after reboot (§3.7).
