# PM8011-HBA v1 Protocol Specification

Wire protocol between the host OS driver and the open-source `pm8011-hba` firmware for HPE Smart Array controllers based on the PMC-Sierra PM8011 (SRC 8x6G, PCI `103c:323a`): P212, P410, P410i, P411, P711m, P712m, and P812. Protocol version: **`1.3`**.

**Overview:**

- Controller configuration is exposed via `CfgTable` in BAR0; firmware lifecycle state is published in `SCRATCHPAD`.
- Submissions and completions use paired SQ/CQ ring buffers in host memory with 64-bit DMA addresses.
- New submissions are signaled with a single 32-bit doorbell write to `BAR0+0x40`.
- Host detects new CQ entries via a toggling phase bit; interrupts support MSI-X, MSI, and legacy INTx.
- Stock HPE firmware is identified by its table signature (`CISS`), so the driver never writes to a stock card.
- One unified protocol covers all PM8011 boards; the board model is reported in `board_id`.
- Firmware logs, SAS microcode loading, and NOR flash operations are all accessible over PCIe — no UART or JTAG required.

**What's new in `1.1`:** GSM log ring (§3.5), `LOAD_WCS` (§7.10), `FLASH_*` commands (§7.11–7.14), and DMA-less emergency bank switching (§3.6).

**What's new in `1.2`:** `ASYNC_EVENT` command (§7.15) and `LOG_FLAG_WRAPPED` in the log ring header (§3.5). Firmware also rejects overlapping rings or descriptor arrays (§3.3) and continues to reject NCQ commands whose FIS tag does not match `ncq_tag` (§7.6).

**What's new in `1.3`:** `CAP_EXPANDER` capability (bit 12), `CAP_DFE` capability (bit 13, 6 Gbit/s receiver DFE adaptation with telemetry in `PhyInfoEntry` offsets `0x36..0x3b` and `PHY_FLAG_DFE_ACTIVE`/`PHY_FLAG_DFE_FAILED` flags), wide ports (`port_id` / `port_phy_mask` in `PhyInfoEntry` at offsets `0x34..0x35`), built-in asynchronous SMP expander discovery (including cascaded expanders and hot updates via `EVENT_BROADCAST`), `TARGET_LIST` (`0x0012`, §7.16) and `TARGET_RESET` (`0x0013`, §7.17 — targeted reset of a single device via `SMP PHY CONTROL` without resetting the expander uplink PHY; after `OK` the previous `itct_handle` of an expander-attached disk is invalidated and the host waits for its fresh entry in `TARGET_LIST`), and the corrected hardware `SMP_EXEC` wire format (request and response excluding the 4-byte hardware CRC, inline up to 52 B + indirect DDR up to 1028 B). Firmware also rejects combinations that cannot execute correctly: `RETURN_D2H_ALWAYS` or non-zero `fis[12][2:0]` on NCQ commands (§7.6), `resp_len > 1028` (§7.9), and non-zero `reserved5` in `CfgTable`.

`1.0`, `1.1`, and `1.2` hosts work unmodified with `1.3` firmware.

**Implementation status:** All protocol `1.3` commands (including `CAP_DFE`) are implemented in `pm8011-hba 0.3.2`, the Linux kernel module `pm8011_hba.ko`, and the userspace CLI `pm8011-vfio`. Verified on live **P212** (`103c:3241`, HP ProLiant DL180 G6 12-LFF 3G SAS expander backplane) and **embedded P410i** (`103c:3245`, HP ProLiant DL360 G6, 4× direct-attach **6.0 Gbit/s** SAS drives) under Linux 6.12 and **Proxmox VE 7.0 (`7.0.14-30-pve`)**: handshake, 4 queues (depth 256), 4 MSI-X vectors (`PCI_IRQ_AFFINITY`), live >4 GiB 40-bit DMA (`< 1 TiB`), `ECHO_DMA` up to 1 MiB, `LOAD_WCS` and autonomous Flash WCS (`PM8011WC`), Bank 1 & Bank 2 `ExpROM` switching (`52,736 B` combined Legacy+UEFI x64 Option ROM with DDIM Runtime Shrink to `11.5 KiB` shadow RAM), `PHY_INFO` (including live 6G DFE telemetry with zero PHY errors), `PHY_CONTROL`, staggered direct-attach SAS `NOTIFY (ENABLE SPINUP)`, `OP_ASYNC_EVENT` (`CAP_AEN`, automatic re-arm after `controller_reset`), wide-port `x4` SMP expander discovery (`TARGET_LIST`), targeted `TARGET_RESET` under concurrent I/O with sibling isolation, full expander-attached SATA `CK_COND` / ATA error D2H FIS pass-through, end-to-end Legacy BIOS boot into Proxmox VE + ZFS (`softdep hpsa` coexistence), runtime log ring, `FLASH_*` across both banks, and `DB_EMERGENCY_SWITCH_BANK`; UEFI x64 OS boot and multi-hour `fio --verify` soak testing remain ongoing (see §11).

This protocol is defined in three synchronized locations: this specification, the Rust crate [`driver/protocol/`](../driver/protocol/), and the C header [`driver/linux/pm8011_proto.h`](../driver/linux/pm8011_proto.h). Any wire-format change must update all three together.

Hardware register details reference [`re/registers/pm8011-pcie-dma.md`](../re/registers/pm8011-pcie-dma.md) (cited as *PCIe*) and [`re/registers/pm8011-sas-phy.md`](../re/registers/pm8011-sas-phy.md) (cited as *SAS*).

## 1. General Rules

- All integers are **little-endian**. Every field is naturally aligned with no implicit compiler padding.
- Sizes are in bytes unless stated otherwise.
- Reserved fields must be zero-filled by the sender. Firmware rejects non-zero reserved fields and unknown flag bits in `QueueDesc` and `Sqe`. Receivers ignore reserved fields in `CfgTable` and `IdentifyData`.
- **Versioning:** Peers with different `major` versions are incompatible. Minor versions are strictly additive (new capability bits, opcodes, or fields in previously reserved space).
- The host must not use features absent from `capabilities` and must ignore unknown capability bits.

## 2. BAR0 Registers

BAR0 is a 2 MiB window mapped to the start of GSM (AXI `0x10_00400000`, *PCIe* §1, §3.4). The first `0x250` bytes contain MMIO registers.

| Offset | Name | MIPS Address | Writer | Purpose |
|---|---|---|---|---|
| `0x20` | `INBOUND_DOORBELL` | `0xbf813034` | Host sets, firmware clears | Host control requests (§2.1) |
| `0x34` | `OUTBOUND_INTR_MASK` | Untouched by FW | Host | `0x05` = mask interrupts, `0x00` = unmask |
| `0x40` | `INBOUND_POST_Q` | GSM queue #9, op 1 (`0xbfea84a0`) | Host | Submission tail notification (§2.3) |
| `0x9c` | `OUTDB_STATUS` | Hardware | — | Bit `0x01` = interrupt pending (INTx only) |
| `0xa0` | `OUTDB_CLEAR` | Untouched by FW | Host | Write `0x01` to clear `OUTDB_STATUS` |
| `0xb0` | `SCRATCHPAD` | `0xbf813360` | Firmware | Controller state (§2.2) |
| `0xb4` | `CTCFG_OFFSET` | `0xbf813364` | Firmware | Low 16 bits = PCI config-space offset of table BAR, always `0x10` (BAR0) |
| `0xb8` | `CTMEM_OFFSET` | `0xbf813368` | Firmware | Byte offset of `CfgTable` within BAR0 |

`OUTBOUND_INTR_MASK` values match those used by Linux `hpsa` in performant mode.

`CTMEM_OFFSET` is aligned to `0x1000` (above the register block) and must not overlap the MSI-X table (`0x1c2000`) or PBA (`0x1c4000`). The standard location is `0x1000`.

### 2.1. `INBOUND_DOORBELL` Bits

| Bit | Name | Firmware Action |
|---|---|---|
| `0x01` | `DB_CFG_COMMIT` | Validates host half of `CfgTable`, reads `QueueDesc[]`, enters `RUNNING` |
| `0x04` | `DB_SOFT_RESET` | Halts all queues and returns to `READY` |
| `0x08` | `DB_EMERGENCY_SWITCH_BANK` | Switches next-boot flash bank without DMA or queues (§3.6); requires `CAP_EMERGENCY_BANK_SWITCH` |

Firmware clears a doorbell bit only *after* completing the action and updating `SCRATCHPAD`. Standard timeout is 5 seconds; `DB_EMERGENCY_SWITCH_BANK` allows up to 15 seconds (flash sector erase). Because an in-progress `FLASH_*` command may finish its sector before servicing a doorbell, the Linux driver waits up to 15 seconds for any doorbell bit. Other bits are reserved and must not be written.

When multiple bits are set, `DB_EMERGENCY_SWITCH_BANK` takes priority over `DB_SOFT_RESET` (if BDMA is hung, `DB_SOFT_RESET` cannot complete).

Once `DB_SOFT_RESET` clears, firmware guarantees:

- No DMA to or from host memory is in flight or will start until the next `DB_CFG_COMMIT`.
- All previously submitted commands are discarded; no stale CQEs will be written.
- GSM queue #9 is drained and all ring indices/phases are reset to initial state.
- Any pending `ASYNC_EVENT` command and accumulated PHY event mask are discarded.

Without this guarantee, the host cannot safely free ring and DMA buffer memory.

In `v0.2.0` (`SasTransport::reset()`), `DB_SOFT_RESET` preserves clean, idle `Attached` PHYs (no in-flight commands, idle BDMA, no active error/NCQ recovery) for fast Option ROM → OS handoff without unnecessary link retraining. Any PHY with active commands, busy BDMA, non-idle link-up state, or pending error/NCQ recovery is halted, drained of stale IMQ frames, and restarted so no unfinished session state survives. Disabled PHYs remain disabled.

`DB_CFG_COMMIT` outside `READY` is ignored: firmware logs `CFG ignored` along with the current state, leaves `last_error` unchanged, and clears the doorbell bit.

### 2.2. `SCRATCHPAD` States

| Value | Name | Meaning |
|---|---|---|
| `0x009f00xx`, `0x00c000xx` | `BOOT_FAULT` | Bootloader or POST halted at stage `xx` |
| `0x504d0001` | `BOOTING` | Firmware initializing, `CfgTable` not yet ready |
| `0x504d0002` | `READY` | `CfgTable` valid, queues stopped |
| `0x504d0003` | `RUNNING` | Queues active |
| `0x504de0xx` | `FAULT` | Fatal runtime error `xx` (also stored in `last_error` until overwritten by an emergency bank switch) |

Firmware **never** writes `0xffff0000` (stock HPE ready signature), ensuring `hpsa` never misidentifies the card as a RAID controller.

```text
BOOTING ──► READY ──DB_CFG_COMMIT──► RUNNING
              ▲  ◄──DB_SOFT_RESET──────┤
              └────DB_SOFT_RESET──── FAULT
```

**BDMA transfer timeout:** Because SAS PHYs share the BDMA engine for disk transfers, firmware does not reset BDMA mid-flight on a timeout: it stops issuing new host transfers (completing affected commands with `DMA_ERROR`), and transitions to `FAULT` if a ring read or CQE write fails. `DB_SOFT_RESET` recovers cleanly by halting PHYs first and then resetting BDMA.

Firmware may enter `FAULT` from any state. If it does not respond to `DB_SOFT_RESET`, only a PCIe bus reset or power cycle can recover it (the PM8011 has no PCIe FLR). `DB_EMERGENCY_SWITCH_BANK` remains usable in `FAULT` (without leaving `FAULT`).

### 2.3. `INBOUND_POST_Q` Doorbell Word

```text
word = (queue_id << 16) | sq_tail
```

- `queue_id`: `0..15`; `sq_tail`: `0..65534` (at most `1023` given max ring depth `1024`).
- **Invariant: the word is never `0xffffffff`.** An empty GSM queue returns `0xffffffff`, so `0xffffffff` would be dropped. Maximum valid value is `0x000ffffe`.
- Each word advertises the new SQ tail pointer, not a single command; firmware consumes all entries up to `sq_tail`.
- Words with an out-of-range `queue_id` or `sq_tail >= depth` are silently discarded.

On the MIPS side, queue #9 elements are 8 bytes wide, read via two 32-bit reads of `0xbfea84a0` bracketed by `0x106a84a3` and `0x406a84a2` to `0xbca10000` (*PCIe* §4.3, §5.2). The first word carries the doorbell value; the upper word is zero for 32-bit host writes and ignored.

## 3. `CfgTable`

256 bytes in GSM. The host must access `CfgTable` exclusively with naturally aligned 32-bit reads and writes.

### Firmware Half (`0x00..0x7f`, populated before `READY`)

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `signature` | `u8[8]` | `PM8011H\0` (stock firmware places `CISS` here) |
| `0x08` | `proto_major` | `u16` | `1` |
| `0x0a` | `proto_minor` | `u16` | `3` |
| `0x0c` | `fw_version` | `u32` | `major << 24 \| minor << 16 \| patch` |
| `0x10` | `asic_rev` | `u32` | Chip revision from `0xbf800024` (`2` = rev C on P212) |
| `0x14` | `reserved0` | `u32` | Reserved |
| `0x18` | `capabilities` | `u64` | Capability bitmask (§3.1) |
| `0x20` | `max_queues` | `u16` | `1..16` |
| `0x22` | `max_queue_depth` | `u16` | Power of two, `16..1024` |
| `0x24` | `max_sgl_entries` | `u16` | Up to `64` |
| `0x26` | `max_phys` | `u16` | Physical PHYs on chip (`8`) |
| `0x28` | `max_transfer_bytes` | `u32` | Max data length per command, ≥ `4096` (e.g., `0x100000` = 1 MiB) |
| `0x2c` | `heartbeat` | `u32` | Increments at least once per second while alive |
| `0x30` | `active_state` | `u32` | Mirror of `SCRATCHPAD` |
| `0x34` | `last_error` | `u32` | `0`, config rejection code (§3.3), `FAULT` code, or emergency switch result (§3.6) |
| `0x38` | `sas_wwn` | `u64` | Base SAS WWN of the controller |
| `0x40` | `subsys_vendor` | `u16` | PCI subsystem vendor ID (`0x103c`) |
| `0x42` | `subsys_device` | `u16` | PCI subsystem device ID (§3.4) |
| `0x44` | `board_id` | `u16` | Board model enum (§3.4) |
| `0x46` | `reserved1a` | `u16` | Reserved |
| `0x48` | `log_offset` | `u32` | BAR0 offset of log ring (§3.5); `0` if unavailable |
| `0x4c` | `log_size` | `u32` | Total log ring size including header (multiple of 4); `0` if unavailable |
| `0x50` | `reserved1` | `u8[48]` | Reserved |

### Host Half (`0x80..0xff`, populated before `DB_CFG_COMMIT` / `DB_EMERGENCY_SWITCH_BANK`)

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x80` | `host_proto_major` | `u16` | `1` |
| `0x82` | `host_proto_minor` | `u16` | `<= proto_minor` |
| `0x84` | `reserved2` | `u32` | Reserved |
| `0x88` | `host_features` | `u64` | Selected host feature bits (§3.2) |
| `0x90` | `num_queues` | `u16` | `1..max_queues` |
| `0x92` | `queue_depth` | `u16` | Power of two, `16..max_queue_depth` |
| `0x94` | `reserved3` | `u32` | Reserved |
| `0x98` | `queue_desc_addr` | `u64` | 64-byte-aligned non-zero DMA address of `QueueDesc[num_queues]` |
| `0xa0` | `host_page_size` | `u32` | Must be `4096` |
| `0xa4` | `cmd_timeout_ms` | `u32` | Firmware-enforced command timeout in ms; `0` = disabled |
| `0xa8` | `reserved4` | `u8[72]` | Reserved |
| `0xf0` | `emergency_magic` | `u32` | `0x504d5357` for emergency bank switch (§3.6), else `0` |
| `0xf4` | `emergency_bank` | `u32` | Target bank (`1` or `2`) for emergency bank switch, else `0` |
| `0xf8` | `reserved5` | `u8[8]` | Reserved |

64-bit fields (`sas_wwn`, `capabilities`) are read as two 32-bit words. After `READY`, only `heartbeat`, `active_state`, `last_error`, and (once, upon successful `LOAD_WCS`) `capabilities` ever change. Firmware updates `capabilities` before posting the `LOAD_WCS` CQE, ensuring atomic visibility when the host re-reads it after command completion.

### 3.1. `capabilities` Bits

| Bit | Name | Meaning |
|---|---|---|
| 0 | `CAP_DMA_64BIT` | Supports host DMA addresses ≥ 4 GiB; if clear, all addresses must be < 4 GiB |
| 1 | `CAP_MSIX` | Supports per-queue MSI-X vectors |
| 2 | `CAP_ECHO_DMA` | Supports `ECHO_DMA` |
| 3 | `CAP_SAS_STP` | Supports `STP_EXEC` (SATA) |
| 4 | `CAP_SAS_SSP` | Supports `SSP_EXEC` and `SSP_TMF` (SAS) |
| 5 | `CAP_NCQ` | Supports `NCQ` flag in `STP_EXEC` |
| 6 | `CAP_SMP` | Supports `SMP_EXEC` |
| 7 | `CAP_LOG_RING` | Exposes BAR0 log ring (§3.5) |
| 8 | `CAP_LOAD_WCS` | Supports runtime `LOAD_WCS` microcode loading |
| 9 | `CAP_FLASH_OPS` | Supports `FLASH_INFO`, `FLASH_READ`, `FLASH_WRITE_SECTOR`, `FLASH_SWITCH_BANK` |
| 10 | `CAP_EMERGENCY_BANK_SWITCH` | Supports `DB_EMERGENCY_SWITCH_BANK` (§3.6) |
| 11 | `CAP_AEN` | Supports `ASYNC_EVENT`: asynchronous PHY event notifications (§7.15) |
| 12 | `CAP_EXPANDER` | Supports wide ports, built-in SAS expander discovery, `TARGET_LIST`, and `TARGET_RESET` (§7.16–7.17) |
| 13 | `CAP_DFE` | Supports 6 Gbit/s hardware receiver DFE adaptation and exposes `dfe_*` fields / flags in `PhyInfoEntry` (§7.4) |

Even when `CAP_DMA_64BIT` is set, firmware rejects DMA ranges overlapping the controller's own internal address windows: `0x100_00000000`, `0x140_00000000`, and `0x180_00000000` (16 GiB each), plus the 64 KiB MSI window at `0x1c0_00000000`, as well as any range wrapping past 2⁶⁴. To guarantee host IOVAs stay strictly below those internal AXI/MSI windows, the Linux kernel driver configures `DMA_BIT_MASK(40)` (`< 1 TiB`, reported as `fw_dma_mask_bits = 40`).

`PHY_INFO` and `PHY_CONTROL` are supported whenever either `CAP_SAS_STP` or `CAP_SAS_SSP` is set.

Firmware booted without SAS microcode advertises `CAP_LOAD_WCS` with bits 3–6 clear. Once `LOAD_WCS` succeeds, bits 3–6 become set while `CAP_LOAD_WCS` stays set; `DB_SOFT_RESET` preserves the loaded SAS stack across driver rebinds until power cycle or bus reset.

### 3.2. `host_features` Bits

| Bit | Name | Interrupt Mode |
|---|---|---|
| (none) | — | Single vector shared across all queues (MSI, falling back to INTx) |
| 0 | `FEAT_MSIX` | Per-queue vector from `QueueDesc.msix_vector` (requires `CAP_MSIX`) |
| 1 | `FEAT_POLLING` | No interrupts; host polls CQ rings |

Setting both bits simultaneously or setting unknown bits is rejected with `FEATURES`.

### 3.3. Configuration Rejection Codes

Firmware validates host configuration fields in ascending code order. On failure, it stays in `READY`, writes the error code to `last_error`, and clears `DB_CFG_COMMIT`. On success, `last_error` is set to `0`.

| Code | Name | Cause |
|---|---|---|
| 1 | `PROTO_VERSION` | `major` mismatch or `host_proto_minor > proto_minor` |
| 2 | `FEATURES` | Invalid or unsupported `host_features` |
| 3 | `QUEUE_COUNT` | `num_queues` out of bounds |
| 4 | `QUEUE_DEPTH` | `queue_depth` out of bounds or not a power of two |
| 5 | `PAGE_SIZE` | `host_page_size != 4096` |
| 6 | `QUEUE_DESC` | Invalid `queue_desc_addr` or enabled `QueueDesc` field; or `QueueDesc[]` and enabled SQ/CQ rings overlap |
| 7 | `QUEUE_DESC_DMA` | Failed to DMA-read `QueueDesc[]` |

### 3.4. Board Identification

All PM8011 boards share PCI ID `103c:323a` and are distinguished by subsystem device ID under subsystem vendor `103c` (matching Linux `drivers/scsi/hpsa.c`):

| `board_id` | Model | `subsys_device` |
|---|---|---|
| 0 | Unknown | Any other value |
| 1 | P212 | `0x3241` |
| 2 | P410 | `0x3243` |
| 3 | P410i | `0x3245` |
| 4 | P411 | `0x3247` |
| 5 | P711m | `0x324b` |
| 6 | P712m | `0x324a` |
| 7 | P812 | `0x3249` |

Firmware reads `subsys_vendor` and `subsys_device` from PCI config space (mirrored at `0xbf81802c`, *PCIe* §3.1) and maps `board_id`. The host uses `board_id` purely for display; protocol behavior depends solely on `capabilities` and table limits, so unknown boards (`board_id = 0`) work identically.

### 3.5. Firmware Log Ring: `LogRingHeader`

All firmware UART output is mirrored into a ring buffer in GSM, readable over BAR0 in any state including after a panic or CPU exception. Located at `log_offset`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `magic` | `u32` | `0x31474f4c` (ASCII `LOG1`) |
| `0x04` | `capacity` | `u32` | Text buffer capacity (`log_size - 16`) |
| `0x08` | `write_pos` | `u32` | Monotonic total bytes written (mod 2³²); next byte goes to `write_pos % capacity` |
| `0x0c` | `flags` | `u32` | Bit 0 `LOG_FLAG_PANIC` (Rust panic), bit 1 `LOG_FLAG_EXCEPTION` (CPU exception), bit 2 `LOG_FLAG_WRAPPED` (ring has wrapped at least once, since `1.2`) |
| `0x10` | text | `u8[capacity]` | ASCII lines terminated by `\n` |

- Both sides use aligned 32-bit accesses; the host never writes to the ring.
- Firmware writes text bytes before updating `write_pos`. If `write_pos <= capacity` and `LOG_FLAG_WRAPPED` is clear, valid text is `text[0..write_pos]`; otherwise older bytes have been overwritten and the oldest surviving byte starts at `write_pos % capacity`.
- Without `LOG_FLAG_WRAPPED`, a full ring whose `write_pos` wrapped past 2³² would be indistinguishable from a nearly empty ring. Pre-`1.2` firmware never sets this flag.
- To detect concurrent overwrite while reading, the host may re-read `write_pos` after copying the text.
- **Fallback without `CfgTable`:** In `BOOTING`, `FAULT`, or `0x009f00xx`, `CfgTable` may not yet be published. Tools probe the default location: offset `0x2000`, size `0x2000`, validating `magic == LOG1`.

Fatal scratchpad codes: `0x009f00e1` (CPU exception) and `0x009f00e2` (Rust panic).

### 3.6. Emergency Bank Switch

`DB_EMERGENCY_SWITCH_BANK` performs the same bank switch as `FLASH_SWITCH_BANK` (§7.14), but without queues, DMA, or PCIe bus mastering. It allows recovery to the other flash bank even if BDMA is broken. Valid in `READY`, `RUNNING`, and `FAULT` (not after a panic/exception or before `READY`).

Host sequence:

1. Validate the card (§10.2) and verify `CAP_EMERGENCY_BANK_SWITCH`.
2. Write `emergency_magic = 0x504d5357` and `emergency_bank` (`1` or `2`).
3. Write `0x08` to `INBOUND_DOORBELL`.
4. Poll `INBOUND_DOORBELL` for bit `0x08` to clear (up to 15 seconds).
5. Read `last_error`: `0` indicates success; `0x13` means the bank was switched, but active transfers failed to quiesce. Do not trigger other doorbells before reading `last_error`.

Firmware validates the parameters, stops running queues (if any), verifies the target bank image, rewrites the bank selector sector, stores the status in `last_error`, and clears bit `0x08`. Invalid requests (`0x20`, `0x21`) do not disturb running queues. If transfers fail to stop cleanly, firmware transitions to `FAULT` while still completing the bank switch, and records `0x13` (not `0`) in `last_error` because host memory may still be exposed to DMA. The new bank takes effect on the next power cycle / card reset.

| Code | Name | Cause | Selector State |
|---|---|---|---|
| `0x20` | `BAD_MAGIC` | Invalid `emergency_magic` | Unchanged |
| `0x21` | `INVALID_BANK` | `emergency_bank` not `1` or `2` | Unchanged |
| `0x22` | `NO_IMAGE` | Target bank failed validation (§7.11) | Unchanged |
| `0x23` | `UNKNOWN_CHIP` | Unsupported NOR chip or erase geometry | Unchanged |
| `0x24` | `CHIP_TIMEOUT` | NOR flash operation timed out | Indeterminate |
| `0x25` | `CHIP_FAILED` | NOR flash reported program/erase error | Indeterminate |
| `0x26` | `CHIP_VERIFY` | Post-write verification mismatch | Indeterminate |

On `0x24`–`0x26`, retry the request *before* removing power from the card.

## 4. `QueueDesc`

32 bytes per queue pair in host memory, read once by firmware on `DB_CFG_COMMIT`. Array index is `queue_id`.

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `sq_dma_addr` | `u64` | SQ ring DMA address, 64-byte aligned, non-zero |
| `0x08` | `cq_dma_addr` | `u64` | CQ ring DMA address, 64-byte aligned, non-zero |
| `0x10` | `depth` | `u16` | Must equal `CfgTable.queue_depth` |
| `0x12` | `msix_vector` | `u16` | `0..15`; must be `0` unless `FEAT_MSIX` is set |
| `0x14` | `flags` | `u32` | Bit 0 = `ENABLE`, bit 1 = `IRQ_ENABLE` |
| `0x18` | `reserved` | `u64` | Reserved |

Disabled queues (`ENABLE == 0`) are ignored. At least one queue must be enabled (else `QUEUE_DESC`). Setting `IRQ_ENABLE` together with `FEAT_POLLING` is rejected.

## 5. Submission Queue Entry: `Sqe`

64 bytes in the SQ ring.

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `opcode` | `u16` | Command opcode (§7) |
| `0x02` | `flags` | `u16` | Flags (below) |
| `0x04` | `tag` | `u32` | Host-chosen command ID, echoed verbatim in `Cqe` |
| `0x08` | `target_id` | `u16` | PHY or device handle; `0` for controller commands |
| `0x0a` | `sgl_count` | `u16` | Number of SGL entries (`1..max_sgl_entries`); `0` for direct buffer |
| `0x0c` | `data_len` | `u32` | Transfer length (`<= max_transfer_bytes`) |
| `0x10` | `sgl_addr` | `u64` | DMA address of direct data buffer or SGL array |
| `0x18` | `aux_addr` | `u64` | DMA address of secondary buffer (response/sense/echo dst) |
| `0x20` | `cmd` | `u8[32]` | Opcode-specific command parameters |

`Sqe.flags` bitfield:

| Bits | Name | Meaning |
|---|---|---|
| `[1:0]` | Direction | `0` = `NONE`, `1` = `TO_DEVICE`, `2` = `FROM_DEVICE`, `3` = `BIDIR` |
| 2 | `SGL_INDIRECT` | `sgl_addr` points to an SGL array instead of a direct buffer |
| 3 | `NCQ` | Native Command Queuing SATA command |

### 5.1. Scatter-Gather List (SGL) Entry

16 bytes, bit-identical to the PM8011 hardware SGL format (*SAS* §7.8) so firmware copies it into DDR2 without translation.

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `addr_lo` | `u32` | Lower 32 bits of DMA address |
| `0x04` | `addr_hi` | `u32` | Upper 32 bits of DMA address |
| `0x08` | `len` | `u32` | `1..0x00ffffff` |
| `0x0c` | `flags` | `u32` | Bit 30 = `SGL_LAST`; bit 31 = `SGL_CHAIN` |

- `SGL_LAST` must be set on the final entry and nowhere else; segment lengths must sum to `data_len`.
- The host must never set `SGL_CHAIN` (chain pointers target controller DDR2; 64 entries fit in one hardware segment).
- Address `ffffffff:ffffffff` is forbidden (reserved by hardware).
- SGL array address must be 16-byte aligned.

## 6. Completion Queue Entry: `Cqe`

16 bytes in the CQ ring.

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `tag` | `u32` | Copied from `Sqe.tag` |
| `0x04` | `sq_head` | `u16` | Next SQ slot firmware will read (all prior slots are free) |
| `0x06` | `status` | `u16` | Bit 0 = phase bit; bits `[15:1]` = completion status code |
| `0x08` | `residual` | `u32` | Underrun byte count; for `ECHO_DMA` and `LOAD_WCS`, IEEE CRC-32 |
| `0x0c` | `detail` | `u32` | SCSI status, ATA status/error, BDMA/SAS error, `LOAD_WCS` reason, flash error, or `AsyncEventDetail` |

| Status Code | Name | Meaning |
|---|---|---|
| 0 | `OK` | Success |
| 1 | `INVALID_OPCODE` | Unknown opcode |
| 2 | `INVALID_PARAM` | Invalid field, flag, or non-zero reserved byte |
| 3 | `DMA_ERROR` | BDMA transfer error (hardware code in `detail`) |
| 4 | `TIMEOUT` | Command exceeded `cmd_timeout_ms` |
| 5 | `UNSUPPORTED` | Valid opcode not supported by current firmware/capabilities |
| 6 | `DEVICE_ERROR` | Drive error, SAS init failure during `LOAD_WCS`, or NOR flash error |
| 7 | `LINK_DOWN` | Target PHY link is down |
| 8 | `BUSY` | Temporary firmware resource exhaustion |
| 9 | `ABORTED` | Command aborted by TMF, PHY reset, or error recovery |

On non-zero status, buffer contents and `residual` are undefined — *except* for `DEVICE_ERROR` on a drive command, where `residual`, `detail`, and the `aux_addr` response (D2H FIS or SCSI sense) remain valid.

## 7. Command Opcodes

| Opcode | Name | Stage | Required Capability |
|---|---|---|---|
| `0x0001` | `NOP` | 2 | — |
| `0x0002` | `IDENTIFY_CONTROLLER` | 2 | — |
| `0x0003` | `ECHO_DMA` | 2 | `CAP_ECHO_DMA` |
| `0x0004` | `LOAD_WCS` | 4 | `CAP_LOAD_WCS` |
| `0x0005` | `ASYNC_EVENT` | 4 | `CAP_AEN` |
| `0x0010` | `PHY_INFO` | 3 | `CAP_SAS_STP` or `CAP_SAS_SSP` |
| `0x0011` | `PHY_CONTROL` | 3 | `CAP_SAS_STP` or `CAP_SAS_SSP` |
| `0x0012` | `TARGET_LIST` | 3 | `CAP_EXPANDER` |
| `0x0013` | `TARGET_RESET` | 3 | `CAP_EXPANDER` |
| `0x0020` | `STP_EXEC` | 3 | `CAP_SAS_STP` |
| `0x0021` | `SSP_EXEC` | 3 | `CAP_SAS_SSP` |
| `0x0022` | `SSP_TMF` | 3 | `CAP_SAS_SSP` |
| `0x0023` | `SMP_EXEC` | 3 | `CAP_SMP` |
| `0x0030` | `FLASH_INFO` | 4 | `CAP_FLASH_OPS` |
| `0x0031` | `FLASH_READ` | 4 | `CAP_FLASH_OPS` |
| `0x0032` | `FLASH_WRITE_SECTOR` | 4 | `CAP_FLASH_OPS` |
| `0x0033` | `FLASH_SWITCH_BANK` | 4 | `CAP_FLASH_OPS` |

Any `Sqe` field not mentioned in a command description must be zero.

### 7.1. `NOP` (`0x0001`)

No-op. Verifies submission, completion, and queue interrupt delivery.

### 7.2. `IDENTIFY_CONTROLLER` (`0x0002`)

Direction `FROM_DEVICE`, `data_len = 256`, direct buffer at `sgl_addr`. Returns `IdentifyData`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `proto_major` | `u16` | Matches `CfgTable` |
| `0x02` | `proto_minor` | `u16` | Matches `CfgTable` |
| `0x04` | `fw_version` | `u32` | Matches `CfgTable` |
| `0x08` | `asic_rev` | `u32` | Matches `CfgTable` |
| `0x0c` | `ddr_size_mib` | `u32` | Installed DDR2 size in MiB |
| `0x10` | `capabilities` | `u64` | Matches `CfgTable` |
| `0x18` | `sas_wwn` | `u64` | Matches `CfgTable` |
| `0x20` | `phy_present_mask` | `u32` | Bitmask of PHYs routed on this board |
| `0x24` | `phy_enabled_mask` | `u32` | Bitmask of currently enabled PHYs |
| `0x28` | `pci_vendor` | `u16` | `0x103c` |
| `0x2a` | `pci_device` | `u16` | `0x323a` |
| `0x2c` | `subsys_vendor` | `u16` | Matches `CfgTable` |
| `0x2e` | `subsys_device` | `u16` | Matches `CfgTable` |
| `0x30` | `board_id` | `u16` | Matches `CfgTable` |
| `0x32` | `max_phys` | `u16` | Matches `CfgTable` |
| `0x34` | `reserved0` | `u8[12]` | Reserved |
| `0x40` | `model` | `u8[32]` | ASCII model name, NUL-padded (not NUL-terminated if full 32 chars) |
| `0x60` | `fw_build` | `u8[32]` | ASCII firmware build string, NUL-padded |
| `0x80` | `reserved1` | `u8[128]` | Reserved |

### 7.3. `ECHO_DMA` (`0x0003`)

Bidirectional DMA verification. Direction `BIDIR`, `data_len` in `1..max_transfer_bytes`, both buffers direct (`sgl_addr` = source, `aux_addr` = destination, non-overlapping).

Firmware reads `sgl_addr` into DDR2, computes IEEE 802.3 CRC-32 (polynomial `0xedb88320`, init/final XOR `0xffffffff`, check value `crc32("123456789") = 0xcbf43926`; in Linux kernel: `crc32_le(~0, buf, len) ^ ~0`), writes the bytes out to `aux_addr`, and returns the CRC-32 in `Cqe.residual`.

`cmd` parameters:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `seed` | `u32` | Running CRC-32 seed from prior chunk; `0` to start fresh |
| `0x04` | `flags` | `u32` | Reserved |
| `0x08` | `reserved` | `u8[24]` | Reserved |

The returned CRC verifies the host → card DMA path; byte-by-byte comparison of source and destination verifies card → host.

### 7.4. `PHY_INFO` (`0x0010`)

Direction `FROM_DEVICE`, `data_len = 512`, direct buffer at `sgl_addr`. Returns `PhyInfoTable` — 8 entries of `PhyInfoEntry` (64 bytes each), indexed by PHY number:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `phy_id` | `u8` | PHY index `0..7` |
| `0x01` | `link_state` | `u8` | `0` = disabled, `1` = link down, `2` = link up |
| `0x02` | `link_rate` | `u8` | `0` = unknown, `8` = 1.5 Gbit/s, `9` = 3 Gbit/s, `0x0a` = 6 Gbit/s (*SAS* §5.8) |
| `0x03` | `protocol` | `u8` | `0` = none, `1` = SATA, `2` = SAS, `3` = expander |
| `0x04` | `flags` | `u16` | Bit 0 `PRESENT`, bit 1 `ENABLED`, bit 2 `NCQ_CAPABLE`, bit 3 `DFE_ACTIVE` (adaptation or 6G→3G fallback in progress), bit 4 `DFE_FAILED` (3 consecutive 6G attempts failed; fell back to 3G) |
| `0x06` | `itct_handle` | `u16` | Controller device handle (`>= 8`); `0xffff` if no device |
| `0x08` | `attached_sas_addr` | `u64` | Attached SAS address (`0` for SATA) |
| `0x10` | `invalid_dword_count` | `u32` | Invalid Dword error counter (*SAS* §5.4) |
| `0x14` | `running_disparity_count` | `u32` | Running Disparity Error counter |
| `0x18` | `loss_of_sync_count` | `u32` | Loss of Dword Sync counter |
| `0x1c` | `phy_reset_failed_count` | `u32` | PHY Reset Failed counter |
| `0x20` | `sata_sig_fis` | `u8[20]` | Initial D2H signature FIS for SATA (zeros for SAS) |
| `0x34` | `port_id` | `u8` | Hardware port ID (`0..7`) this PHY belongs to, or `0xff` (`NO_PORT`) if unassigned (protocol `1.3`; `0` on `1.0`–`1.2`) |
| `0x35` | `port_phy_mask` | `u8` | Bitmask of all HBA PHYs sharing `port_id` (wide port, e.g., `0x0f` for an x4 SFF-8087 link; `0` on `1.0`–`1.2`) |
| `0x36` | `dfe_state` | `u8` | `0` = idle, `1` = 6 Gbit/s negotiated, `2` = CTLE gain sweep, `3` = retry after tap saturation, `4` = taps converging, `5` = done |
| `0x37` | `dfe_ctle_gain` | `u8` | Active CTLE gain (`0x0a`, `0x13`, `0x1d`, `0x26`, `0x25`); `0` when not at 6 Gbit/s |
| `0x38` | `dfe_pi_offset` | `i8` | Phase interpolator offset in 1/32 UI steps |
| `0x39` | `dfe_dlev` | `u8` | Measured eye amplitude (`0..31`; `0xff` if unmeasured) |
| `0x3a` | `dfe_h1` | `i8` | First DFE post-cursor tap |
| `0x3b` | `dfe_h2` | `i8` | Second DFE post-cursor tap |
| `0x3c` | `reserved` | `u8[4]` | Reserved |

The `dfe_*` fields and `flags` bits 3–4 are meaningful only when `CAP_DFE` is set; otherwise they are zero.

When a drive is hot-swapped on a PHY, `itct_handle` changes so the host detects the replacement.

**Target addressing:** For commands §7.5–7.9, `target_id` values `0..7` address a direct-attached PHY directly; values `>= 8` address an `itct_handle`.

### 7.5. `PHY_CONTROL` (`0x0011`)

Direction `NONE`, `target_id` = PHY index (`0..7`). `PhyControlCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `action` | `u8` | Action code (below) |
| `0x01` | `rate_mask` | `u8` | Allowed link rates: bit 0 = 1.5, bit 1 = 3, bit 2 = 6 Gbit/s; `0` = unchanged |
| `0x02` | `reserved` | `u8[30]` | Reserved |

| `action` | Name | Behavior (*SAS* §5.10) |
|---|---|---|
| `1` | `LINK_RESET` | Restart PHY link |
| `2` | `HARD_RESET` | Device reset (SAS HARD_RESET / SATA COMRESET) |
| `3` | `DISABLE` | Disable PHY |
| `0x12` | `ENABLE` | Enable PHY |
| `0x20` | `CLEAR_COUNTERS` | Zero PHY error counters |

For actions `1`, `2`, `3` (and `ENABLE` with a new non-zero `rate_mask` on an already-enabled PHY), firmware aborts all in-flight commands on that PHY (posting `ABORTED` CQEs and ensuring DMA is quiesced) *before* completing `PHY_CONTROL`. The command does not wait for link re-establishment; the host observes link state via `PHY_INFO`.

If three consecutive 6 Gbit/s link attempts fail to attach a device and `rate_mask` permits a lower rate, firmware automatically masks 6 Gbit/s on that PHY and falls back to 3 Gbit/s (*SAS* §5.13). Any `LINK_RESET`, `HARD_RESET`, or `ENABLE` re-enables 6 Gbit/s.

### 7.6. `STP_EXEC` (`0x0020`)

SATA drive command. Direction `NONE`, `TO_DEVICE`, or `FROM_DEVICE`; direct buffer or `SGL_INDIRECT`. `StpExecCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `fis` | `u8[20]` | Register H2D FIS (byte 0 = `0x27`) |
| `0x14` | `protocol` | `u8` | `1` = assert SRST, `2` = deassert SRST, `4` = non-data, `5` = PIO, `6` = DMA, `7` = NCQ, `8` = DEVICE RESET (*SAS* §7.5) |
| `0x15` | `ncq_tag` | `u8` | `0..31` when `protocol == 7`, else `0` |
| `0x16` | `aux_len` | `u16` | Length of `aux_addr` D2H FIS buffer (`0` or `>= 20`) |
| `0x18` | `stp_flags` | `u32` | Bit 0 `RETURN_D2H_ALWAYS`, bit 1 `READ_LOG_EXT_RECOVERY` |
| `0x1c` | `reserved` | `u8[4]` | Reserved |

- `Sqe.flags & NCQ` must be set iff `protocol == 7`; the FIS tag (byte 12 bits `[7:3]`) must equal `ncq_tag` and bits `[2:0]` must be zero, otherwise firmware returns `INVALID_PARAM`.
- The host manages NCQ tag allocation and must not mix queued (NCQ) and non-queued commands concurrently on the same drive.
- `RETURN_D2H_ALWAYS`: copy D2H FIS to `aux_addr` on success as well as error (`aux_len >= 20` required). Forbidden with `protocol == 7` (returns `INVALID_PARAM`), because NCQ completions arrive via shared Set Device Bits FIS rather than per-command D2H FIS. For PIO Data-In (`protocol == 5`, `DIR_FROM_DEVICE`), per SATA 3.x §11.7 a successful transfer ends with PIO Setup + Data FIS and no trailing Register D2H FIS, so PM8011 hardware delivers IMQ `0x0000_0200` without a frame: firmware completes with `OK` and `fis_len = 0` (or passes the FIS if hardware attaches one); for Non-Data, DMA, and PIO Data-Out, a missing D2H FIS on `RETURN_D2H_ALWAYS` fails with `DMA_ERROR`.
- `READ_LOG_EXT_RECOVERY`: on an NCQ error, firmware issues `READ LOG EXT` page `10h`, completes the faulting command with `DEVICE_ERROR` (writing status/error/LBA into its D2H FIS), and completes all other queued NCQ commands on that drive with `ABORTED`.

`DEVICE_ERROR` is returned whenever ATA status has `ERR` (bit 0) or `DF` (bit 5) set. `Cqe.detail`:

| Bits | Meaning |
|---|---|
| `[7:0]` | ATA Status |
| `[15:8]` | ATA Error |
| `[23:16]` | D2H FIS bytes written to `aux_addr` (`0` or `20`) |
| `[31:24]` | `0` |

ATAPI is intentionally excluded (FIS + CDB exceeds 32 bytes).

### 7.7. `SSP_EXEC` (`0x0021`)

SAS SCSI command. Same direction and SGL rules as `STP_EXEC`. `SspExecCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `lun` | `u8[8]` | SAM-format LUN |
| `0x08` | `cdb` | `u8[16]` | CDB, zero-padded |
| `0x18` | `task_attr` | `u8` | `0` = SIMPLE, `1` = HEAD OF QUEUE, `2` = ORDERED, `4` = ACA |
| `0x19` | `task_prio` | `u8` | `0..15` |
| `0x1a` | `aux_len` | `u16` | Sense buffer length at `aux_addr` (up to `256`) |
| `0x1c` | `cdb_len` | `u8` | `1..16` |
| `0x1d` | `reserved` | `u8[3]` | Reserved |

Any SCSI status other than `GOOD` returns `DEVICE_ERROR`. `Cqe.detail`:

| Bits | Meaning |
|---|---|
| `[7:0]` | SCSI status (SAM-4) |
| `[15:8]` | `sense_len` bytes written to `aux_addr` (`<= 255`) |
| `[23:16]` | `datapresent`: `0` = none, `1` = response code, `2` = sense data |
| `[31:24]` | `0` |

### 7.8. `SSP_TMF` (`0x0022`)

SAS Task Management Function. Direction `NONE`. `SspTmfCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `lun` | `u8[8]` | SAM-format LUN |
| `0x08` | `function` | `u8` | `0x01` = ABORT TASK, `0x02` = ABORT TASK SET, `0x04` = CLEAR TASK SET, `0x08` = LOGICAL UNIT RESET, `0x10` = I_T NEXUS RESET, `0x80` = QUERY TASK |
| `0x09` | `reserved0` | `u8[3]` | Reserved |
| `0x0c` | `managed_tag` | `u32` | `Sqe.tag` of target command (for ABORT TASK / QUERY TASK), else `0` |
| `0x10` | `reserved1` | `u8[16]` | Reserved |

Because tags are scoped per queue, `SSP_TMF` with a `managed_tag` must be submitted to the same queue as the target command.

`Cqe.detail[7:0]` holds the SAS response code (`0x00` COMPLETE, `0x02` INVALID FRAME, `0x04` NOT SUPPORTED, `0x05` FAILED, `0x08` SUCCEEDED, `0x09` INCORRECT LUN) with `Cqe` status `OK`. Affected commands complete with `ABORTED` *before* `SSP_TMF` completes.

### 7.9. `SMP_EXEC` (`0x0023`)

SAS Management Protocol (expander) request. Direction `BIDIR`, both buffers direct (`sgl_addr` = request of length `data_len`, `aux_addr` = response). Both request and response payloads **exclude** the 4-byte hardware-generated/stripped SMP CRC (`data_len` in `4..1028`, `resp_len` in `4..1028`; requests up to 52 B use the inline TX slot format while requests from 53 to 1028 B use the indirect DDR format). For example, a SAS-1.1 3G `SMP DISCOVER` response is 56 B on the wire and 52 B after hardware CRC stripping. `SmpExecCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `resp_len` | `u32` | Response buffer length (`4..1028`, excluding 4-byte hardware CRC) |
| `0x04` | `reserved` | `u8[28]` | Reserved |

Actual response length equals `resp_len - Cqe.residual`.

### 7.10. `LOAD_WCS` (`0x0004`)

Supplies the PM8011 SAS WCS microcode extracted from the owner's stock flash dump ([Getting Started](getting-started.md#3-extract-your-cards-wcs-microcode)) and activates the SAS/SATA stack. Direction `TO_DEVICE`, `data_len = 2048`, direct buffer at `sgl_addr`.

Firmware validates the table, initializes the SAS block, starts all PHYs, updates `CfgTable.capabilities` (§3.1), and completes the command with the IEEE CRC-32 in `residual`. Drives appear asynchronously once links train.

| Error Status | Cause |
|---|---|
| `INVALID_PARAM` | `detail = 1` (ASIC rev neither B nor C), `2` (bad length), `3` (all words identical), `0` (bad SQE field) |
| `BUSY` | SAS stack already initialized |
| `DEVICE_ERROR` | SAS hardware initialization failed (details in firmware log); command may be retried |
| `UNSUPPORTED` | Firmware lacks `CAP_LOAD_WCS` |

If the host initially configured a non-zero `cmd_timeout_ms` before drives were enabled, it should reconfigure with `cmd_timeout_ms = 0` after `LOAD_WCS` (§10.3).

### 7.11. `FLASH_INFO` (`0x0030`)

Direction `FROM_DEVICE`, `data_len = 64`, direct buffer at `sgl_addr`. Returns `FlashInfoData`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `manuf_id` | `u16` | JEDEC manufacturer ID (`0x00c2` for Macronix MX29LV640EB) |
| `0x02` | `device_id` | `u16` | JEDEC device ID (`0x22cb` for MX29LV640EB) |
| `0x04` | `total_size` | `u32` | Total flash size (`0x800000` = 8 MiB) |
| `0x08` | `sector_size` | `u32` | Uniform logical sector size (`0x10000` = 64 KiB) |
| `0x0c` | `bank_size` | `u32` | Bank size (`0x400000` = 4 MiB) |
| `0x10` | `active_bank` | `u8` | Next-boot bank from selector: `1`, `2`, or `0` (invalid/corrupt) |
| `0x11` | `booted_bank` | `u8` | Currently running bank: `1`, `2`, or `0` (unknown) |
| `0x12` | `bank1_valid` | `u8` | `1` if bank 1 passes container & checksum check, else `0` |
| `0x13` | `bank2_valid` | `u8` | Same for bank 2 |
| `0x14` | `reserved` | `u8[4]` | Reserved |
| `0x18` | `bank1_header` | `u8[20]` | First 20 bytes at flash `0x010000` |
| `0x2c` | `bank2_header` | `u8[20]` | First 20 bytes at flash `0x410000` |

A bank is valid iff offset `+0x10000` starts with `SANDMAN` and the byte sum over `+0x10000..+0x390000` is `0 (mod 256)` — matching stock ILA's validation criteria.

### 7.12. `FLASH_READ` (`0x0031`)

Direction `FROM_DEVICE`, `data_len` in `1..65536`, direct buffer at `sgl_addr`. `FlashRwParams` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `offset` | `u32` | Byte offset in flash (`offset + data_len <= 0x800000`) |
| `0x04` | `flags` | `u32` | Reserved |
| `0x08` | `reserved` | `u8[24]` | Reserved |

### 7.13. `FLASH_WRITE_SECTOR` (`0x0032`)

Erases one 64 KiB sector, writes it, and verifies every byte. Direction `TO_DEVICE`, `data_len = 65536`, direct buffer at `sgl_addr`, `cmd` = `FlashRwParams` with `offset` aligned to `0x10000`.

**Firmware-enforced write protections (cannot be bypassed by the host):**

| Forbidden Condition | Status |
|---|---|
| `offset < 0x010000` (ILA bootblock) | `INVALID_PARAM` |
| `offset == 0x400000` (bank selector; only modified by `FLASH_SWITCH_BANK`) | `INVALID_PARAM` |
| Sector belongs to the currently booted bank | `INVALID_PARAM` |
| Active selector bank != booted bank, or either is unknown | `BUSY` |
| Unsupported NOR chip or erase geometry | `UNSUPPORTED` |

Writable ranges are therefore strictly `0x410000..0x7fffff` when booted from bank 1, and `0x010000..0x3fffff` when booted from bank 2.

On `DEVICE_ERROR`, `detail[31:24]` gives the failure reason (`1` = timeout, `2` = chip error, `3` = verify mismatch) and `detail[23:0]` gives the flash offset. The sector is left indeterminate and the write may be retried.

### 7.14. `FLASH_SWITCH_BANK` (`0x0033`)

Selects the bank for the next boot. Direction `NONE`, `data_len = 0`. `FlashSwitchParams` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `target_bank` | `u8` | `1` or `2` |
| `0x01` | `magic` | `u8[3]` | ASCII `SWB` |
| `0x04` | `reserved` | `u8[28]` | Reserved |

If the target bank fails validation (§7.11), firmware returns `INVALID_PARAM` without touching flash. Otherwise it rewrites sector `0x400000` (`[target_bank, 0xff, ..., checksum_complement]`). The running bank is unaffected until reset/power cycle; until then, `FLASH_WRITE_SECTOR` returns `BUSY`. If DMA is broken, use `DB_EMERGENCY_SWITCH_BANK` (§3.6).

**Flash command timing:** Flash operations execute synchronously (up to ~5 s per sector erase), pausing other commands while `heartbeat` continues incrementing (since `1.2`; earlier versions paused `heartbeat`). `cmd_timeout_ms` does not abort them; hosts must wait at least 15 seconds.

### 7.15. `ASYNC_EVENT` (`0x0005`)

`OP_ASYNC_EVENT` notifies the host when a PHY state changes so the host does not need to poll `PHY_INFO`. Direction is `NONE`, and all SQE fields other than `opcode` and `tag` must be zero. The command is accepted only on queue `0`; submitting it on any other queue returns `INVALID_PARAM`.

The host keeps one `ASYNC_EVENT` command armed on queue `0`. Firmware completes it when there is an event to report:

- **No pending events:** the command stays pending with no timeout (`cmd_timeout_ms` does not apply). Other commands on queue `0` proceed normally past it.
- **Event occurs:** firmware completes the command with `OK` and sets `Cqe.detail` (`AsyncEventDetail`) with all PHYs that changed. The host reads `PHY_INFO` and re-arms a new `ASYNC_EVENT`.
- **No command armed:** firmware accumulates events in an internal bitmask. The next `ASYNC_EVENT` completes immediately with the accumulated mask and clears it.
- **Already armed:** a second concurrent `ASYNC_EVENT` fails immediately with `BUSY`.
- **`DB_SOFT_RESET`:** cancels any pending `ASYNC_EVENT` without posting a CQE and clears the accumulated event mask. After `DB_CFG_COMMIT`, the host re-arms it.

`Cqe.detail` (`AsyncEventDetail`):

| Bits | Name | Meaning |
|---|---|---|
| `[15:0]` | `phy_mask` | Bitmask of PHYs that changed (one bit per PHY) |
| `[23:16]` | `event_flags` | Bit 0 `EVENT_PHY_CHANGE` (`link_state` or `itct_handle` changed); bit 1 `EVENT_BROADCAST` (expander BROADCAST received) |
| `[31:24]` | — | `0` |

In `v0.3.0`, firmware samples `SSPA_BROADCAST` on active PHYs, sets `EVENT_BROADCAST` (bit 1) in `event_flags` alongside the corresponding bits in `phy_mask`, and automatically triggers asynchronous expander re-discovery (`ExpanderDiscovery`, mark-and-sweep after debounce). An event only signals that a PHY or expander topology changed — by the time the host reads `PHY_INFO` / `TARGET_LIST`, a link may already have bounced back (check `itct_handle` to detect drive replacement). PHYs reset or toggled by the host via `PHY_CONTROL` are also reported in `phy_mask`.

An armed `ASYNC_EVENT` occupies one of the `N - 1` in-flight slots of queue `0` (§8). Firmware without `CAP_AEN` returns `INVALID_OPCODE`.

### 7.16. `TARGET_LIST` (`0x0012`)

Returns all active targets known to firmware — both direct-attach devices and devices discovered behind SAS expanders (up to `MAX_TARGETS = 248`, ITCT handles `8..255`). Requires `CAP_EXPANDER`. Direction `FROM_DEVICE`, `data_len >= 16` (`16 + 32 * max_entries`, e.g., `7952` B for all 248 targets), direct buffer at `sgl_addr`.

Buffer starts with `TargetListHeader` (16 bytes):

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `count` | `u16` | Number of `TargetEntry` records written into the buffer |
| `0x02` | `total_targets` | `u16` | Total targets currently known to firmware (may exceed `count` if buffer was smaller) |
| `0x04` | `generation` | `u32` | Monotonically increasing topology generation counter |
| `0x08` | `flags` | `u32` | Bit 0 `TARGET_LIST_DISCOVERY_IN_PROGRESS`: SMP discovery is active; host should re-poll |
| `0x0c` | `reserved` | `u32` | Reserved |

Immediately followed by `count` records of `TargetEntry` (32 bytes each):

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `itct_handle` | `u16` | Active ITCT handle (`8..255`), passed in `Sqe.target_id` for I/O and `TARGET_RESET` |
| `0x02` | `protocol` | `u8` | `1` = SATA/STP, `2` = SAS/SSP, `3` = SAS expander |
| `0x03` | `link_rate` | `u8` | Negotiated link rate (`8` = 1.5, `9` = 3, `0x0a` = 6 Gbit/s) |
| `0x04` | `port_id` | `u8` | Root HBA hardware port ID (`0..7`) |
| `0x05` | `parent_phy_mask` | `u8` | Bitmask of HBA PHYs forming the root wide port |
| `0x06` | `expander_phy_id` | `u8` | PHY index on parent expander (`0..254`), or HBA PHY index (`0..7`) for direct-attach |
| `0x07` | `flags` | `u8` | Bit 0 `BEHIND_EXPANDER`, bit 1 `NCQ_CAPABLE`, bit 2 `DIRECT_ATTACH` |
| `0x08` | `sas_addr` | `u64` | 64-bit SAS address of the target (non-zero for SAS, expander, and STP behind an expander; `0` for direct SATA) |
| `0x10` | `parent_sas_addr` | `u64` | 64-bit SAS address of parent expander (`0` for direct-attach) |
| `0x18` | `parent_handle` | `u16` | ITCT handle of parent expander, or `0xffff` for direct-attach |
| `0x1a` | `reserved` | `u8[6]` | Reserved |

`Cqe.detail` packs `TargetListDetail`: bits `[15:0]` = `count`, bits `[31:16]` = `total_targets`. `Cqe.residual` equals `data_len - (16 + 32 * count)`.

### 7.17. `TARGET_RESET` (`0x0013`)

Resets a single target addressed by `Sqe.target_id = itct_handle` (`8..255`) without disrupting sibling drives sharing an expander uplink wide port. Requires `CAP_EXPANDER`. Direction `NONE`, `data_len = 0`. `TargetResetCmd` in `cmd`:

| Offset | Field | Type | Description |
|---|---|---|---|
| `0x00` | `action` | `u8` | `1` = `TARGET_LINK_RESET`, `2` = `TARGET_HARD_RESET` |
| `0x01` | `reserved` | `u8[31]` | Reserved |

- For direct-attach targets, firmware performs the corresponding `PHY_CONTROL` link or hard reset on the target's PHY.
- For expander-attached targets, firmware aborts in-flight commands for that handle (completing them with `ABORTED` before `TARGET_RESET` completes) and sends `SMP PHY CONTROL` (`LINK RESET` or `HARD RESET`) to the parent expander for `expander_phy_id`.
- **Handle invalidation:** Once `SMP PHY CONTROL` is accepted and `TARGET_RESET` completes with `OK`, firmware removes the reset disk's old `itct_handle` from `TARGET_LIST` (any concurrent commands sent to it complete with `LINK_DOWN`) and schedules expander re-discovery after the broadcast debounce window. The host must wait for the disk to reappear in `TARGET_LIST` with a fresh `itct_handle`. (A cascaded expander keeps its handle while targets behind it remain referenced.)

## 8. Ring Mechanics

SQ and CQ share depth `N` (power of two). Indices wrap modulo `N` (`0..N-1`).

- **SQ:** Host writes at `sq_tail`, firmware reads at `sq_head`. `sq_tail == sq_head` means empty; at most `N - 1` entries may be occupied.
- **CQ:** Host zeroes the ring before `DB_CFG_COMMIT`. First-lap phase is `1`, inverting on every wrap. An entry is new when its phase bit equals the expected phase.
- **In-flight invariant:** At most `N - 1` commands may be outstanding per queue (a command ceases to be outstanding only once the host consumes its `Cqe`). This prevents CQ overflow without requiring a CQ head register.

**Host ordering:**

1. Write `Sqe` to ring.
2. Write memory barrier (`dma_wmb()`).
3. Write doorbell word to `BAR0+0x40`.

When polling CQ: read `Cqe.status` first, issue a read barrier (`dma_rmb()`), then read remaining fields and DMA buffers.

**Firmware ordering:**

1. Complete all data BDMA transfers for the command.
2. Write the entire 16-byte `Cqe` in a single BDMA descriptor and wait for completion.
3. Trigger the interrupt if `IRQ_ENABLE` is set.

Because each `Cqe` is 16-byte aligned, it maps to a single PCIe TLP within one cache line. Commands within a queue are started in order but may complete out of order.

`max_queues * (max_queue_depth - 1)` must not exceed the capacity of GSM queue #9.

## 9. Interrupts

Firmware signals interrupts identically across all modes by writing `u32(1)` via BDMA to AXI `0x1c0_00000000 + 4 * vector` (*PCIe* §6.2). The host configures the interrupt mode in PCI config space, and hardware translates the write into MSI-X, MSI, or INTx.

| Mode | Vector | Host ISR Action |
|---|---|---|
| MSI-X | `QueueDesc.msix_vector` | Drain that queue's CQ |
| MSI | `0` | Drain all queues' CQs |
| INTx | `0` | Check `OUTDB_STATUS & 0x01`; write `0x01` to `OUTDB_CLEAR`; read back `OUTDB_STATUS`; drain all CQs |

Under INTx, clearing `OUTDB_CLEAR` *before* draining CQs prevents losing completions arriving concurrently. Spurious interrupts and coalesced completions are normal.

## 10. Lifecycle Sequences

### 10.1. Initialization Handshake

| Step | Host | Firmware |
|---|---|---|
| 1 | | Writes `BOOTING`, populates `CfgTable`, writes `CTCFG_OFFSET` and `CTMEM_OFFSET`, writes `READY` |
| 2 | Reads `SCRATCHPAD`; waits up to 30 s if `BOOTING` | |
| 3 | Validates card signature (§10.2) | |
| 4 | Masks interrupts; if state != `READY`, sends `DB_SOFT_RESET` | Returns to `READY` |
| 5 | Enables bus mastering, allocates IRQs, rings, and `QueueDesc[]` | |
| 6 | Writes host half of `CfgTable`, barrier, sets `DB_CFG_COMMIT` | Validates config, reads `QueueDesc[]`, writes `RUNNING`, clears bit |
| 7 | Observes bit cleared and `RUNNING`, unmasks interrupts | |

### 10.2. Stock Card Protection

Because stock HPE firmware and `pm8011-hba` share PCI ID `103c:323a`, the driver validates the card using **read-only BAR0 accesses** before touching any register or enabling bus mastering:

1. `(CTCFG_OFFSET & 0xffff) == 0x10`
2. `CTMEM_OFFSET >= 0x250`, aligned to `0x1000`, and `CfgTable` fits inside BAR0
3. `CfgTable.signature == "PM8011H\0"`
4. `CfgTable.proto_major == 1`

If any check fails, the driver logs the reason and returns `-ENODEV` without writing to BAR0 or enabling bus mastering.

### 10.3. Shutdown and Hang Recovery

Normal shutdown: stop submissions, mask interrupts, issue `DB_SOFT_RESET`, disable bus mastering, free DMA memory.

Drivers serving disks set `cmd_timeout_ms = 0` (drive spin-up and cache flushes can take tens of seconds; the OS SCSI layer owns I/O timeouts). Hung drive commands are recovered via `SSP_TMF` or `PHY_CONTROL`, escalating to controller reset (`DB_SOFT_RESET` → re-zero rings → `DB_CFG_COMMIT`) only if needed.

If a controller command exceeds `cmd_timeout_ms` (or the host watchdog) without completing, the host performs the shutdown sequence and frees DMA memory only *after* `DB_SOFT_RESET` succeeds or bus mastering is disabled.

## 11. Hardware Verification Matrix

**Verified on live P212 (`103c:3241`) and embedded P410i (`103c:3245`) hardware** (release `0.3.2`, protocol `1.3`, with `pm8011_hba.ko` DKMS `0.3.2` on Linux 6.12 and **Proxmox VE 7.0 `7.0.14-30-pve`** across **Bank 1 and Bank 2**, on an **HP ProLiant DL180 G6 12-LFF 3G SAS expander backplane**, and on an **HP ProLiant DL360 G6** with **4× direct-attach 6.0 Gbit/s SAS drives**): `DB_CFG_COMMIT` queue bringup (4 queues, depth 256), live >4 GiB 40-bit DMA (`DMA_BIT_MASK(40)`, `< 1 TiB`), BDMA and `ECHO_DMA` up to 1 MiB, 4 MSI-X vectors (`PCI_IRQ_AFFINITY`, `missed_irqs = 0`), `LOAD_WCS` and autonomous Flash WCS (`PM8011WC` @ `0x300000` / `0x700000`, CRC-32 `0x9abc28a7`), active-bank `ExpROM` window switching (`AXI 0x1840340000` on Bank 1 and `AXI 0x1840740000` on Bank 2) with the `52,736 B` combined Legacy+UEFI x64 Option ROM (Legacy DDIM Runtime Shrink to `11.5 KiB` shadow RAM + PIT Ch0 + EDD 3.0), `PHY_INFO` (including live 6.0 Gbit/s DFE adaptation `CAP_DFE` with zero PHY error counters and wide-port `port_id`/`port_phy_mask`), `PHY_CONTROL`, staggered direct-attach SAS `NOTIFY (ENABLE SPINUP)`, `OP_ASYNC_EVENT` (`CAP_AEN`, including automatic re-arm across `controller_reset`), wide-port `x4` SAS expander discovery (`CAP_EXPANDER`, `SMP_EXEC`, `OP_TARGET_LIST` — SAS + SATA NCQ `qd 32` + SES enclosure, native `smartctl -H` `CK_COND` & ATA error D2H FIS pass-through, `OP_TARGET_RESET` under concurrent I/O with zero sibling errors, `IOST` via cached `kseg0`), end-to-end Legacy BIOS boot into Proxmox VE + ZFS (`softdep hpsa` coexistence) on both P212 and P410i, runtime GSM log ring, dual-bank `FLASH_*` reads/writes/verification (Macronix CFI), `FLASH_SWITCH_BANK`, and `DB_EMERGENCY_SWITCH_BANK` with recovery via `controller_reset`.

| Item | Status / Risk | How to Verify |
|---|---|---|
| MSI-X window `0x1c0_00000000` | Verified on P212 & P410i (4 vectors, `PCI_IRQ_AFFINITY`) | `/proc/interrupts` increments; `missed_irqs = 0`; no `"completed without an interrupt"` in `dmesg` |
| `Cqe` single-transaction ordering & 32-bit `CfgTable` writes | Verified on P212 & P410i (`ECHO_DMA` up to 1 MiB + live Proxmox VE ZFS) | Multi-hour `fio --verify` soak; no bad-tag warnings |
| Autonomous Flash WCS (`PM8011WC`) & Bank 1 / Bank 2 `ExpROM` (`52,736 B` Option ROM) | Verified on P212 (Bank 1 & Bank 2) and P410i (Bank 2) | `fw_log` Flash WCS CRC-32 + `/sys/bus/pci/devices/.../rom` readback + `inspect-rom` |
| 6 Gbit/s DFE receiver adaptation (`CAP_DFE`) & staggered SAS `NOTIFY (ENABLE SPINUP)` | **Verified live on P410i** (4× direct-attach 6.0 Gbit/s SAS drives, `0/0/0/0` PHY errors, full Proxmox VE boot) | `phy_info` `6G` + `dfe=done` + zero error counters; test 6G SATA & 6G expanders |
| `LOAD_WCS`, `PHY_INFO`, `PHY_CONTROL`, `OP_ASYNC_EVENT` (`CAP_AEN`, re-arm across `controller_reset`) | Verified on P212 & P410i (8 PHYs, `aen_events` before & after `controller_reset`) | Live drive hot-plug to confirm end-to-end SCSI rescan |
| Wide port & SAS expander (`CAP_EXPANDER`, `SMP_EXEC`, `TARGET_LIST`, `IOST` via `kseg0`) | Verified live on DL180 G6 12-LFF 3G expander (`x4` wide port, 3 SAS + 2 SATA NCQ `qd 32` + SES enclosure, zero PHY errors, full Proxmox VE boot) | Cascaded multi-expander soak, `TARGET_RESET` under load, and long `fio --verify` runs |
| `SasTransport::reset()` & Option ROM → OS handoff | Verified live for Legacy BIOS (DDIM shrink + PIT Ch0) → Proxmox VE `7.0.14-30-pve` on P212 & P410i; UEFI x64 OS boot pending | Boot UEFI x64 Option ROM → OS handoff with attached drive |
| `FLASH_*` (Macronix CFI) & `DB_EMERGENCY_SWITCH_BANK` | Verified on P212 (both banks + emergency switch + `controller_reset`) and P410i (256 KiB slot swap in Bank 2) | `flash-info`, 56-sector write + `flash-read` compare, `emergency-switch-bank` |
| >4 GiB DMA addresses within 40-bit mask (`CAP_DMA_64BIT`, `DMA_BIT_MASK(40)` `< 1 TiB`) | **Verified live on Proxmox VE `7.0.14-30-pve`** (P212 & P410i) | `dmesg` `DMA 40-bit (sq0=...)` + sustained `fio --verify` |
| INTx and `OUTBOUND_INTR_MASK` | Pending hardware test | Boot with `pci=nomsi` or `msi_bus=0` |
| Boards other than P212 / P410i (P410, P411, P812, P711m, P712m) | Pending hardware test | Check `board` and `state` in sysfs, run `ECHO_DMA` & `target-list` |
| GSM queue #9 max depth | Pending hardware test | Saturate all queues concurrently |
| Sustained multi-hour disk I/O soak (`STP_EXEC`, `SSP_EXEC`, `SSP_TMF`, `TARGET_RESET`) | Live Proxmox VE OS & ZFS operational on P212 (3G expander) & P410i (6G direct SAS); dedicated `verify-disk.sh --mode soak` ongoing | `tools/scripts/verify-disk.sh`, `fio --verify=crc32c` |
| Abort-before-complete ordering for `PHY_CONTROL` / `TARGET_RESET` / `SSP_TMF` | Pending live stress test | Hot-unplug drive under I/O; zero unknown-tag logs |
| Firmware NCQ `READ LOG EXT 10h` recovery | Pending live SATA drive test | Media error under queued NCQ reads |
| `CK_COND` D2H FIS on success (`IOST` bit 21) | Pending live SATA drive test | `smartctl -H /dev/sdX` on SATA drive |
| Log ring before `CfgTable` publication (`BOOTING`) | Pending | `pm8011-vfio bar0 … read-log` during `BOOTING` |
| Intel CFI NOR flash (`0x0001`/`0x0003`) | Mock-tested only (P212 & P410i use AMD/Macronix `0x0002`) | `flash-info`, `flash-read`, inactive-bank write on Intel NOR board |
