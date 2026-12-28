# `hpsa` and CISS Reference Notes

Derived from Linux v6.12 (`drivers/scsi/hpsa.c`, `hpsa.h`, `hpsa_cmd.h`) and static analysis of `ccissflash`. Hardware registers and firmware addresses cross-reference [`re/registers/pm8011-pcie-dma.md`](../../re/registers/pm8011-pcie-dma.md).

**Design takeaway:** Implement a dedicated minimal HBA protocol ([`docs/protocol.md`](../../docs/protocol.md)) rather than emulating CISS/RAID, while borrowing four proven mechanisms from CISS: a scratchpad readiness word, completion phase bits, lower-4 GiB queue rings with 64-bit data pointers, and single-write doorbell posting via `BAR0+0x40`. See §7.

## 1. Initialization Flow

`hpsa_init_one` (`hpsa.c:8662`) for P212:

1. Match `board_id 0x3241103C` → select `SA5_access` (`hpsa.c:181`).
2. In `kdump` (`reset_devices`) only: reset card via `hpsa_init_reset_devices` (`hpsa.c:7967`).
3. `hpsa_pci_init` (`hpsa.c:7868`):
   - Disable ASPM, enable PCI device, request regions, enable bus mastering.
   - Allocate MSI-X vectors (`hpsa_interrupt_mode`, `hpsa.c:7510`).
   - Map first `0x250` bytes of BAR0 (`hpsa.c:7909`).
   - Poll `BAR0+0xB0` for `0xffff0000` (up to 120 s at 100 ms intervals; `hpsa.c:7589`, `hpsa.h:352–354`).
   - Locate `CfgTable` and `TransTable` (`hpsa.c:7644`), read limits (`hpsa.c:7711`), verify `CISS` signature.
   - Enter simple mode (`hpsa.c:7826`).
4. DMA masks: 64-bit streaming (fallback 32-bit, `hpsa.c:8739`); coherent DMA remains 32-bit.
5. Mask interrupts, request IRQs, allocate command pool and SG chains.
6. Transition to performant mode (`hpsa_put_ctlr_into_performant_mode`, `hpsa.c:9475`).
7. Unmask interrupts, scan devices, start background monitors.

## 2. `CfgTable`

### Discovery (`hpsa_find_cfg_addrs`, `hpsa.c:7614`)

- `readl(BAR0+0xB4) & 0xffff` — PCI config-space offset of the BAR containing `CfgTable`.
- `readl(BAR0+0xB8)` — byte offset of `CfgTable` within that BAR.
- `TransTable = CfgTable + TransMethodOffset`.

### Layout (`hpsa_cmd.h:651`)

| Offset | Field | Offset | Field |
|---|---|---|---|
| `0x00` | Signature (`CISS`) | `0x44` | `MaxScatterGatherElements` |
| `0x04` | `SpecValence` | `0x48` | `MaxLogicalUnits` |
| `0x08` | `TransportSupport` | `0x4c` | `MaxPhysicalDevices` |
| `0x0c` | `TransportActive` | `0x50` | `MaxPhysicalDrivesPerLogicalUnit` |
| `0x10` | `TransportRequest` | `0x54` | `MaxPerformantModeCommands` |
| `0x14` | `command_pool_addr_hi` | `0x58` | `MaxBlockFetch` |
| `0x18` | `CoalIntDelay` | `0x5c`, `0x60` | `PowerConservation` Support / Enable |
| `0x1c` | `CoalIntCount` | `0x64` | `TMFSupportFlags` |
| `0x20` | `CmdsOutMax` | `0x68` | `TMFTagMask[8]` |
| `0x24` | `BusTypes` | `0x78` | `misc_fw_support` |
| `0x28` | `TransMethodOffset` | `0x7c` | `driver_version[32]` |
| `0x2c` | `ServerName[16]` | `0x9c` | `max_cached_write_size` |
| `0x3c` | `HeartBeat` | `0xa0` | `driver_scratchpad[16]` |
| `0x40` | `driver_support` | `0xb0` | `max_error_info_length` |

### Mode Switching

Write `TransportRequest`, write `1` to `BAR0+0x20`, wait for bit `0` to clear (`hpsa.c:7799`), and verify `TransportActive`.

Mode bits (`hpsa_cmd.h:153–158`): simple `0x2`, performant `0x4`, ioaccel1 `0x80`, ioaccel2 `0x100`, short tags `0x20000000`, directed MSI-X `1<<30`.

## 3. Command Format

`struct CommandList`, 128-byte aligned (`hpsa_cmd.h:428–458`):

| Offset | Field | Size |
|---|---|---|
| `0x00` | `ReplyQueue`, `SGList`, `SGTotal` | 1 + 1 + 2 |
| `0x04` | `tag` | 8 |
| `0x0c` | `LUN` | 8 |
| `0x14` | `CDBLen`, `type_attr_dir`, `Timeout` | 1 + 1 + 2 |
| `0x18` | `CDB` | 16 |
| `0x28` | `ErrDesc` (addr, len) | 8 + 4 |
| `0x34` | `SG[32]` | 32 × 16 |

`SGDescriptor` (`hpsa_cmd.h:378`): 64-bit address, 32-bit length, 32-bit `Ext` (`0x80000000` = chain, `0x40000000` = last entry; `hpsa_cmd.h:31–32`).

## 4. Performant Mode

### Setup (`hpsa.c:9176`)

`TransTable` (`hpsa_cmd.h:694`):

| Field | `hpsa` Value |
|---|---|
| `BlockFetch[8]` | `5, 6, 8, 10, 12, 20, 28, 36` (in 16-byte blocks) |
| `RepQSize` | `max_commands` |
| `RepQCount` | Number of reply queues (≤ 64) |
| `RepQCtrAddrLow32/High32` | `0` |
| `RepQAddr[i]` | `upper = 0`, `lower = busaddr` (must reside below 4 GiB) |

### Submission (`set_performant_mode`, `hpsa.c:1051`)

Because `CommandList` is 128-byte aligned, the lower bits encode the fetch size so the card fetches the command in a single DMA:

```c
busaddr |= 1 | (blockFetchTable[SGList] << 1);
writel(busaddr, BAR0 + 0x40);
readl(BAR0 + 0xB0); // flush posted write (hpsa.h:420-424)
```

### Completion (`SA5_performant_completed`, `hpsa.h:489`; `next_command`, `hpsa.c:993`)

- Reply queue is an array of 64-bit entries in host memory.
- Bit 0 = phase bit: entry is valid when bit 0 equals `wraparound` (which flips on every ring wrap).
- Bit 1 = error flag (details in `ErrorInfo`, `hpsa_cmd.h:398`).
- `tag >> 4` = command slot index.

Under MSI-X no MMIO reads are required in the ISR. Under legacy INTx, `hpsa` reads `0x9C`, writes `1` to `0xA0`, and reads `0x9C` back to flush.

## 5. Liveness Monitoring and Reset

### Heartbeat and Lockup

- `detect_controller_lockup` (`hpsa.c:8294`): declares lockup if `HeartBeat` stops advancing for 30 s (240 s during firmware flash).
- `controller_lockup_detected` (`hpsa.c:8267`): reads scratchpad; if still `0xffff0000`, triggers doorbell `0x80`, then disables the device and fails pending I/O.
- Stock firmware 6.64 writes `code << 16 | detail` to scratchpad on lockup (`fw 0x145574`).

### Reset Methods

| Method | Condition | Source |
|---|---|---|
| Doorbell `0x20` | `misc_fw_support & 0x10` | `hpsa.c:7291` |
| CISS soft-reset message | `misc_fw_support & 0x02` only | `hpsa.c:8165` |
| PM `D3hot → D0` | Neither bit set | `hpsa.c:7183` |

Stock 6.64 advertises `0x13`, so P212 uses doorbell `0x20`. `hpsa` waits 10 s, waits for readiness, and confirms `driver_version` was cleared. Because PM8011 has no PCIe FLR (`reset_method=bus`), custom firmware needs its own reliable software reset doorbell (`DB_SOFT_RESET`).

## 6. CISS and BMIC Opcodes

### Opcodes (`hpsa_cmd.h`)

| Group | Opcodes |
|---|---|
| CISS | `INQUIRY 0x12`, `REPORT_LOG 0xc2`, `REPORT_PHYS 0xc3`, `CISS_READ 0xc0`, `GET_RAID_MAP 0xc8` |
| BMIC `CDB[0]` | `READ 0x26`, `WRITE 0x27` |
| BMIC `CDB[6]` | `IDENTIFY_CONTROLLER 0x11`, `IDENTIFY_PHYSICAL_DEVICE 0x15`, `SENSE_CONTROLLER_PARAMETERS 0x64`, `SENSE_STORAGE_BOX_PARAMS 0x65`, `SENSE_SUBSYSTEM_INFORMATION 0x66`, `CACHE_FLUSH 0xc2`, `SET_DIAG 0xF4`, `SENSE_DIAG 0xF5`, `FLASH_FIRMWARE 0xF7` |

`hpsa` detects flashing via `CDB[0] == 0x27 && CDB[6] == 0xF7` (`is_firmware_flash_cmd`, `hpsa.c:1122`) and extends the lockup timeout to 240 s.

### How `ccissflash` Updates Firmware

From static analysis of `WriteFlashArrayControllerFirmware::visit` (`0x00736850`):

1. `PauseBackgroundActivity` (512 B buffer).
2. `FreeCollectedBuffer` (512 B buffer).
3. Loop `CollectBuffer`: splits image into `0x4000`-byte chunks with a 4-byte parameter `(part_lo, total_lo, part_hi, total_hi)`, 1-indexed (`0x00736cb0..0x00736d27`).
4. `FlashControllerFirmware` (non-data): commits the collected buffer to flash (`0x00736f63`).
5. `ResumeBackgroundActivity` (512 B buffer).

The card buffers the entire firmware image in RAM before programming flash.

## 7. Custom Protocol vs. CISS Subset

| Aspect | Custom SQ/CQ Protocol | CISS Subset |
|---|---|---|
| Firmware complexity | Ring descriptors, SQ/CQ, doorbells | Plus `CfgTable`, transport modes, `BlockFetch`, LUN routing, `REPORT_LOG`/`PHYS`, BMIC |
| Host driver | Clean standalone HBA driver | Reuses `hpsa`, which assumes RAID semantics |
| Device model | Direct SAS/SATA targets | Logical volumes + hidden physical drives |
| Command posting | `BAR0+0x40` hardware FIFO (GSM queue #9) | Same `BAR0+0x40` FIFO |
| Risk | Own protocol bugs (mitigated by shared Rust/C tests) | Undocumented `hpsa` assumptions |

**Conclusion:** A clean custom SQ/CQ protocol ([`docs/protocol.md`](../../docs/protocol.md)) avoids RAID baggage while leveraging PM8011's native `BAR0+0x40` → GSM queue #9 hardware FIFO, BDMA FIFOs `0x4b` (host → card, group 2) and `0x45` (card → host, group 0), and BDMA MSI-X writes (`u32(1)` to AXI `0x1c0_00000000 + 4 * vector`). Avoid sending doorbells `0x40` or `0x80` to stock firmware, as stock AAP1 enters its fatal error handler on those bits.
