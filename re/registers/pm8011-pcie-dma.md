# PM8011 (Smart Array P212): PCIe Endpoint, BARs, DMA, and MSI-X

Originally compiled from static analysis of the unpacked AAP1 and IOP firmware images (HPE 6.64) and passive PCIe configuration space dumps; key paths — command ingestion from `BAR0+0x40` via GSM queue #9, BDMA DDR2↔DDR2 and host↔DDR2 transfers up to 1 MiB, and 4 MSI-X vectors via AXI `0x1c0_00000000 + 4 * n` — have since been confirmed on live P212 hardware running `pm8011-hba` `[verified]`.

**Summary.** The full host ↔ controller command and completion path reconstructed from stock firmware 6.64:

- Writes to `BAR0+0x40` enter hardware GSM queue #9, consumed by AAP1;
- AAP1 fetches the command from host RAM via BDMA, and IOP receives the fetched command;
- AAP1 writes the completion back to host RAM via BDMA;
- MSI-X vector `n` is triggered by writing `1` to internal AXI address `0x1c0_00000000 + 4 * n`; firmware never reads the MSI-X table itself;
- `CfgTable` resides in BAR0 and the default MSI-X vector is `0` (both read from `boot_cfg`);
- Transfer directions for all seven BDMA arbitration groups come from an explicit table in `aap1.mem`;
- GSM ring queues are fully documented: descriptors, pointers, interrupt vectors, error registers, cold-start initialization sequence, and depths of all 128 queues (§4.3). Host command port queue #9 has depth 1024.

See §§5–6 for details and §9 for remaining open items (`Cold` initialization, BAR2, and >4 GiB IOVA testing with `iommu.forcedac=1`).

## Sources and Conventions

| Source | Description |
|---|---|
| `firmware.bin` | HPE 6.64, 4 MiB, SHA-256 `f614538a06ee0157345c1c59b67d0902b507a1df02bd0d68c4ac8480d344c286` |
| `p212-exprom.bin` | Option ROM dump, SHA-256 `8b85e7e4d16b471deaf8ec11122e317d0067aee02ce0df1839dc32d3ef81676b` |
| `hpsa.c`, `hpsa.h`, `hpsa_cmd.h` | Linux v6.12, `drivers/scsi/` |
| `lspci -vv -xxxx` | Passive dump from a live P212 card |
| `aap1.mem` | Unpacked AAP1 (FFR) ELF, SHA-256 `bb79a24a48506209c4c1475c1c2fb7bb3b6aa6779d478945c80138651bb3613b` |
| `firmware.stp` | Unpacked IOP (FFR) ELF, SHA-256 `8e21066bcda1ead913eacf0c0351b0826743a3d618aba34ba829a74daf251747` |

CPU address to `firmware.bin` file offset conversion:

- Bootblock (ILA): `fw = addr - 0xbfc00000`
- Uncompressed IOP image (ZMR mode): `fw = addr - 0xe0000000 + 0x0b0000`

Address prefixes used in this document:

| Format | Meaning |
|---|---|
| `fw 0x…` | File offset in `firmware.bin` |
| `aap1 0x9c6…` | Code VMA in `aap1.mem` |
| `iop 0x808…`, `iop 0x98a…` | Code VMA in `firmware.stp` |
| `0xbf8…`, `0xbca…` | MIPS-side MMIO register address |

Note: the uncompressed `0xe0000000` image belongs to **IOP** (not AAP1); its functions match `firmware.stp` (`fw 0x1455dc` = `iop 0x80877b78`, `fw 0x1453fc` = `iop 0x80877998`, `fw 0x0e6aa4` = `iop 0x80818208`).

GSM is mapped at different addresses per core/bus: AAP1 sees `0xbc400000`, IOP sees `0xbfc00000`, and AXI sees `0x10_00400000`.

**Verification tags:**
- `[verified]` — confirmed on live hardware or authoritative Linux driver source (`hpsa`).
- `[static]` — directly observed in disassembly or binary dump.
- `[inferred]` — deduced from multiple observations; not directly proven.
- `[unverified]` — hypothesis or not yet established; verify before relying on it.

## 1. Host-Side BARs

| BAR | Live Card | Contents | Tag |
|---|---|---|---|
| BAR0 | 2 MiB, 64-bit, non-prefetchable | CISS registers in first `0x250` bytes; MSI-X table at `+0x1c2000`, PBA at `+0x1c4000` | `[verified]` |
| BAR2 | 4 KiB, 64-bit, non-prefetchable | Maps to AXI `0x0_0a604000`, purpose unknown, no references in disassembled firmware; `CfgTable` is **not** here (see §1.2) | `[static]` (`boot_cfg`, §3.4) |
| BAR4 | 256 B, I/O | Required by legacy Option ROM | `[static]` (`No PCI I/O address is assigned to this controller (no boot support)`, exprom `0x1ace`) |
| ExpROM | 512 KiB | Expansion ROM window | `[verified]` |

`hpsa` selects the first memory BAR (`hpsa_pci_find_memory_BAR`, `hpsa.c:7572`) and maps only `0x250` bytes (`hpsa.c:7909`). It does not use BAR4.

### 1.1. BAR0 Registers

| Offset | `hpsa.h` Name | Line | Function | MIPS Side |
|---|---|---|---|---|
| `0x20` | `SA5_DOORBELL` | 370 | Inbound doorbell (bits in §1.3) | `0xbf813034` pending `[inferred]` |
| `0x30` | `SA5_INTR_STATUS` | 376 | Interrupt status: bit `0x08` simple, `0x04` performant | Hardware-managed; firmware does not write `[inferred]` |
| `0x34` | `SA5_REPLY_INTR_MASK_OFFSET` | 374 | Interrupt mask: `0x08` simple off, `0x05` performant off | Hardware-managed `[inferred]` |
| `0x40` | `SA5_REQUEST_PORT_OFFSET` | 371 | Inbound post queue (32-bit command address) | GSM queue #9, op 1 `[inferred]` (§5.1) |
| `0x44` | `SA5_REPLY_PORT_OFFSET` | 375 | Outbound post queue (simple mode only) | GSM queue #9, op 2 `[inferred]` (§6.1) |
| `0x9C` | `SA5_OUTDB_STATUS` | 398 | Outbound doorbell, bit `0x01` in performant | Asserted by hardware on MSI window write `[inferred]` (§6.3) |
| `0xA0` | `SA5_OUTDB_CLEAR` | 396 | Outbound doorbell clear (write `0x01`) | Hardware-managed |
| `0xAC` | none | — | Outbound doorbell mask | `0xbf81335c` `[unverified]` (§6.3) |
| `0xB0` | `SA5_SCRATCHPAD_OFFSET` | 377 | Ready `0xffff0000`; lockup code on fault | `0xbf813360` `[inferred]` |
| `0xB4` | `SA5_CTCFG_OFFSET` | 379 | Low 16 bits: PCI config-space offset of BAR holding `CfgTable` | `0xbf813364` `[inferred]` |
| `0xB8` | `SA5_CTMEM_OFFSET` | 380 | Byte offset of `CfgTable` within that BAR | `0xbf813368` `[inferred]` |
| `0xC0`/`0xC4` | `SA5_REQUEST_PORT64_LO/HI_OFFSET` | 372–373 | 64-bit request port | Same queue #9, high word `[unverified]` |
| `0x1A0`, `0x1B8`, `0x1BC` | `IOACCEL_MODE1_*` | 585–587 | ioaccel1 only | P212 support not confirmed |

Evidence for the register pairings:

- **`0xB0` ↔ `0xbf813360`:** ILA writes `0x009f0000 | stage` or `0x00c00000 | stage` on fatal error (`fw 0x001138`, `0x001150`), IOP writes lockup codes (`fw 0x1455c8`, `iop 0x80877b64`), and AAP1 writes ready `0xffff0000` (`aap1 0x9c61a8e0`). The host polls `0xB0` for `0xffff0000` (`hpsa.c:7589`) and reads lockup codes from it (`hpsa.c:8267`).
- **`0xB8` ↔ `0xbf813368`:** `hciss_init` (`fw 0x1453fc`) waits for a non-zero value (`fw 0x145470`), adds it to the GSM base, and constructs `CfgTable` there.
- **`0xB4` ↔ `0xbf813364`:** AAP1 writes a single byte (config-space BAR offset, `aap1 0x9c61b568..0x9c61b570`) immediately before writing the `CfgTable` offset.
- The `0x32b0` delta between `0xB0..0xB8` and `0xbf813360..0xbf813368` does **not** generalize to `0x20`/`0x30`/`0x34`/`0x40`: no firmware image accesses `0xbf8132d0..0xbf8132f0`, and the doorbell lives at `0xbf813034`.

### 1.2. Where `CfgTable` Resides

`hpsa` does not hardcode BAR2. `hpsa_find_cfg_addrs` (`hpsa.c:7614`) reads `0xB4`, converts it to a BAR index (`find_PCI_BAR_index`, `hpsa.c:7447`), and reads the offset from `0xB8`.

`[static]` **`CfgTable` resides in BAR0.** AAP1 defaults the field to `0x24` (`aap1 0x9c61b288`), then overrides it with `boot_cfg + 0x85` (`aap1 0x9c61b678`). At `fw 0x280085` the byte is **`0x10`** (PCI config-space offset of BAR0; bytes from `fw 0x280080`: `08 00 00 06 00 10`).

Independent confirmations:

- `0xbf813368 = cfg_table_addr - 0xbc400000` (offset from start of GSM) `[static]` (`aap1 0x9c61b57c..0x9c61b588`). BAR0 maps the start of GSM, whereas BAR2 maps elsewhere (§3.4).
- `hpsa`'s `find_PCI_BAR_index` resolves 64-bit BAR0 only for `0xB4 = 0x10` (`0x18` would map to empty BAR1, `0x24` to empty BAR3).

Firmware accesses `CfgTable` via GSM: IOP uses `0xbfc00000 + offset` `[static]` (`fw 0x1453fc`).

### 1.3. Inbound Doorbell Bits

AAP1 handles doorbell interrupts at `aap1 0x9c61a944`. Some bits are handled locally; others are forwarded to IOP via GSM queue #3.

| Bit | Name (`hpsa_cmd.h`) | Handler | Behavior |
|---|---|---|---|
| `0x01` | `CFGTBL_ChangeReq` (146) | AAP1, then IOP | AAP1 switches transport mode (`aap1 0x9c61a1f8`, §5.3), sends msg 5; IOP re-reads `driver_support` and `TransportActive` (`iop 0x80818160`) |
| `0x02` | none | IOP | Cleared with no action |
| `0x04` | `DOORBELL_CTLR_RESET` (148) | AAP1 | Chip reset: toggles bit 31 of `0xbf800000`, then infinite loop (`aap1 0x9c61a9ac..0x9c61a9f8`) |
| `0x08` | none | IOP | "kill controller via IBDB", only if `misc_fw_support & 0x04` (off by default) |
| `0x10` | none | IOP | Calls `iop 0x8081d0c8(3)`; purpose `[unverified]` |
| `0x20` | `DOORBELL_CTLR_RESET2` (149) | AAP1 | Writes to two TWI devices, then sends IPC message 7 (`aap1 0x9c61a9fc..0x9c61ac50`) |
| `0x40`, `0x80` | `DOORBELL_CLEAR_EVENTS` (150), `DOORBELL_GENERATE_CHKPT` (151) | AAP1 | Unsupported: any bit > 5 triggers fatal error `0x00040007` (`aap1 0x9c61ac80..0x9c61accc`) |

IOP also has a branch for `0x20` (`Host requesting controller reset via IBDB!!`, `iop 0x808180c0`), though AAP1 only forwards mask `0x1a` (`aap1 0x9c61ac68`).

Doorbell registers:

- `0xbf813034` — pending status, write-1-to-clear `[inferred]`. Bit `0x01` is cleared only after IOP replies (`aap1 0x9c61a564..0x9c61a578`), ensuring the host sees the bit clear only once the mode switch has completed.
- `0xbf813030` — doorbell interrupt enable `[inferred]`: `0xffffffff` at startup and after IOP reply, `0` while waiting (`aap1 0x9c61b108`, `0x9c61a5cc`, `0x9c61ad10`).

### 1.4. `hpsa` `access_method` for P212

- PCI ID `103c:323a`, subsystem `103c:3241` (`hpsa.c:94`).
- `board_id 0x3241103C` → `SA5_access` (`hpsa.c:181`), simple mode during probe.
- `hpsa_enter_performant_mode` (`hpsa.c:9176`) switches to `SA5_performant_access` (`hpsa.h:652`). The no-readback variant is only used with ioaccel (`hpsa.c:9226–9227`).
- Live card reports `transport_mode=performant` `[verified]`.

## 2. `CfgTable` Initial Firmware Values

Populated in two stages: first AAP1 (`aap1 0x9c61b47c..0x9c61b524`), then IOP (`iop 0x80818208`, ZMR `fw 0x0e6aa4`). Layout matches `struct CfgTable` (`hpsa_cmd.h:651`) field-for-field `[static]`.

| Offset | Field | FFR | ZMR | Writer |
|---|---|---|---|---|
| `0x00` | `Signature` | `CISS` | — | AAP1 |
| `0x04` | `SpecValence` | `3` | — | AAP1 |
| `0x08` | `TransportSupport` | `0x78000006`, then `\|= 0x02000000` and `\|= 0x01` | `\|= 0x02000000` | AAP1, IOP |
| `0x0c` | `TransportActive` | `2`, then `3` when ready | — | AAP1 |
| `0x18` / `0x1c` | `CoalIntDelay` / `CoalIntCount` | `0` / `1` | same | IOP |
| `0x20` | `CmdsOutMax` | Command buffer count, capped at `0x400` | `0x20` | AAP1 |
| `0x24` | `BusTypes` | `0x00200000` | — | AAP1 |
| `0x40` | `driver_support` | `\|= 0x20` | same | IOP |
| `0x44` | `MaxScatterGatherElements` | `0x220` | — | AAP1 |
| `0x48` / `0x4c` / `0x50` | `MaxLogicalUnits` / `MaxPhysicalDevices` / `MaxPhysicalDrivesPerLogicalUnit` | `0x40` / `0xff` / `0x80` | `2` / `0xc` / `8` | IOP |
| `0x54` | `MaxPerformantModeCommands` | Same as `0x20` | `0x20` | AAP1 |
| `0x58` | `MaxBlockFetch` | `0x44` | — | AAP1 |
| `0x5c` | `PowerConservationSupport` | `8` | same | IOP |
| `0x64` | `TMFSupportFlags` | `0x000303df` | same | IOP |
| `0x70` / `0x74` | reserved in `hpsa` | `0x003f0000` / `0` | same | IOP |
| `0x78` | `misc_fw_support` | `0x13` = `RESET2 \| RESET \| 0x01` | same | IOP |
| `0x9c` | `max_cached_write_size` | `0x800` | same | IOP |

The `0x400` cap aligns with live `can_queue=1013` `[verified]`.

`TransportSupport = 0x78000006` advertises simple, performant, short tags (`0x20000000`), directed MSI-X (`1 << 30`), plus bits 27–28 (unnamed in `hpsa`).

`misc_fw_support = 0x13` causes `hpsa` to use doorbell `0x20` during kdump reset.

## 3. MIPS-Side PCIe Endpoint

### 3.1. Controller Core

`[inferred]` The PCIe core is Synopsys DesignWare (DBI config-space mirror, BAR size masks at `+0x1000`, port logic at `+0x700`, LTSSM `L0 = 0x11`).

| Address | Function | Reference |
|---|---|---|
| `0xbf818000` | Config-space mirror (DBI): `device << 16 \| vendor` | `fw 0x0075ac` |
| `0xbf818008` | Class / Revision | ILA |
| `0xbf818010..24` | BAR0–5 attributes | ILA |
| `0xbf81802c` | `SSID << 16 \| SSVID` | `fw 0x0075c4` |
| `0xbf818030` | ExpROM BAR | ILA |
| `0xbf818040` | PM capability; clears D1 bit `0x02000000` | `fw 0x0076e4` |
| `0xbf81807c` | LnkCap; clears ASPM bits `0xC00` | `fw 0x0076cc` |
| `0xbf818080` | LnkCtl/LnkSta: speed `[19:16]`, width `[25:20]` | `fw 0x14513c` |
| `0xbf81870c` | Low byte = 1 | `fw 0x007658` |
| `0xbf818728` | `[5:0]` LTSSM state (`L0 = 0x11`) | `fw 0x0024b8` |
| `0xbf81872c` | Bit 4 = link up | `fw 0x002694` |
| `0xbf819010..24` | BAR0–5 size masks | ILA |
| `0xbf819030` | ExpROM size mask | ILA |

Capability chain assembly is at `fw 0x0075d4..0x00764c`. Clearing D1 and ASPM matches live `lspci` (`D1-`, `ASPM not supported`) `[verified]`.

### 3.2. PCIe Wrapper `0xbf813000`

| Address | Function | Tag |
|---|---|---|
| `0xbf813000` | Control: bit 0 cleared/set around reset, bit 1 inverted; bit 18 set at end of startup (`aap1 0x9c61b61c`) | Accesses `[static]`, bit meanings `[inferred]` |
| `0xbf813018` | From PCIe table, `0x119` | Value `[static]`, meaning `[unverified]` |
| `0xbf813030` / `0xbf813034` | Inbound doorbell: enable / pending & W1C | `[inferred]` (§1.3) |
| `0xbf813040` / `0xbf813044` | Events: mask / status, W1C (`aap1 0x9c61ad38`) | `[static]` |
| `0xbf813048` / `0xbf81304c` | Error group 1: mask / status, clear with `0xffffffff` | Mask `[inferred]`, status `[static]` |
| `0xbf813070` / `0xbf813074` | Error group 2: mask (`0xfff`) / status | Mask `[inferred]`, status `[static]` |
| `0xbf813078` / `0xbf81307c` | Error group 3: mask (`0xff7`) / status | Mask `[inferred]`, status `[static]` |
| `0xbf813170` / `0xbf813174` | AXI MSI trigger window address, lo / hi: `0x1c0_00000000` (`fw 0x007670`, `aap1 0x9c619080..0x9c619090`) | Values `[static]`, role `[inferred]` (§6.2) |
| `0xbf8132a0` | `0x20000` at end of startup (`aap1 0x9c61b62c`) | Value `[static]`, meaning `[unverified]` |
| `0xbf813300..0xbf81331c` | Four I2O queue AXI addresses, lo / hi pairs | Values `[static]`, role `[inferred]` (§5.1) |
| `0xbf813334` | Host ingress enable: clear bit 2, set bit 0 (`aap1 0x9c61b5e8..0x9c61b60c`) | Accesses `[static]`, role `[inferred]` |
| `0xbf81335c` | Outbound doorbell mask | `[unverified]` (§6.3) |
| `0xbf813360`, `0xbf813364`, `0xbf813368` | Scratchpad, `CfgTable` BAR, `CfgTable` offset | `[inferred]` (§1.1) |
| `0xbf8133c0` / `0xbf8133c4` | Interrupt coalescing: `CoalIntDelay` / `0xffffffff` (both `0` if delay == 0, `aap1 0x9c61a398..0x9c61a3d4`) | `[static]`, second reg meaning `[unverified]` |

Event bits in `0xbf813044` handled by `aap1 0x9c61ad38`:

| Bit | Action |
|---|---|
| 0, 1 | Link re-initialization (`aap1 0x9c61a728`, `0x9c61a774`; ILA `fw 0x001b3c`) |
| 3 | Power-state change: reads `0xbf818044`, sends IOP msg 1 |
| 18 | Sets bit 2 of `0xbf813000` |
| 24, 26 | Error groups 1 and 3 (`aap1 0x9c61af40`) |

### 3.3. Address Translation Windows (ATU)

Programmed by `pcie_init` (`fw 0x0071f4`). For `n = 0..3` (offsets from `0xbf810000`):

| Register | Function | Default Value |
|---|---|---|
| `0x3100+4n` / `0x3110+4n` | Outbound: AXI address, lo / hi | `0x100_n0000000` |
| `0x3120+4n` / `0x3130+4n` | Outbound: PCI address, lo / hi | `0x0_n0000000` |
| `0x3140+4n` / `0x3150+4n` | Outbound: mask + bit 0 enable, lo / hi | `0x0ffff001` (256 MiB) |
| `0x3160+4n` | Outbound: attributes | `2` |
| `0x3200+4n` / `0x3210+4n` | Inbound: mask + flags, lo / hi | See below |
| `0x3250+4n` / `0x3260+4n` | Inbound: AXI address, lo / hi | See below |
| `0x3270`, `0x3274`, `0x3278` | ExpROM: mask, address lo, hi | `0x0007fffd`, `0x18_40180000` |

Source vs. target assignment for outbound windows is `[inferred]` from `hi = 0x100`.

Default inbound windows:

| Window | AXI Address | Mask |
|---|---|---|
| 0 | `0x10_00400000` (GSM) | `0x003fff03` |
| 1 | `0x0_00000000` | `0x03ffff03` |
| 2 | `0x0_00000000` | `0x00000001` |
| 3 | `0x10_00400000` (GSM) | `0x000fff01` |

ILA's emergency path (`fw 0x001054..0x001158`) does not read flash tables: it configures `103c:323a`, subsystem `103c:3241`, class `0x010400`, BAR0 → GSM, and outbound window 1 (`AXI 0x100_00000000 → PCI 0`, mask `0x7_fffff001` = 32 GiB), writes the stage code to scratchpad, and halts.

### 3.4. PCI IDs and BAR Sizing Sources

- Built-in fallback table (`fw 0x007000`): `11f8:8010`, class `0x01040001`; BAR masks `0x3fffff`, `0`, `0x3ffffff`, `0`, `0xff`, `0xfffff`; attributes `4, 0, 4, 0, 1, 0`.
- `fw 0x007728` overrides these from `boot_cfg` (big-endian values).
- `boot_cfg` signature `a5 5a 96 69` at offset `+1` is checked at `fw 0x00d09c` (lives at `fw 0x280000`).

P212 `boot_cfg` PCIe table (`hexdump -C -s 0x281060 -n 224 firmware.bin`, matches live card `[verified]`):

| Item | Value | AXI Target |
|---|---|---|
| IDs | `103c:323a`, subsystem `103c:3241` | — |
| BAR0 | Mask `0x001fffff` (2 MiB) | `0x10_00400000` (GSM start) |
| BAR2 | Mask `0x00000fff` (4 KiB) | `0x0_0a604000` |
| BAR4 | `0x00000001` (256 B I/O) | — |
| ExpROM | Mask `0x0007ffff` (512 KiB) | `0x18_40340000` (flash `0x340000`) |

Layout parsed by ILA (`fw 0x007728`) and AAP1 (`aap1 0x9c618524`) `[static]`:

| `boot_cfg` Offset | `fw` Offset | Field |
|---|---|---|
| `0x84` | `fw 0x280084` | Default MSI-X vector (§6.2): `0x00` `[static]` |
| `0x85` | `fw 0x280085` | PCI config-space offset of `CfgTable` BAR: `0x10` (BAR0) `[static]` |
| `0x1060..0x1066` | `fw 0x281060` | Device ID, Vendor ID, SSID, SSVID |
| `0x1068..0x1084` | `fw 0x281068` | Outbound windows 0–3: AXI address (hi / lo pairs) |
| `0x1088..0x10a4` | `fw 0x281088` | Outbound windows 0–3: PCI address (hi / lo pairs) |
| `0x10a8..0x10c4` | `fw 0x2810a8` | Outbound windows 0–3: mask (hi / lo pairs) |
| `0x10c8..0x10d4` | `fw 0x2810c8` | Outbound windows 0–3: attributes |
| `0x10d8`, `0x10d9` | `fw 0x2810d8` | Flags, capability bitmap |
| `0x10da` | `fw 0x2810da` | Class / Revision |
| `0x10e3`, `0x10e4`, `0x10e8` | `fw 0x2810e3` | ExpROM: addr hi (1 B), addr lo (4 B), mask (4 B) |
| `0x10ef`, `0x10fb`, `0x1107`, `0x1113` | `fw 0x2810ef` | Inbound windows 0–3: addr hi (1 B), addr lo (4 B), mask (4 B) |
| `0x1120..0x1134` | `fw 0x281120` | BAR0–5 size masks |
| `0x1138` | `fw 0x281138` | ExpROM size mask |

Immediately following at `fw 0x281600` is the `initstring` register override table (PCIe SerDes = key 7, SAS = key 6; see [`pm8011-sas-phy.md`](pm8011-sas-phy.md) §5.12).

When booting from bank 2, AAP1 adds `0x400000` to the ExpROM AXI address (`aap1 0x9c618d38`).

SSID and SSVID are subsequently overridden from SEEPROM (`fw 0x002db0`). SSID outside `0x3240..0x324e` is clamped to `0x324f` (`fw 0x007a8c..0x007a9c`), and `0x40a0`/`0x0e11` maps to device ID `0x3232`.

### 3.5. Link Bring-Up and Reset

1. `fw 0x0025c8`: clear bits 20 and 21 of `0xbf800000`, configure SerDes `0xbf814100 + n*0x100` (unused lanes get bit 31 set), release bit 20 then bit 21, wait for link.
2. `fw 0x0024b8`: up to 4 passes requiring non-zero negotiated width and LTSSM `0x11`.
3. `fw 0x001a88`: reset via bit 21 of `0xbf800000` and reprogram tables.

### 3.6. Live Endpoint Capabilities

| Observation | Implication for Custom Firmware & Driver |
|---|---|
| MaxPayload 256, MaxReadReq 512 | Split writes at 256 B, reads at 512 B |
| 5 GT/s, x4 of x8 | Negotiated down by host slot or board routing |
| `FLReset-`, `NoSoftRst+`, `reset_method=bus` | No FLR; D3hot→D0 preserves state; kernel uses bus reset |
| `RlxdOrd-`, `NoSnoop+` | Data writes and CQE writes remain ordered on a single stream |
| MSI: 1 vector; MSI-X: 16 vectors | MSI-X table is 16 × 16 B = `0x100` B |
| `dma_mask_bits=64`, `consistent_dma_mask_bits=32` | `hpsa` software choice, not hardware limit |

`hpsa` uses a 64-bit streaming DMA mask (`hpsa.c:8739`) and a 32-bit coherent mask only because the CISS inbound post port (`BAR0+0x40`) takes a 32-bit command address (`hpsa.c:7088`, `7113`). Scatter-gather data pointers are 64-bit.

## 4. DMA

### 4.1. Direct CPU → Host Memory Window

| Function | `fw` | Behavior |
|---|---|---|
| Set window | `0x14f184` | 64 MiB window: writes PCI hi and 64 MiB-aligned PCI lo, then reads back |
| Copy to host | `0x14f26c` | Copies through the window |
| Pointer | `0x14f368` | Accepts length up to `0x04000000`, else returns 0 |

Each core owns a dedicated outbound ATU window from §3.3 (offsets and base stored in `.sdata`):

| Core | Window | PCI lo / hi | CPU Window Base | Reference |
|---|---|---|---|---|
| AAP1 | 0 | `0xbf813120` / `0xbf813130` | `0xac000000` | `aap1 0x9c622190..98` (`0x130`, `0x120`, `0xac000000`); code `0x9c609420..ac`, `0x9c619804..28` `[static]` |
| AAP2 | 2 | `0xbf813128` / `0xbf813138` | `0xb0000000` | `aap2 0x9c873274..7c` (`0x138`, `0x128`, `0xb0000000`); code `0x9c850f24`, `0x9c851120` `[static]` |
| IOP | 1 | `0xbf813124` / `0xbf813134` | `[unverified]` | `gp-0x7f24`, `gp-0x7f20`; window #1 by elimination `[unverified]` |

Window size is 64 MiB on all cores (low 26 bits are the in-window offset, `aap1 0x9c609430`). Access sequence `[static]`: write PCI hi and lo, read back register, then access `window_base + (host_addr & 0x03ffffff)`.

### 4.2. BDMA — Scatter/Gather DMA Engine (`0xbf810000`)

| Register | Function |
|---|---|
| `0x00` | Control: `1`, `0`, `0x80` before setup; `0`, then `bits[6:5] = 2` after setup (`fw 0x15bca8`, `aap1 0x9c614db0..0x9c614ef4`) |
| `0x04` | Config; bits 27, 29, 31 enable interrupt groups |
| `0x10` | Bit 31 (`BDMA_BUSY`) — engine busy; polled before reset after stopping groups (`aap1 0x9c60caac`) |
| `0x20`/`0x24` | BST table base, pool 1 (host); `0` in AAP1 |
| `0x28`/`0x2c` | BST table base, pool 0 (DDR): `addr & 0x3fffffff` |
| `0x30`/`0x34` | BST table base, pool 2 (GSM): `addr & 0x007fffff` |
| `0x38` | `0x00010004`; bit 2 cleared after configuring groups and FIFOs (`aap1 0x9c614e98`) |
| `0x3c` | SG/BST cache command (see below) |
| `0x70` | Global interrupt enable, bits 28–31 |
| `0x84`, `0x90`, `0x9c`, `0xa8` | Interrupt masks (`fw 0x15c090`, `aap1 0x9c615bf4`) |
| `0x88`, `0x94`, `0xa0`, `0xac` | Interrupt statuses (ISR `fw 0x15bf28`, `aap1 0x9c6159dc`); bit 31 set in `0xac` at init (`aap1 0x9c616834`), meaning `[unverified]` |
| `0x100+g*0x10` | 7 arbitration groups: `+0` FIFO mask, `+4` FIFOs with config bit 23 set, `+8` bit 31 enable and weight `[29:28]` (AAP1 writes `0x80000000`, weight 0, `aap1 0x9c613f24`) |
| `0x200+hw*4` | Input FIFOs: **`hw` is the hardware FIFO index `0..30`**, not the software table index; word masked with `0xb0000000`; FIFO 31 (`0xbf81027c`) is untouched |

**Initializer:** Only core 2 (AAP1) builds the FIFO table (`aap1 0x9c614910`); other cores read it from shared memory.

#### Quiesce and Initialization Sequence

AAP1 sequence `[static]` (engine held with `0x80` in `0x00` until the final steps):

| Step | Action | `aap1.mem` VMA |
|---|---|---|
| 1 | Stop all 7 groups: clear bit 31 in `0x108+g*0x10`, zero mask `0x100+g*0x10` | `0x9c60ca5c..0x9c60ca94` |
| 2 | Poll `BDMA_BUSY == 0` in `0x10` | `0x9c60caac` |
| 3 | `0x00` ← `1`, `0`, `0x80` | `0x9c614db0` |
| 4 | Interrupts, BST bases, `0x38` ← `0x00010004` | `0x9c614db0..0x9c614e98` |
| 5 | `0x108+g*0x10` ← `0x80000000` | `0x9c613f24` |
| 6 | Program input FIFOs `0..30` by **hardware FIFO number** | `0x9c614070`, `0x9c6140fc..0x9c614120` |
| 7 | Program group masks `0x100+g*0x10` and `0x104+g*0x10` | `0x9c613f84` |
| 8 | Clear bit 2 in `0x38` | `0x9c614e98` |
| 9 | Set bit 31 in `0xac` | `0x9c616834` |
| 10 | `0x00` ← `0` | `0x9c614eb4` |
| 11 | Set `bits[6:5] = 2` in `0x00` | `0x9c614ee4` |

Polling `BDMA_BUSY` without first stopping the arbitration groups can hang if groups keep feeding work `[inferred]`. Our HBA firmware mirrors this exact sequence in [`firmware/crates/pm8011-hba/src/hw/bdma.rs`](../../firmware/crates/pm8011-hba/src/hw/bdma.rs). An early hardware test on P212 completed initialization cleanly but failed to dequeue descriptors until FIFOs were indexed by hardware FIFO number (`hw`) rather than software table index `[verified]`.

#### Register `0x3c`: SG List BST Reference

BDMA references scatter-gather lists indirectly via an 8-byte entry index in the BST table (`bdma_bst_idx_get`). Live entries hold the SGL address; free entries form a freelist. Allocation: `iop 0x98a27e50`; free: `iop 0x98a36878`; register write: `iop 0x98a27f10..0x98a27f64`. Firmware writes `ref | 0x01000000` and polls until bit 24 clears `[static]`.

| Bits | Field |
|---|---|
| `[20:0]` | BST entry index (8-byte stride) |
| `[22:21]` | Pool index (where the BST table lives): `0` = DDR, `1` = host RAM, `2` = GSM |
| `[24:23]` | Software reference address space (where the SGL lives): `0` = DDR, `1` = host, `2` = GSM |
| `24` | In register `0x3c` itself: start command on write, busy flag on read |

Note that bit 24 is always set when writing `0x3c` (so the hardware register flush does not distinguish type 0 from type 2; the full reference including type travels inside the BDMA descriptor / IOST) `[inferred]`. Keeping the SGL in DDR with pool 0 and type 0 matches the stock SAS path and makes `ref == index`. Writing `0x3c` on every BST update appears to invalidate BDMA's internal BST cache `[inferred]`.

A command using bit `0x02000000` appears only in ZMR (`fw 0x14d828`); meaning `[unverified]`.

#### BDMA Descriptor (32 B in GSM)

Built by `aap1 0x9c615d28`; direct example at `aap1 0x9c609d04..0x9c609d3c`:

| Word | Bits | Field | Tag |
|---|---|---|---|
| `+0x00` / `+0x04` | | Source address lo / hi, or SG list reference | `[static]` |
| `+0x08` / `+0x0c` | | Destination address lo / hi, or SG list reference | `[static]` |
| `+0x10` | `[19:0]` | Transfer length in bytes; `0` = 1 MiB | `[static]`; `0` = 1 MiB `[inferred]` (`aap1 0x9c6160a8..0x9c616138`) |
| | `[21:20]`, `[23:22]` | `D Endian`, `S Endian` (`t1`, `t0` of `aap1 0x9c615d28`; always `0` in traced calls) | Names/values `[static]`, non-zero encodings `[unverified]` |
| | `24` | `SOURCE_SG`: source is an SGL | `[static]` |
| | `27` | `PCIE_PTHRU`: `1` for data transfers, `0` for MSI trigger writes | Name/values `[static]`, exact HW effect `[unverified]` |
| | `28` | `DEST_SG`: destination is an SGL | `[static]` |
| | `31` | `INVALID` | Name `[static]` |
| `+0x14` | `[12:0]`, `[19:16]`, `[21:20]`, `[25:24]`, `[29:28]` | `Sec_Offset`, `OP[3:0]`, `Strip_Size`, `Sec_Size`, `Ins_Strip` (DIF parameters; `0` when unused) | Names `[static]`, DIF role `[inferred]` |
| `+0x18` | | `MF App Tag` (`0`) | `[static]` |
| `+0x1c` | | Opaque software context pointer, returned unchanged (printed as `Reservered [7]`) | `[static]` |

Field names come from the descriptor debug printer at `iop 0x8087b038`.

Address encoding: DDR uses `addr & 0x3fffffff` (`hi = 0`), GSM uses `addr & 0x007fffff` (`hi = 0`), and host memory uses the full 64-bit PCIe address. For SGLs, `lo` is the byte offset inside the list and `hi` is the BST reference `[static]`.

**Bit 27 (`PCIE_PTHRU`) is not a host-memory flag:** AAP2 sets it even on DDR ↔ GSM transfers (`aap2 0x9c844764..0x9c84476c`). Custom firmware should set `1` for data transfers and `0` for MSI trigger writes.

**Transfers > 1 MiB:** A single descriptor transfers at most 1 MiB (`length = 0`). Software splits larger transfers, incrementing `lo` by `0x00100000` with carry into `hi` (`aap1 0x9c6160a0..0x9c6161a4`, `aap2 0x9c8446f8`) `[static]`.

**SGL entry format (16 B):** `addr_lo`, `addr_hi`, `len`, `flags` (bit 30 = last, bit 31 = chain). Full details in [`pm8011-sas-phy.md`](pm8011-sas-phy.md) §7.8.

#### Descriptor Ring Protocol

1. Pop a free descriptor from queue op 0 (`0xffffffff` = empty; else `addr = GSM + ([19:0] << 3)`).
2. Populate descriptor, write back D-cache line, push `(addr >> 3) & 0xfffff` to op 1.
3. Pop completion from op 2: bit 31 = `1` means success, `[19:0]` returns the descriptor index; if bit 31 = `0`, error code is in `[30:22]` (`aap1 0x9c608f68`).
4. Return descriptor to op 0.

#### Input FIFOs and Arbitration Groups

Software table word format: bit 31 = valid, `[29:28]` and bit 23 = flags, `[26:24]` = arbitration group, `[22:0]` = queue AXI offset `0x6a8000 + qid * 0x20` (`aap1 0x9c618278`).

**Table index ≠ hardware FIFO number `[static]`.** `hw_fifo_index(qid)` (`aap1 0x9c61a0a4..0x9c61a11c`, called from `0x9c614070`) maps GSM `qid` to hardware FIFO index `hw` (`0xbf810200 + hw*4` and bit position in group masks):

| GSM Queue `qid` | Hardware FIFO `hw` |
|---|---|
| `0x63..0x72` (disk write) | `qid - 0x63` (`0..15`) |
| `0x7b` (disk read → DDR) | `16` |
| `0x7c` (disk read → host) | `17` |
| `0x42..0x4e` (software BDMA queues) | `qid - 0x30` (`18..30`) |

FIFO `31` (`0xbf81027c`) is never written and belongs to no group.

**Masked register write `[static]`:** Only `(word & 0xb0000000) | (queue_offset & 0x007fffff)` is written to `0xbf810200 + hw*4` (`aap1 0x9c6140fc..0x9c614120`). Bits `[26:23]` are software metadata used solely to populate group masks `0x100+g*0x10` and `0x104+g*0x10`. For example, queue `0x42` writes `0x906a8840` (not `0x96ea8840`) to FIFO 18 (`0xbf810248`).

Complete table from `aap1 0x9c614a38..0x9c614c74`:

| Table Index | GSM Queue(s) | Hardware FIFO(s) | Word (excl. addr) | Group |
|---|---|---|---|---|
| 0 | none (`qid = -1`) | not written | `0xa6000000` | none (early return at `0x9c614018..40`) |
| 1, 7 | `0x42`, `0x48` | 18, 24 | `0x96800000` | 6 |
| 2, 3, 6, 10 | `0x43`, `0x44`, `0x47`, `0x4b` | 19, 20, 23, 27 | `0x92800000` | 2 |
| 4, 5 | `0x45`, `0x46` | 21, 22 | `0x90800000` | 0 |
| 8, 9 | `0x49`, `0x4a` | 25, 26 | `0xa0000000`, `0xa1000000` | 0, 1 |
| 11, 12, 13 | `0x4c`, `0x4d`, `0x4e` | 28, 29, 30 | `0xa3000000`, `0xa4000000`, `0xa5000000` | 3, 4, 5 |
| 14–21 | `0x63..0x6a` | 0–7 | `0x91800000` | 1 |
| 22–29 | `0x6b..0x72` | 8–15 | `0x93800000` | 3 |
| 30, 31 | `0x7b`, `0x7c` | 16, 17 | `0x94800000`, `0x95800000` | 4, 5 |

Resulting group masks (`0xbf810100 + g*0x10`):

| Group | Queues | FIFOs | Mask `+0` | Bit-23 Mask `+4` |
|---|---|---|---|---|
| 0 | `0x45`, `0x46`, `0x49` | 21, 22, 25 | `0x02600000` | `0x00600000` |
| 1 | `0x63..0x6a`, `0x4a` | 0–7, 26 | `0x040000ff` | `0x000000ff` |
| 2 | `0x43`, `0x44`, `0x47`, `0x4b` | 19, 20, 23, 27 | `0x08980000` | `0x08980000` |
| 3 | `0x6b..0x72`, `0x4c` | 8–15, 28 | `0x1000ff00` | `0x0000ff00` |
| 4 | `0x7b`, `0x4d` | 16, 29 | `0x20010000` | `0x00010000` |
| 5 | `0x7c`, `0x4e` | 17, 30 | `0x40020000` | `0x00020000` |
| 6 | `0x42`, `0x48` | 18, 24 | `0x01040000` | `0x01040000` |

AAP1 self-checks that all seven group masks are pairwise disjoint and their union is `0x7fffffff` (`aap1 0x9c6145b8`) `[static]`.

**Group ↔ transfer direction `[static]`:** Table at `aap1 0x9c61ed98` (7 entries × 3 bytes: `group, src, dst`; `0` = DDR, `1` = host, `2` = GSM; read at `aap1 0x9c616284..c8`, identical copy at `aap2 0x9c86e70c`):

| Group | Source → Destination | Software Queues | SAS Queues |
|---|---|---|---|
| 0 | DDR → host | `0x45`, `0x46`, `0x49` | — |
| 1 | DDR → GSM | `0x4a` | `0x63..0x6a`: disk write from DDR |
| 2 | host → DDR | `0x43`, `0x44`, `0x47`, `0x4b` | — |
| 3 | host → GSM | `0x4c` | `0x6b..0x72`: disk write from host RAM |
| 4 | GSM → DDR | `0x4d` | `0x7b`: disk read to DDR |
| 5 | GSM → host | `0x4e` | `0x7c`: disk read to host RAM |
| 6 | DDR → DDR | `0x42`, `0x48` | — |

Descriptors must be submitted to a queue whose arbitration group matches the `(source, destination)` address spaces. SAS queue descriptors are enqueued directly by the HSST sequencer ([`pm8011-sas-phy.md`](pm8011-sas-phy.md) §3.2).

### 4.3. GSM Hardware Ring Queues

CPU port address: `0xbfea8000 + ((qid << 2) + op) << 5` (read `fw 0x14e364`, write `fw 0x14e388`). Reading an empty queue returns `0xffffffff`.

Each queue has four sub-operations; three are used: `op 0` = free pool, `op 1` = forward/post, `op 2` = completion/return.

| Queue | `op 1` | `op 2` | Role |
|---|---|---|---|
| 1 | unused | IOP → AAP1 | Completed host commands (`op 0` = command buffer pool) |
| 2 | IOP → AAP1 | return | IPC messages: `2` = ready, `3` = heartbeat, `4` = lockup |
| 3 | AAP1 → IOP | return | IPC messages: `1` = power, `5` = config change, `6` = doorbell |
| 9 | host → AAP1 | AAP1 → host | `BAR0+0x40` and `BAR0+0x44` ports |
| `0x43` | AAP1 → BDMA | BDMA → IOP | Fetch command list from host RAM |
| `0x45` | AAP1 → BDMA | BDMA → AAP1 | Host writes and MSI trigger |
| `0x4b` | AAP1 → BDMA | BDMA → AAP1 | Host reads |
| `0x42`, `0x44`, `0x49` | | | `dx` completions (`fw 0x1491bc`) |
| `0x16`, `0x20` | | | `dx` async / sync request pools |

AXI bus masters address the same queues at `0x10_006a8000 + qid * 0x20 + op * 8` `[inferred]` (stride `qid * 0x20` from BDMA setup, `op * 8` from `0xbf813300..0xbf81331c`).

#### Multi-Word Atomic Accesses: `0xbca10000`

When a queue entry exceeds 4 bytes, firmware brackets accesses with writes to `0xbca10000` `[static]`:

| Location | Before | Accesses | After |
|---|---|---|---|
| AAP1 simple reply (`aap1 0x9c609550..84`) | `0x006a84c3` | 2 writes to `0xbfea84c0` | `0x606a84c2` |
| AAP1 command pop (`aap1 0x9c609a74..a4`) | `0x106a84a3` | 2 reads from `0xbfea84a0` | `0x406a84a2` |
| AAP2 write (`aap2 0x9c845310..60`) | `0x07000003 \| addr` | 16 word writes to same addr | `0x67000002 \| addr` |
| AAP2 read (`aap2 0x9c84528c..ec`) | `0x17000003 \| addr` | `cache 0x1d`, read words, `cache 0x11` | `0x47000002 \| addr` |

Bit layout deduced from these four sites `[inferred]`:

| Bits | Field |
|---|---|
| `[31:28]` | Operation: `0` = begin write, `6` = end write, `1` = begin read, `4` = end read |
| `[26:24]` | `(size / 8) - 1`: `0` = 8 B, `7` = 64 B |
| `[22:3]` | GSM byte offset |
| `[1:0]` | `3` = begin, `2` = end |

This makes multi-word pushes/pops atomic (preventing two 32-bit writes from creating two entries) `[inferred]`. Custom firmware should replicate these exact bracket writes for queue #9. IOP images never touch `0xbca10000`.

#### Ring Backing Store, Descriptors, and Pointers

In firmware terminology, GSM queues are ring buffers (`RB`) backed by a shared pool of `0x4000` 8-byte slots in GSM:

| CPU Address | Role | Reference | Tag |
|---|---|---|---|
| `0xbfe80000..0xbfe9ffff` | Ring storage: `0x4000` slots × 8 B (`0xbfe80000 + i * 8`) | `iop 0x8087b0fc..04`, `0x8087b244..4c` | `[static]` |
| `0xbfe9ff80..0xbfe9ffff` | Last 16 slots — "sink" for disabled queues | `aap1 0x9c6172e0..fc`, `iop 0x80882464` | `[static]` |
| `0xbfea0000 + (qid*4 + op)*8` | Per-op state; zeroed during init for op 0, 1, 2 | `fw 0x007d50`, `aap1 0x9c618484` | Write `[static]`, fields `[unverified]` |
| `0xbfea1000 + (qid*4 + op)*8` | Per-op pointers: `[13:0]` = `RD_PTR`, `[29:16]` = `WT_PTR` | `iop 0x808825c4`, print `0x80879e24` | `[static]` |
| `0xbfea2000 + qid*8` | **Ring descriptor** | `fw 0x007d20`, `aap1 0x9c618454`, `iop 0x808822bc` | `[static]` |
| `0xbfea8000 + ((qid<<2)+op)<<5` | Queue ports: read = pop, write = push | Above | `[static]` |

Ring descriptor format (32-bit word; names `RB Location` / `RB Depth` from `iop 0x8087b0b0..c8`) `[static]`:

| Bits | Field |
|---|---|
| `[13:0]` | Base slot index (8-byte units) |
| `[27:16]` | Depth in slots (`<= 0xfff`) |
| Other | `0` |

Disabled queues use descriptor `0x00103ff0` (base `0x3ff0`, depth `0x10`, pointing at the zeroed sink). IOP asserts `0x39001` if any word in the sink becomes non-zero, catching writes to disabled queues.

**Depth is shared across all ops of a queue `[inferred]`:** Each op has its own `RD_PTR`/`WT_PTR`, but all ops share one backing ring (`iop 0x808824dc..0x808825a8` computes in-flight BDMA descriptors as `(op1.RD_PTR - op2.WT_PTR) mod depth`).

#### Queue Depths Table in `boot_cfg`

128 `u16` big-endian depths live at `boot_cfg + 0x680 + 2*qid` (**`fw 0x280680..0x28077f`**), read by both ILA (`fw 0x007da8`) and AAP1 (`aap1 0x9c6184c4`) `[static]`.

Rules `[static]`:

- Base slot of `qid` = cumulative sum of depths of all queues `< qid` (`fw 0x007b3c`, `aap1 0x9c616b04`);
- Depth `0` → disabled (`0x00103ff0`);
- Depths `1..7` are forbidden (assert `0x0003900a`, `aap1 0x9c616d90`, `fw 0x007c78`);
- Total depth and each ring end must be `<= 0x3ff0`, non-overlapping (`aap1 0x9c6182dc`, `iop 0x808822ec`).

P212 depths (`hexdump -C -s 0x280680 -n 256 firmware.bin`, `[static]`; base computed by rule above `[inferred]`, all values hex):

| Queue(s) | Depth Each | First Base | Role |
|---|---|---|---|
| `0x00` | `0x20` | `0x0000` | |
| `0x01` | `0x400` | `0x0020` | IOP → AAP1 completed commands |
| `0x02`, `0x03`, `0x04` | `0x10` | `0x0420` | #2 and #3: AAP1 ↔ IOP IPC |
| `0x09` | **`0x400`** | `0x0450` | Host command/reply port (`BAR0+0x40`/`0x44`) |
| `0x0b`, `0x0c`, `0x0d` | `0x10` | `0x0850` | `cpu_msg` |
| `0x15` | `0x100` | `0x0880` | PS → IOP events |
| `0x16` | `0x600` | `0x0980` | `dx` async requests |
| `0x17` | `0x20` | `0x0f80` | |
| `0x18`, `0x19`, `0x1a` | `0x40` | `0x0fa0` | |
| `0x1b` | `0x140` | `0x1060` | |
| `0x1c`, `0x1d` | `0x400` | `0x11a0` | PS requests / completions |
| `0x1e` | `0x20` | `0x19a0` | |
| `0x1f` | `0x600` | `0x19c0` | |
| `0x20` | `0x20` | `0x1fc0` | `dx` sync requests |
| `0x42`, `0x43` | `0x40` | `0x1fe0` | BDMA (`0x43`: command fetch) |
| `0x44` | `0x200` | `0x2060` | BDMA |
| `0x45`, `0x46` | `0x20` | `0x2260` | BDMA (`0x45`: host writes & MSI) |
| `0x47` | `0x200` | `0x22a0` | BDMA |
| `0x48` | `0x20` | `0x24a0` | BDMA |
| `0x49` | `0x40` | `0x24c0` | BDMA |
| `0x4a..0x4e` | `0x20` | `0x2500` | BDMA (`0x4b`: host reads) |
| `0x50..0x57` | `0x20` | `0x25a0` | SAS TX |
| `0x58..0x5f` | `0x100` | `0x26a0` | SAS per-PHY |
| `0x60` | `0x10` | `0x2ea0` | SAS |
| `0x61` | `0x400` | `0x2eb0` | SAS IMQ events |
| `0x62` | `0x20` | `0x32b0` | SAS IMQ events |
| `0x63..0x7a` | `0x20` | `0x32d0` | SAS per-PHY BDMA |
| `0x7b..0x7f` | `0x100` | `0x35d0` | SAS shared BDMA & RX |
| All others | `0` | — | Disabled (including #5–#8) |

Consistency checks: sum of depths is `0x3ad0` (`< 0x3ff0`, leaving `0x520` free slots `0x3ad0..0x3fef`); queue #9 descriptor is `0x04000450` (slots `0xbfe82280..0xbfe8427f`) `[inferred]`; depth `0x400` matches `CmdsOutMax` (§2).

Free-pool (`op 0`) population `[static]`:
- `0x42..0x4e`: `depth` 32-byte BDMA descriptors seeded by AAP1 (`aap1 0x9c614184..0x9c6142e0`);
- `0x16`, `0x17`, `0x1c`, `0x1d`, `0x1f`, `0x20`: `depth` zero words seeded by IOP (`iop 0x8087bd68..b4`, `0x8087e1b4..0x8087e284`);
- `0x63..0x7d`: seeded by AAP2, not AAP1.

Note: this table is specific to P212 `boot_cfg`; other models (e.g., P410i) may differ.

#### Stock Initialization Split Across Boot Stages

**ILA** (`fw 0x007b00..0x007fd0`, called from `fw 0x0022dc` on core 2) computes all 128 bases, but writes descriptors and zeros `op` state **only for #6 and #9** (`fw 0x007c9c..f4`). On P212 queue #6 has depth 0, leaving only #9 active after ILA `[inferred]`. ILA does not touch `0xbff0xxxx` `[static]`. Earlier, ILA resets GSM (`fw 0x0028cc..0x002914`): clears bits 0..1 of `0xbf813040`, pulses bits `0x28` of `0xbf800000`, restores `0xbf813040`.

**AAP1** (`aap1 0x9c616cc8`) configures everything else `[static]`:

1. Reads `0xbc4fff80`. Unless it equals `0x5a1200ab` (ILA writes `0x5a0100ab`, `fw 0x002068..78`), AAP1 preserves queue #9's descriptor and state and only assigns its interrupt vectors (`aap1 0x9c616db4..d8`), avoiding loss of any command the host may already have posted `[inferred]`.
2. Calls `aap1 0x9c616a90` for all other queues (descriptor → vectors → zero op 0..2).
3. Zeros the sink, configures fixed interrupts, and enables error reporting.

**IOP** never writes descriptors; it re-runs the layout math for validation (`iop 0x808822ec`, `0x80882464`).

#### `0xbff00000` Control & Status Registers

| Address | Function | Reference | Tag |
|---|---|---|---|
| `0xbff00000` | Bit 0 = `!(0xbf800028 & 1)` (preserving other bits) | `aap1 0x9c617da8`, `0x9c617f14..28` | Value `[static]`, meaning `[unverified]` |
| `0xbff00010` | Error status, event `0x80`, mask `0x1f` | Table below | `[static]` |
| `0xbff00018` | Error status, event `0x40`, mask `0x1f` | Table below | `[static]` |
| `0xbff00020` / `0xbff00028` | Interrupt enable for `0x10` / `0x18` | `aap1 0x9c6178c8` | `[static]` |
| `0xbff00038`, `0xbff00040`, `0xbff00048` | 24-bit words: handler processes & clears `0x58`/`0x60`/`0x68` only when non-zero | `iop 0x80881ca4..0x80881d44` | Condition `[static]`, bits `[unverified]` |
| `0xbff00058`, `0xbff00060`, `0xbff00068` | Error statuses, events `0x100`, `0x200`, `0x400` | Table below | `[static]` |
| `0xbff00070`, `0xbff00078`, `0xbff00080` | Interrupt enable for `0x58`, `0x60`, `0x68` | `aap1 0x9c6178c8` | `[static]` |
| `0xbff00090` / `0xbff00098` | Status / enable, event `0x800`, mask `0x1f0000` | Same | `[static]` |
| `0xbff000a0` / `0xbff000a8` | Status / enable, event `0x1000`, mask `0xffffff` | Same | `[static]` |
| `0xbff000b0` | `0x88`: vector count limit (assert if `> 0x88`) | `aap1 0x9c6180f4`, `0x9c616df4..04` | Value `[static]`, meaning `[inferred]` |
| `0xbff00800 + vec*8` | Interrupt vector table (`vec = 8..0x87`) | `aap1 0x9c617cf4..2c` | `[static]` |
| `0xbff01000 + qid*8` | Ring state: bit `8*op` = `EMPTY`, bit `8*op+1` = full | `iop 0x80882134`, `0x80882164` | `EMPTY` `[static]`, full `[inferred]` |
| `0xbff01800 + qid*8` | Error status: bit `8*op` (`OVER`) | `iop 0x808821b8` | `[static]`; overflow `[inferred]` |
| `0xbff02000 + qid*8` | Interrupt enable for `0xbff01800`, same bits | `aap1 0x9c6178c8` | `[static]` |

Error statuses are W1C `[static]`. Handlers: `aap1 0x9c617650` (IRQ `0x1a`) and `iop 0x80881bd4`:

| Event | Status | Enable | Mask | Action |
|---|---|---|---|---|
| `0x40` | `0xbff00018` | `0xbff00028` | `0x1f` | Assert `0x39011` |
| `0x80` | `0xbff00010` | `0xbff00020` | `0x1f` | Log only (`0x390001`) |
| `0x100` | `0xbff00058` | `0xbff00070` | `0xffffff` | Assert `0x3900e` |
| `0x200` | `0xbff00060` | `0xbff00078` | `0xffffff` | Assert `0x3900f` |
| `0x400` | `0xbff00068` | `0xbff00080` | `0xffffff` | Assert `0x39010` |
| `0x800` | `0xbff00090` | `0xbff00098` | `0x1f0000` | None |
| `0x1000` | `0xbff000a0` | `0xbff000a8` | `0xffffff` | Assert `0x39013` |
| `8`, `0x10`, `0x20` (op 0, 1, 2) | `0xbff01800 + qid*8` | `0xbff02000 + qid*8` | Bits 0, 8, 16 | Assert `0x39002` |

Events `0x40` and `0x80` are likely GSM ECC double-bit (fatal) and single-bit (logged) errors `[unverified]`.

#### Queue Interrupt Vectors

Each entry at `0xbff00800 + vec*8` packs three 10-bit source IDs (one per core): `[9:0]`, `[19:10]`, `[29:20]`, where `source = qid + 1 + 0x80 * op` (`0` = none). Resulting IRQ number is `vec + 0x78`, starting at `vec = 8` per core `[static]` (`aap1 0x9c617334`, `0x9c617b3c`, `0x9c617b80`).

Core routing mask word: `0x8000 | (op2 << 8) | (op1 << 4) | op0` (bit 15 = valid, `iop 0x80882044`, `aap1 0x9c618230`), with nibble bits `1` = AAP1, `2` = AAP2, `4` = IOP `[inferred]`. Hardcoded table in `aap1 0x9c616b9c..0x9c616cb0` `[static]`:

| Word | Queue(s) |
|---|---|
| `0x8001` | `1` |
| `0x8004` | `0x20` |
| `0x8006` | `0x47`, `0x50..0x57` |
| `0x8010`, `0x8020`, `0x8040` | `0x0b`, `0x0c`, `0x0d` |
| `0x8060` | `0x61`, `0x62` |
| `0x8070` | `0x73..0x7a`, `0x7d` |
| `0x8141` | `3` |
| `0x8400` | `0x18..0x1a` |
| `0x8414` | `2` |
| `0x8440` | `0x1c` |
| `0x8444` | `0`, `0x1e` |
| `0x8460` | `0x16` |
| `0x8505` | `0x43`, `0x45` |
| `0x8507` | `0x4a`, `0x4c`, `0x4d`, `0x4e` |
| `0x8555` | `9` |
| `0x8567` | `0x1b` |
| `0x8606` | `0x15`, `0x17`, `0x1d`, `0x1f`, `0x42`, `0x44`, `0x49`, `0x4b` |

Several events bypass the vector table and route to fixed IRQ numbers `0x48..0x6f` (`aap1 0x9c616e1c..0x9c6172dc`) `[static]`: `#6 op 0` → `0x4a`, `#9 op 1` → `0x51`, `0x45 op 2` → `0x56`, `0x63..0x6a op 1` → `0x5e..0x65`, `0x73..0x7a op 1` → `0x66..0x6d`, `0x7b op 1` → `0x6e`, `0x7d op 1` → `0x6f`.

#### Cold-Start Initialization Procedure for Custom Firmware

Each step is taken from stock code `[static]`:

- **`ila-payload` mode** (booted by stock ILA): queue #9 is already configured, #6 is disabled. Skip GSM reset. Read #9's descriptor from `0xbfea2048` (expected `0x04000450` on P212) and preserve it; place custom rings outside its range (or reuse the stock depth table so bases match).
- **`ila-boot` mode** (standalone bootblock): perform all steps.

1. **GSM reset** (`ila-boot` only, while host ingress bit 0 of `0xbf813334` is clear): clear bits 0..1 of `0xbf813040`; clear bits `0x28` of `0xbf800000`, delay, set them back; restore `0xbf813040`. Code and stack must not reside in GSM during reset `[inferred]`.
2. **Choose depths:** `8..0xfff`, sum `<= 0x3ff0`, bases = running sum.
3. **Write all 128 descriptors:** `[0xbfea2000 + qid*8] = (depth << 16) | base` (unused: `0x00103ff0`).
4. **Zero op state:** `[0xbfea0000 + (qid*4 + op)*8] = 0` for `op = 0, 1, 2`.
5. **Zero the sink:** `0xbfe9ff80..0xbfe9ffff`.
6. **Errors:** W1C error statuses, enable if desired (stock sets IRQ `0x10..0x20` priorities to 5, `aap1 0x9c61695c`).
7. **Set `0xbff00000` bit 0** = `!(0xbf800028 & 1)`.
8. **Interrupts** (optional): program `0xbff00800 + vec*8`, then `0xbff000b0 = 0x88`. Not required when polling (`0xffffffff` or `EMPTY` in `0xbff01000`).
9. **Seed `op 0`** with free items (`<= depth`; for BDMA, `(desc_addr >> 3) & 0xfffff`).
10. **BDMA:** program `0xbf810200 + hw*4` with `0x6a8000 + qid*0x20` using hardware FIFO mapping from §4.2.
11. **Host port:** program queue #9 AXI addresses in `0xbf813300..0xbf81331c` (§5.1), then enable host ingress via `0xbf813334`.

Minimal queue set for performant mode command/reply: `#9`, `0x43` (or `0x4b`) for host reads, and `0x45` for host writes + MSI `[inferred]`.

### 4.4. `dx` — Software Transfer Layer

`../src/dx/dx_api.c`. Request fields: `+0x0c` op (`4` = fill, `5` = compare), `+0x14` flags (`0x4000` = sync), `+0x18..0x24` pattern, `+0x30/+0x34` addr lo/hi, `+0x40` len, `+0x44` status pointer. Self-test at `fw 0x149520`. Host ↔ local wrapper at `fw 0x1451b8` (direction in `a0 & 3`, flags `0xc000`) calls `fw 0x0b9bd0` → ILM `0x9fe353fc`.

### 4.5. DMAXOR (`0xbca00000`)

`0x180` length (20-bit), `0x188` source/pattern, `0x18c`/`0x190` dst hi/lo, `0x194` command/status (bit 1 busy, opcode `[31:24]`, `0x72` = fill). Used by ILA to scrub DDR (`fw 0x006d4c`, `0x007e00`). Not used for host transfers.

## 5. Host → Card: Command Reception

```text
host: writel(addr | flags, BAR0+0x40)
  → GSM queue #9 → AAP1 → descriptor in queue 0x43
  → BDMA fetches CommandList from host RAM to DDR → IOP → command decode
```

### 5.1. How `BAR0+0x40` Maps to Queue #9

At startup AAP1 programs four I2O queue AXI addresses into the PCIe wrapper (`aap1 0x9c61b58c..0x9c61b5e4`) `[static]`:

| Registers lo / hi | AXI Address | GSM Queue `[inferred]` | I2O Port `[inferred]` |
|---|---|---|---|
| `0xbf813300` / `04` | `0x10_006a8120` | #9, op 0 | Inbound free |
| `0xbf813308` / `0c` | `0x10_006a8128` | #9, op 1 | Inbound post (`BAR0+0x40` write) |
| `0xbf813310` / `14` | `0x10_006a8130` | #9, op 2 | Outbound post (`BAR0+0x44` read) |
| `0xbf813318` / `1c` | `0x10_006a8120` | #9, op 0 | Outbound free |

Confirmed by AAP1 itself: it reads command addresses from `0xbfea84a0` (#9, op 1) and writes simple-mode replies to `0xbfea84c0` (#9, op 2). Because these addresses lie beyond the 2 MiB BAR0 aperture, the host can only access them via the I2O ports.

### 5.2. How AAP1 Fetches a Command

Queue #9's ISR (`aap1 0x9c609dd8`) masks itself and wakes the `MSGU` thread (`aap1 0x9c609e3c`), running `aap1 0x9c609964`:

1. If active command count is at the configured limit (`+0x14`), stop until a command completes.
2. Read `0xbfea84a0` twice (low and high address words), bracketed by `0x106a84a3` and `0x406a84a2` writes to `0xbca10000` (8-byte read frame, §4.3).
3. If low word == `0xffffffff`, queue is empty: unmask IRQ and return.
4. Allocate a `0x580`-byte DDR command buffer from queue #1, op 0.
5. If high word == `0`, load `command_pool_addr_hi` from `CfgTable + 0x14`.
6. Compute command length:

| Mode | Fetch Length | Effective Address |
|---|---|---|
| Performant | `BlockFetch[(addr >> 1) & 7] * 16` | `addr & ~0x1f` |
| Simple | Read first command word, then `SGList * 16 + 0x34` | Unmodified |

7. Clamp length to `0x440` bytes; save original host address at `buf + 0x550` / `+0x554`.
8. Fill BDMA descriptor (`+0x10 = 0x08000000 | len`, `+0x1c = buf`) and push to queue `0x43`.

IOP receives `0x43` completions at `iop 0x98a25354`, frees the descriptor, and invokes `HAL_CO_CISS_NewCommand` (`iop 0x98a25978`).

### 5.3. Simple / Performant Mode Switch

Doorbell `0x01` invokes `aap1 0x9c61a1f8`:

| `TransportRequest` Bit | Effect |
|---|---|
| Bit 1 (simple) | `TransportActive = 3` |
| Bit 2 (performant) | `TransportActive = 5`; loads `RepQSize`, `RepQCount`, `RepQAddr[]` from `TransTable`; sets each queue's phase bit = `1` |
| Bit 29 | Short tags: omit high 32-bit reply word |
| Bit 30 | Directed MSI-X: select vector by reply queue index |

`RepQCtrAddrLow` bit 0 enables host-memory reply queue counters (`hpsa` writes `0`).

### 5.4. Doorbell Interrupt

Host writes to `BAR0+0x20` assert `0xbf813034` (§1.3).

## 6. Card → Host: Completion and Interrupt

IOP posts completed command buffers to `0xbfea80c0` (queue #1, op 2, `iop 0x98a35354`). AAP1 handles the IRQ at `aap1 0x9c609808`: if `CommandStatus` (`buf + 0x442`) is non-zero, it sets bit `0x02` in the tag and DMAs `ErrorInfo` to the host's `ErrDesc`, then calls `aap1 0x9c6094b4`.

### 6.1. Reply Posting

**Simple mode:** AAP1 reads a word from host RAM at the last accepted command address, then writes the tag (low word, high word) to `0xbfea84c0`, bracketed by `0x006a84c3` and `0x606a84c2` to `0xbca10000` (§4.3). Hardware raises the interrupt automatically when the reply queue is non-empty `[inferred]`.

**Performant mode:** Reply queue index is the command's first byte:

1. Write high tag word to `host_ptr + 4` (unless short tags enabled).
2. Write low tag word: `(tag & ~1) | phase`.
3. Advance pointer by 8; wrap to start and toggle `phase` on rollover.
4. Configure outbound doorbell mask `0xbf81335c` (§6.3).
5. Increment host reply queue counter if enabled.
6. Trigger interrupt.

Every step uses BDMA queue `0x45` synchronously, guaranteeing the interrupt never overtakes reply data inside the card.

### 6.2. MSI-X

- `[verified]` PCI capability `0xac`, 16 vectors, table at `BAR0+0x1c2000`, PBA at `BAR0+0x1c4000`, enabled on live card.
- `[static]` AAP1 triggers a vector via a single 4-byte BDMA write (`aap1 0x9c6097b4..0x9c6097dc`):

```text
address = [0xbca000b4] : ([0xbca000b8] + 4 * vector)
value   = 1
```

- `[static]` `0xbca000b4 = 0x1c0`, `0xbca000b8 = 0` (`aap1 0x9c6197dc`, `0x9c619800`; IOP identical at `iop 0x80882d58`) → AXI address `0x1c0_00000000 + 4 * vector`.
- `[static]` The same `0` and `0x1c0` are programmed into PCIe wrapper registers `0xbf813170` and `0xbf813174`.
- `[inferred]` This is the hardware MSI trigger aperture: the PCIe wrapper intercepts writes to this AXI range, looks up the address/data from the MSI-X table itself, and emits the PCIe MSI-X TLP.
- `[static]` Neither `aap1.mem` nor `firmware.stp` ever reads the MSI-X table, PBA, or `.msix_table_sdk` (`0x806e0000`), nor `.i2o_reg_shadow_sdk`, `.config_tbl_sdk`, or `.i2o_dma_sdk`.

Vector selection (`aap1 0x9c609660..0x9c6096e4`):

| Directed MSI-X | Vector |
|---|---|
| Disabled | Single vector for all queues: byte `boot_cfg + 0x84` (`0` on P212, `fw 0x280084`) |
| Enabled | `reply_queue_idx % table_size`, where `table_size` comes from `0xbf8180ac[26:16]` |

### 6.3. MSI and INTx

Before triggering, AAP1 checks which interrupt mode the host enabled (`aap1 0x9c6096e8..0x9c609738`):

| Host Mode | Check | `0xbf81335c` |
|---|---|---|
| MSI-X enabled | Bit 31 of `0xbf8180ac` | `0xffffffff` |
| MSI enabled | Bit 16 of `0xbf818050` | `0xffffffff` |
| Both disabled (INTx) | — | `0` |

The write to the MSI trigger window executes in all three cases.

- `[inferred]` When MSI/MSI-X are disabled, the same write asserts outbound doorbell `BAR0+0x9C` and hardware raises INTx (no separate doorbell register write exists in firmware).
- `[unverified]` `0xbf81335c` is likely the outbound doorbell mask (`BAR0+0xAC`), matching both semantics and the `0x32b0` offset delta seen on `0xB0`/`0xB4`/`0xB8`.

Note: `0xb81c6000` is **not** MSI-X; `fw 0x102404` scans it for `CPQ_LZH` — it is flash offset `0x1c6000` (`orca.tmp`).

### 6.4. Readiness and Lockup

1. AAP1 initializes `CfgTable`, writes `0xbf813364` / `0xbf813368`, and enables host ingress (`aap1 0x9c61b550`).
2. IOP waits for non-zero `0xbf813368`, populates its fields, and sends IPC msg 2 to AAP1 (`iop 0x80877998`).
3. AAP1 writes `0xffff0000` to scratchpad `0xbf813360` (`aap1 0x9c61a8e0`).

AAP1 increments `HeartBeat` upon receiving IPC msg 3 from IOP (`aap1 0x9c61a83c..5c`), proving both cores are alive. On lockup, IOP writes `(code << 16) | detail` to scratchpad, and AAP1 stops submitting commands (checking high halfword `== 0xffff` before each BDMA submission, `aap1 0x9c609cd4..dc`).

### 6.5. PCIe Error Handling

CPU IRQ 5 → `fw 0x15d48c` (registered at `fw 0x14fe48`) → decoder `fw 0x0e7a28`. Bit layout matches standard PCIe AER (correctable: receiver error, bad TLP/DLLP, replay; uncorrectable: completion timeout, unsupported request, etc.).

Block `0xbf811000` is the DDR controller (DMC), not PCIe.

## 7. Role of AAP1

AAP1 (CPU 2) is the host I/O front-end processor sitting between PCIe and IOP. Its 99 KiB image contains no RAID or SAS logic:

| Phase | Responsibilities | Reference |
|---|---|---|
| Boot | Configures MBIC, GSM, BDMA; initializes PCIe only if `0xbc4fff80 == 0x5a1200ab` | `aap1 0x9c60b9f8` |
| Boot | Starts `MSGU` thread, command buffers, `CfgTable`, enables host ingress | `aap1 0x9c61b174`, `b2e0`, `b550` |
| Runtime | Receives host commands | §5 |
| Runtime | Posts replies and triggers interrupts | §6 |
| Runtime | Handles doorbells, link/power events, and PCIe errors | §§1.3, 3.2 |
| Reset | Clears scratchpad, quiesces BDMA, resets blocks via `0xbf800000`, jumps to `0xbfc00000` | `aap1 0x9c60c8f4` |

Bulk I/O payload never passes through AAP1; BDMA moves it either under IOP `dx` control (§4.4) or directly between drives and host RAM under SAS sequencer control (groups 3 and 5, §4.2).

## 8. Cross-Reference with Linux `pm8001`

`[unverified]` (recalled without side-by-side source check): the `0xbf800000` register space closely parallels the PMC SPC register map in `drivers/scsi/pm8001` (PCIe reset bits 20–21, events `0x3044`, errors `0x304C`, inbound translation `0x3258`). Cross-checking `pm8001_hwi.c` / `pm8001_hwi.h` can clarify remaining undocumented wrapper registers.

## 9. Open Questions

| Question | How to Resolve |
|---|---|
| Does AXI `0x1c0_00000000` fire MSI-X from custom firmware? | Write `1` via BDMA with MSI-X enabled and verify host IRQ counter |
| Live `BAR0+0xB4` and `0xB8` readback | Passive MMIO read on live card (expected `0xB4 = 0x10`) |
| GSM queue depths on P410i (§4.3) | Dump `0x280680..0x28077f` from P410i flash |
| Fields of `0xbfea0000`, bit 0 of `0xbff00000`, and `0xbff00038..48` | Read on live card under stock firmware |
| Effect of BDMA descriptor bit 27 (`PCIE_PTHRU`) and `S/D Endian` encodings | Compare transfers with and without bit 27 on live card |
| IOP CPU → host window base (§4.1) | Read `.sdata` of `firmware.stp` at `gp-0x7f24` and `gp-0x7f20` |
| Purpose of BAR2 (`0x0_0a604000`) | Passive read on live card (no static references in firmware) |
| Meaning of `0xbf8132a0`, `0xbf8133c4`, `0xbf813018` | Cross-check against Linux `pm8001` headers |
