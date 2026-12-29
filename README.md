# SmartArray HBA (`pm8011-hba`)

Open-source **bare-metal Rust HBA firmware**, **Linux SCSI kernel driver**, **flash image tooling**, and **hardware documentation** for **HPE Smart Array G6/G7** controllers built on the **PMC-Sierra PM8011 (SRC 8x6G)** SoC (PCI ID `103c:323a`).

The goal of this project is to turn legacy hardware-RAID Smart Array cards (such as the P212 and embedded P410i) into clean, transparent **IT-mode SAS/SATA Host Bus Adapters (HBAs)** with direct drive pass-through (JBOD / ZFS / Linux mdraid / SMART / TRIM), without external hardware programmers or destructive motherboard mods.

> **Status: Active development / hardware bring-up (`v0.2.0`).**
> The custom Rust firmware (`pm8011-hba 0.2.0`), dual-bank in-OS NOR flashing, autonomous Flash WCS microcode loading, active-bank Expansion ROM (`45,056 B` combined Legacy BIOS + UEFI x86_64 Option ROM), BDMA host transfers (`fw_dma_mask_bits=40`), `AEN` across `controller_reset`, SAS/SATA PHY engine, and DKMS Linux kernel driver (`pm8011_hba.ko 0.2.0`) boot and run live on a real **Smart Array P212** from both **Bank 1 and Bank 2**. End-to-end live SATA/SAS disk I/O stress testing, OS boot from attached drives, and embedded **P410i** bring-up are the next milestones. **Do not use on production storage or irreplaceable data.**

---

## Why This Exists

HPE Smart Array G6/G7 cards (`P212`, `P410`, `P410i`, `P411`, `P812`, `P711m`, `P712m`) are cheap and widely available, and many ProLiant G6/G7 servers have a `P410i` soldered directly onto the system board. Unlike later Gen8/Gen9 controllers, the PM8011 stock firmware has **no official HBA / IT mode** — drives must be wrapped in single-disk RAID-0 logical volumes, hiding SMART/TRIM details and adding RAID metadata.

Instead of fighting the proprietary CISS RAID firmware, this project replaces the application payload running on the controller's MIPS32r2 CPU while keeping HPE's stock **ILA** stage-1 bootloader intact inside the controller's dual-bank 8 MiB parallel NOR flash:

- **Safe dual-bank updates:** Stock HPE firmware stays untouched in one 4 MiB flash bank while `pm8011-hba` runs from the other bank. Switching back to stock requires changing a single selector byte (or triggering an emergency bank switch).
- **No external programmer required:** Initial deployment works via the stock `hpsa` driver's BMIC flash interface (in Zero-Memory RAID mode when no DDR2 module is installed), and all subsequent updates happen directly in-OS via `/dev/pm8011_hba0`.
- **Zero external Rust dependencies:** Every crate in this repository (`pm8011-pac`, `pm8011-boot`, `pm8011-hba`, `pm8011-proto`, `pm8011-image`, `pm8011-fwtool`, `pm8011-vfio`) builds with **zero crates.io dependencies** — only `core` / `std`.

---

## Supported Controllers (PM8011 Family, PCI `103c:323a`)

Architecture is centered around the shared **PM8011** platform (`pm8011-*`), with board-specific differences isolated into board profiles.

| Controller | PCI Subsystem ID | Form Factor | Status |
| --- | --- | --- | --- |
| **Smart Array P212** | `103c:3241` | PCIe x8 low-profile | **Live hardware verified (`v0.2.0`, Bank 1 + Bank 2)** (dual-bank ILA boot, autonomous Flash WCS, active-bank ExpROM `45,056 B` Legacy+UEFI x64, DKMS `0.2.0` `initrd` autoload, BDMA `fw_dma_mask_bits=40`, 4x MSI-X, AEN across `controller_reset`, CFI NOR flash & emergency bank switch) |
| **Smart Array P410i** | `103c:3245` | Embedded on system board | Architectural support (`ila-payload`, Intel+AMD CFI NOR, handoff `boot_cfg` & WWN, `--allow-embedded` flash guards); **direct-attach 8-PHY backplanes only** (expander backplanes not supported yet); live bring-up pending |
| **Smart Array P410** | `103c:3243` | PCIe x8 | Board profile defined (direct-attach 8-PHY); untested on hardware |
| **Smart Array P411** | `103c:3247` | PCIe x8 (external) | Board profile defined (direct-attach 8-PHY); untested on hardware |
| **Smart Array P812** | `103c:3249` | PCIe x8 (internal + external) | Board profile defined; **onboard SAS expander is NOT supported yet** |
| **Smart Array P712m / P711m** | `103c:324a` / `103c:324b` | Blade mezzanine | Board profiles defined (direct-attach only); untested on hardware |

> **Direct-attach only (no SAS expanders yet):** `pm8011-hba` currently supports **direct-attach 8-PHY** topologies only (1 PHY = 1 drive). SAS expanders — including the **P812** onboard expander and ProLiant server expander backplanes paired with **P410i** — are **not supported yet**.

---

## What Works Today vs. What Is Next

### Verified on Real Hardware (Smart Array P212, `v0.2.0`, Bank 1 + Bank 2)
- **Bare-metal Rust HBA firmware (`pm8011-hba 0.2.0`)** booted directly by HPE's stock ILA `02.31` bootloader from both **Bank 1 and Bank 2** (compressed `aap1.mem` slot is `52,540 / 65,007 B` with `~12.5 KiB` headroom via `-Cpanic=immediate-abort` and `opt-level = "z"`).
- **Pre-OS boot support (Legacy BIOS + UEFI x86_64):**
  - **Autonomous Flash WCS (`PM8011WC` @ `0x300000`):** `pm8011-hba` loads and CRC-32-verifies the owner's WCS microcode directly from the active NOR flash bank before BIOS/UEFI Option ROM execution (`SAS : microcode from flash 0x00300000` on Bank 1 and `0x00700000` on Bank 2, `CRC-32 9abc28a7` verified live).
  - **Active-bank Expansion ROM window:** `pm8011-hba` shifts `expansion_rom_axi` to match the running bank (`AXI 0x1840340000` on Bank 1 and `AXI 0x1840740000` on Bank 2 verified live via `/sys/bus/pci/devices/0000:01:00.0/rom` readback of our `45,056 B` combined Option ROM).
  - **Combined PCI Option ROM (`option-rom/`, `45,056 B`):** 16-bit Legacy BIOS Option ROM (`13,824 B`, `$PnP`/`BCV`, BBS 1.01 DDIM, `INT 13h` CHS + EDD LBA64, BAR4 I/O + MMIO fallback) + zero-dependency Rust `no_std` UEFI x86_64 Boot Service Driver (`31,232 B` PE32+, `EFI_DRIVER_BINDING_PROTOCOL` + `EFI_BLOCK_IO_PROTOCOL` + `EFI_COMPONENT_NAME2_PROTOCOL` + `CreateEventEx` `ExitBootServices` soft-reset).
- **Hardware handoff & identity:** Reads `boot_cfg` from the active bank via ILA handoff and extracts the controller's factory IEEE SAS WWN from GSM memory.
- **PCIe Endpoint, BDMA, MSI-X & Protocol v1.2:** BAR0 configuration table, 4 command/completion queues (depth 256) with `PCI_IRQ_AFFINITY`, 40-bit DMA mask (`DMA_BIT_MASK(40)` / `fw_dma_mask_bits=40`, `< 1 TiB` to avoid PM8011's internal AXI/MSI windows at `0x100_0000_0000..0x1c0_0001_0000`), 1 MiB DMA echo verified by CRC-32 with zero `DMAR`/`AER` faults under Intel VT-d (`DMA-FQ`), asynchronous PHY event notifications (`OP_ASYNC_EVENT` / `AEN`) with verified automatic re-arm across `controller_reset`, and a BAR0-mapped ring-buffer log readable without UART.
- **In-OS NOR flash updates, dual-bank & emergency switch:** Full CFI discovery (`MX29LV640EB` verified live; AMD `0x0002` and Intel `0x0001`/`0x0003` command sets implemented), sector erase/program of both banks (`0x010000..0x38ffff` and `0x410000..0x78ffff`), readback verification, live `flash-switch-bank`, `--allow-embedded` safety guards on all flash write/switch commands (`bmic-flash`, `flash-update-inactive`, `flash-switch-bank`), and BAR0-only `emergency-switch-bank` + `sysfs/controller_reset` recovery.
- **DKMS Linux kernel driver (`pm8011_hba.ko 0.2.0`, Linux 6.1–7.0+) & userspace CLI (`pm8011-vfio`):**
  - Installs cleanly as a DKMS `.deb` (`Recommends: linux-headers-amd64 | linux-headers-generic | proxmox-default-headers | pve-headers`) or tarball using `softdep hpsa pre: pm8011_hba` (no `blacklist hpsa` required — stock Smart Array cards in the same server continue working under `hpsa` while HBA-flashed cards bind to `pm8011_hba`) and installs the initramfs hook at `/usr/share/initramfs-tools/hooks/pm8011-hba`.
  - Registers as a native Linux SCSI host (`scsi_host`, `max_lun = 256`) with a full **SATL** (SCSI-to-ATA translation: `READ`/`WRITE` 6/10/12/16, NCQ FPDMA + non-NCQ draining, `UNMAP`/TRIM via ATA DSM, `VERIFY`, VPD `0xb0`/`0xb1`/`0xb2` SSD/discard reporting, `MODE SENSE`/`SELECT` WCE, `ATA PASS-THROUGH` 12/16 for `smartctl`).
  - Character device `/dev/pm8011_hba<N>` (UAPI v2) for diagnostics, log inspection, PHY control, firmware flashing, and emergency bank switching.
  - Automated host unit tests across all Rust crates (480+ tests) and C driver/Option-ROM tests compiled with AddressSanitizer + UndefinedBehaviorSanitizer.

### In Progress / Not Yet Hardware-Verified
- **Live SATA/SAS drive I/O & boot testing** (attaching real drives, verifying Legacy BIOS & UEFI OS boot, SMART/TRIM/NCQ/error recovery under `tools/scripts/verify-disk.sh` and `fio`).
- **Forced >4 GiB host DMA IOVA verification** (`CAP_DMA_64BIT` and `DMA_BIT_MASK(40)` / `fw_dma_mask_bits=40` are active and verified under Intel VT-d `DMA-FQ`, which allocated `< 4 GiB` IOVAs; a dedicated pass with `iommu.forcedac=1` is planned to exercise non-zero upper 32-bit TLP addresses within `< 1 TiB`).
- **Live P410i bring-up** (direct-attach backplane; including real-silicon verification of the Intel CFI flash path if equipped with an Intel NOR part).
- **SAS expander support** (needed for P812 onboard expander and ProLiant expander backplanes with P410i).

---

## Architecture Overview

```mermaid
flowchart LR
    subgraph Host["Linux Host (x86_64)"]
        BLK["Linux SCSI / Block Layer\n(/dev/sdX, smartctl, fstrim)"]
        CLI["pm8011-vfio CLI\n(diagnostics, flash, bank switch)"]
        DRV["pm8011_hba.ko\n(SCSI host, SATL, /dev/pm8011_hba0)"]
        BLK --> DRV
        CLI -->|/dev/pm8011_hba0 ioctl| DRV
    end

    subgraph Card["Smart Array Controller (PMC-Sierra PM8011)"]
        ILA["Stock HPE ILA Bootloader\n(DDR2 init, bank selector, handoff)"]
        FW["pm8011-hba (Rust, MIPS32r2 LE)\n(BDMA, MSI-X, GSM, SAS/SATA, CFI NOR)"]
        WCS["WCS Hardware Sequencer\n(loaded from user's own dump)"]
        NOR["8 MiB Parallel NOR Flash\nBank 1: Stock HPE | Bank 2: pm8011-hba"]
        PHY["8x SAS/SATA PHYs (SSP / STP / SMP)"]

        ILA -->|loads ELF from active bank| FW
        FW --> WCS --> PHY
        FW <--> NOR
    end

    DRV <-->|"PCIe BAR0 MMIO + BDMA + MSI-X\n(PM8011-HBA v1 protocol)"| FW
```

### Repository Layout

| Path | Description |
| --- | --- |
| [`firmware/`](firmware/README.md) | Bare-metal Rust MIPS32r2 LE workspace: `pm8011-pac` (MMIO registers), `pm8011-boot` (startup/DDR2/UART/handoff), `pm8011-hba` (HBA firmware) |
| [`option-rom/`](option-rom/README.md) | Pre-OS boot drivers: 16-bit Legacy BIOS Option ROM (`INT 13h`, `$PnP`/`BCV`) + Rust `no_std` UEFI x86_64 Boot Service Driver (`EFI_BLOCK_IO_PROTOCOL`) |
| [`driver/protocol/`](driver/protocol/) | Shared `no_std` wire-protocol crate (`pm8011-proto`) used by both firmware and host tools |
| [`driver/linux/`](driver/README.md) | Out-of-tree Linux kernel module (`pm8011_hba.ko`, **GPL-2.0-only**) with SCSI host, SATL, `/dev/pm8011_hba<N>` UAPI, and ASan/UBSan C tests |
| [`driver/vfio/`](driver/README.md) | Host CLI (`pm8011-vfio`) for `/dev/pm8011_hba0`, read-only BAR0 inspection, and stock `hpsa` BMIC flash dumping/flashing |
| [`tools/rust/`](tools/rust/) | Host flash-image library (`pm8011-image`) and CLI (`pm8011-fwtool`) to inspect, verify, diff, unpack, extract WCS, and build 4 MiB HBA images |
| [`packaging/`](packaging/README.md) | DKMS packaging (`pm8011-hba-dkms` `.deb` & `.tar.gz`), `modprobe.d` `softdep`, and `initramfs-tools` hook for WCS microcode |
| [`tools/scripts/`](packaging/README.md) | Release bundle builder (`build-release.sh`) and destructive disk integrity verification harness (`verify-disk.sh` + `fio` profiles) |
| [`docs/`](docs/) | Architecture, wire protocol (v1.2), flashing & recovery runbook, testing matrix, and roadmap |
| [`re/`](re/README.md) | Reverse-engineered PM8011 hardware register maps (memory/UART/boot, PCIe/BDMA, SAS/PHY) and stock HPE 6.64 flash format |

---

## Important Safety Warnings

1. **Always back up your full 8 MiB flash dump first.** Before flashing anything, dump your card's flash (`pm8011-vfio bmic-dump`) and keep a verified copy off the machine. You also need this dump to extract the controller's proprietary WCS microcode (`wcs_rev2.bin`) — this repository does **not** redistribute any HPE or PMC-Sierra binaries.
2. **Never overwrite the stock ILA bootloader (first 64 KiB of each bank).** By default, `pm8011-hba` builds as an ILA payload and only updates sectors `0x010000..0x38ffff` of the *inactive* bank, leaving your stock HPE firmware intact in the other bank.
3. **Embedded controller flash guard (`--allow-embedded`):** All flash-modifying commands (`bmic-flash`, `flash-update-inactive`, and `flash-switch-bank`) inspect the controller's PCI subsystem ID and refuse to write to soldered/embedded boards (`P410i`, `P711m`, `P712m`) unless `--allow-embedded` is explicitly passed. See [docs/flashing-and-recovery.md](docs/flashing-and-recovery.md#17-special-restrictions-for-p410i-soldered) for P410i-specific precautions (including soldered onboard DDR2 preventing ZMR fallback).
4. **Do NOT bind `vfio-pci` to PM8011 cards on motherboards whose PCIe Root Port cannot tolerate failed Secondary Bus Reset / D3hot.** PM8011 cards advertise `FLReset-` and `NoSoftRst+`; opening them through `vfio-pci` can hard-lock certain Intel Xeon E5 / X99 Root Ports until AC power is completely removed. Always prefer the native `pm8011_hba.ko` driver (`/dev/pm8011_hba0`) or read-only `bar0` inspection. See [docs/flashing-and-recovery.md](docs/flashing-and-recovery.md) for details.

---

## Pre-built Releases & DKMS

Pre-built open-source artifacts are published on the [GitHub Releases](https://github.com/glavvra4/smartarray-hba/releases) page with `SHA256SUMS`:

- **Firmware ELFs (MIPS32r2 LE):** `pm8011-hba-<ver>.stripped.elf` (ready for `pm8011-fwtool build-hba-image`), `pm8011-hba-<ver>.elf` (with debug symbols), `pm8011-boot-<ver>.bin`, `pm8011-payload-<ver>.elf`
- **PCI Option ROMs (Legacy BIOS + UEFI x64):** `pm8011-option-rom-<ver>.bin` (combined Legacy + UEFI x64 chain ready for `--option-rom`), plus standalone `pm8011-legacy-<ver>.rom` and `pm8011-uefi-<ver>.efi`
- **Static Linux CLI binaries (`musl`):** `pm8011-fwtool-<ver>-linux-<arch>` and `pm8011-vfio-<ver>-linux-<arch>`
- **Linux DKMS driver packages:** `pm8011-hba-dkms_<ver>_all.deb` (Debian/Ubuntu) and `pm8011-hba-dkms-<ver>.tar.gz` (distro-independent)

> **Redistribution policy:** Releases contain **only open-source artifacts** built from this repository. Ready-to-flash 4 MiB HPE flash images and proprietary `wcs_rev*.bin` microcode are **never** distributed — you always build the 4 MiB image locally from your own card's stock dump via `pm8011-fwtool`.

---

## Building from Source

### Prerequisites

- **Rust toolchain** pinned in `rust-toolchain.toml` (`1.100.1`) with `rust-src`, `clippy`, and `rustfmt` components (installed automatically by `rustup`).
- **MIPS little-endian binutils** (only required to strip/convert bare-metal firmware ELFs):
  ```sh
  # Debian / Ubuntu
  sudo apt install binutils-mipsel-linux-gnu
  ```
- **Linux kernel headers & C compiler** (only required to build `pm8011_hba.ko` and C unit tests):
  ```sh
  # Debian / Ubuntu
  sudo apt install build-essential linux-headers-$(uname -r)
  ```

### Build & Test Commands

```sh
# Run all host unit tests (Rust workspaces + C ASan/UBSan tests)
make test

# Run rustfmt --check and clippy (-D warnings) across all Rust crates
make lint

# Build host CLI utilities:
#   tools/rust/target/release/pm8011-fwtool
#   driver/vfio/target/release/pm8011-vfio
make tools

# Build bare-metal MIPS32r2 firmware into firmware/out/:
#   firmware/out/pm8011-hba.stripped.elf
make firmware-hba

# Build combined Legacy BIOS + UEFI x64 PCI Option ROM:
#   dist/pm8011-option-rom.bin
make option-rom

# Build Linux kernel module or DKMS packages:
#   driver/linux/pm8011_hba.ko
#   dist/pm8011-hba-dkms_0.2.0_all.deb
make driver
make dkms

# Build a complete release bundle + SHA256SUMS into dist/release-0.2.0/
make release VERSION=0.2.0
```

Optional: if you have a local copy of the stock HPE 6.64 4 MiB firmware image, you can also run the stock-image integration tests by setting `PM8011_STOCK_FW`:

```sh
PM8011_STOCK_FW=/path/to/stock-6.64.bin cargo test --manifest-path tools/rust/Cargo.toml
```

---

## Quick Start: Inspecting & Flashing a Card

See the full step-by-step guide (including Zero-Memory RAID BMIC flashing, bank switching, and rollback procedures) in **[docs/flashing-and-recovery.md](docs/flashing-and-recovery.md)**.

In summary:

1. **Dump your card's stock 8 MiB flash** (while running stock HPE firmware under `hpsa`):
   ```sh
   sudo ./driver/vfio/target/release/pm8011-vfio bmic-dump /dev/sg0 card-stock-8mib.bin
   ./tools/rust/target/release/pm8011-fwtool inspect card-stock-8mib.bin
   ```
2. **Extract the WCS sequencer microcode** from your own dump and install it for the Linux driver:
   ```sh
   ./tools/rust/target/release/pm8011-fwtool extract-bank card-stock-8mib.bin 1 bank1-stock.bin
   ./tools/rust/target/release/pm8011-fwtool extract-wcs bank1-stock.bin wcs-out/
   sudo install -D -m 0644 wcs-out/wcs_rev2.bin /lib/firmware/pm8011/wcs_rev2.bin
   ```
3. **Build a boot-capable 4 MiB `pm8011-hba` image** by injecting the stripped Rust ELF, your card's own WCS microcode (`--with-wcs`), and the combined Legacy+UEFI Option ROM (`--option-rom`) into a copy of your stock bank:
   ```sh
   ./tools/rust/target/release/pm8011-fwtool build-hba-image \
       bank1-stock.bin firmware/out/pm8011-hba.stripped.elf pm8011-hba-4mib.bin \
       --with-wcs --option-rom dist/pm8011-option-rom.bin
   ```
4. **Flash to the inactive bank and switch banks:**
   - First-time install from stock firmware: follow the ZMR BMIC procedure in [docs/flashing-and-recovery.md](docs/flashing-and-recovery.md).
   - Subsequent updates while running `pm8011-hba`:
     ```sh
     sudo ./driver/vfio/target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive pm8011-hba-4mib.bin
     # flash-update-inactive automatically selects the newly flashed bank;
     # to switch banks manually at any time, run:
     # sudo ./driver/vfio/target/release/pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank <1|2>
     # Reboot to boot the newly flashed bank
     ```
5. **Install the DKMS driver package** (rebuilds automatically on kernel upgrades — `Recommends` includes `linux-headers-amd64 | linux-headers-generic | proxmox-default-headers | pve-headers`, configures `softdep hpsa pre: pm8011_hba` without blacklisting `hpsa`, and installs `/usr/share/initramfs-tools/hooks/pm8011-hba` to bundle `/lib/firmware/pm8011/wcs_rev*.bin` into `initrd`):
   ```sh
   sudo dpkg -i pm8011-hba-dkms_0.2.0_all.deb
   # Reboot, then verify:
   sudo pm8011-vfio drv /dev/pm8011_hba0 probe
   sudo pm8011-vfio drv /dev/pm8011_hba0 identify
   sudo pm8011-vfio drv /dev/pm8011_hba0 read-log
   sudo pm8011-vfio drv /dev/pm8011_hba0 phy-info
   ```

---

## Documentation

- **[Architecture (`docs/architecture.md`)](docs/architecture.md)** — Bare-metal firmware design, memory map, multi-board profiles, DDR2/handoff boot flow, and SAS/SATA engine.
- **[Host↔Controller Protocol (`docs/protocol.md`)](docs/protocol.md)** — BAR0 `CfgTable`, submission/completion queues, doorbells, commands, error codes, and `/dev/pm8011_hba<N>` UAPI v2.
- **[Flashing & Recovery Guide (`docs/flashing-and-recovery.md`)](docs/flashing-and-recovery.md)** — Safe flashing workflow, dual-bank layout, ZMR BMIC flashing, emergency bank switch, and recovery options.
- **[Linux Driver & CLI (`driver/README.md`)](driver/README.md)** — `pm8011_hba.ko` module options, sysfs attributes, SATL support, and `pm8011-vfio` commands.
- **[Packaging & Release Scripts (`packaging/README.md`)](packaging/README.md)** — DKMS `.deb`/`.tar.gz`, `softdep hpsa` initramfs integration, release builder, and disk integrity verification.
- **[Testing Plan (`docs/testing.md`)](docs/testing.md)** — Automated host tests and hardware verification checklist.
- **[Roadmap (`docs/roadmap.md`)](docs/roadmap.md)** — Milestones and next steps.
- **[Reverse-Engineering Notes (`re/README.md`)](re/README.md)** — Verified PM8011 MMIO register maps (UART/boot, PCIe/BDMA, SAS/PHY) and stock HPE 6.64 flash format.

---

## License

- **Rust firmware, protocol crate, host tools, and documentation:** Licensed under the [MIT License](LICENSE).
- **Linux kernel driver (`driver/linux/`):** Licensed under the [GNU General Public License v2.0 only (`GPL-2.0-only`)](driver/linux/LICENSE).

### Trademarks & Disclaimer

HPE, Smart Array, PMC-Sierra, and Microchip are trademarks of their respective owners. This is an independent, community-developed open-source project and is not affiliated with or endorsed by Hewlett Packard Enterprise or Microchip Technology. No proprietary firmware or microcode binaries are included in this repository.
