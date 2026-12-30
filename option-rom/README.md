# PCI Option ROM (Legacy BIOS + UEFI x86_64)

Combined PCI 3.0 two-image Expansion ROM (**`52,736 B`** total) allowing ProLiant and standard x86_64 systems to boot directly from SAS and SATA drives attached to a `pm8011-hba` controller.

| Directory | Environment | Capabilities | Size |
| --- | --- | --- | --- |
| [`legacy/`](legacy/) | 16-bit Legacy BIOS (`gcc -m16`, `-flto`, GAS) | `$PnP`/`BCV`, BBS 1.01 DDIM **Runtime Shrink**, `INT 13h` CHS + **EDD 3.0** LBA64, crystal PIT Ch0 timing, up to **24 drives** (direct + expander), safe `AH=00h`/`0Dh` recovery | `18,944 B` POST → **`11,776 B`** runtime |
| [`uefi/`](uefi/) | UEFI x86_64 (zero-dep Rust `no_std`) | `DriverBinding`, `BlockIo`, `ComponentName2`, fault recovery & DAC fallback, up to **64 drives** (direct + expander) | `33,792 B` |

## How It Works

- **Stock-card & dual-bank safe:** Both drivers inspect `BAR0+0xB0` and `CfgTable.signature` read-only and skip stock HPE RAID cards untouched. `pm8011-hba` shifts the PCIe Expansion ROM window to match whichever flash bank booted (`0x340000` on Bank 1, `0x740000` on Bank 2), and loads your embedded WCS microcode (`--with-wcs`) from flash before POST runs the Option ROM.
- **Direct + SAS expander drives & 6G spin-up:** Both drivers enumerate targets via `OP_TARGET_LIST` (filtering out virtual SES enclosures), wait for 6G DFE adaptation (`PHY_FLAG_DFE_ACTIVE`) to settle, spin up enterprise SAS drives in parallel (`START STOP UNIT` with `IMMED=1`), and allow up to `45 s` for slow/staggered enterprise SAS drive spin-up (`TEST UNIT READY`).
- **Legacy BIOS DDIM Runtime Shrink & hardening:** During POST (`<= 32 KiB`), the Legacy ROM reads LBA 0 of each drive to sort bootable MBRs first onto `DL=0x80` tagged `[BOOT]` (ignoring blank disks and GPT protective MBRs), then **shrinks itself to `11.5 KiB` (`11,776 B`)** in shadow RAM before returning to the BIOS via BBS 1.01 DDIM (dropping POST-only code, verified by linker `NOCROSSREFS_TO` and `fixrom.py --verify`). Runtime uses `BAR4` I/O ports, crystal PIT Channel 0 timing (`0x43`/`0x40` with `BDA` fallback), **EDD 3.0** (`74 B`), `INT 12h`/`INT 15h AH=C1h` hooks (up to 128 KiB EBDA relocated cleanly downward by 12 KiB, restored if unused), `PCI_COMMAND` restore, and safe `INT 13h AH=00h`/`0Dh` controller recovery with `itct_handle` rematching.
- **Clean UEFI & OS handoff:** The UEFI driver preserves handles across repeated `Start()` calls, retries transient errors, recovers faulted controllers via `Reset()` (`reinit_rings`), falls back to DAC DMA when needed, selects `FLUSH CACHE EXT` from ATA `IDENTIFY`, and performs a clean soft-reset in `ExitBootServices` so `pm8011_hba.ko` takes over cleanly.
- **PCI Class `01:07:00` (SAS HBA):** Passing `--pci-class sas` patches `boot_cfg` and Option ROM `PCIR`/`$PnP` headers together so BIOS/UEFI menus list the card as a SAS HBA rather than a RAID controller. *Note:* older 2009 AMIBIOS8 server BIOSes (such as on ProLiant DL180 G6) may still display a cosmetic `(IDE)` label next to class `01:07:00` because their built-in class table predates SAS — this is harmless and does not affect drive detection or booting.

## Building & Packaging

From the repository root (see [`docs/building.md`](../docs/building.md) for prerequisites):

```sh
# Run Legacy C (ASan/UBSan) and UEFI Rust unit tests
make test-option-rom

# Build Legacy + UEFI drivers and pack combined dist/pm8011-option-rom.bin (class 01:07:00 SAS)
make option-rom

# Embed into your local 4 MiB HBA flash image (see docs/getting-started.md)
./tools/rust/target/release/pm8011-fwtool build-hba-image \
    bank1-stock.bin firmware/out/pm8011-hba.stripped.elf pm8011-hba-4mib.bin \
    --with-wcs --option-rom dist/pm8011-option-rom.bin --pci-class sas
```
