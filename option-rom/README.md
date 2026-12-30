# PCI Option ROM (Legacy BIOS + UEFI x86_64)

Combined PCI 3.0 two-image Expansion ROM (**`48,128 B`** total) allowing ProLiant and standard x86_64 systems to boot directly from SAS and SATA drives attached to a `pm8011-hba` controller.

| Directory | Environment | Capabilities | Size |
| --- | --- | --- | --- |
| [`legacy/`](legacy/) | 16-bit Legacy BIOS (`gcc -m16`, GAS) | `$PnP`/`BCV`, BBS 1.01 DDIM, `INT 13h` CHS + EDD LBA64, up to **24 drives** (direct + expander) | `16,384 B` |
| [`uefi/`](uefi/) | UEFI x86_64 (zero-dep Rust `no_std`) | `DriverBinding`, `BlockIo`, `ComponentName2`, up to **64 drives** (direct + expander) | `31,744 B` |

## How It Works

- **Stock-card & dual-bank safe:** Both drivers inspect `BAR0+0xB0` and `CfgTable.signature` read-only and skip stock HPE RAID cards untouched. `pm8011-hba` shifts the PCIe Expansion ROM window to match whichever flash bank booted (`0x340000` on Bank 1, `0x740000` on Bank 2), and loads your embedded WCS microcode (`--with-wcs`) from flash before POST runs the Option ROM.
- **Direct + SAS expander drives:** Both drivers enumerate targets via `OP_TARGET_LIST` (filtering out virtual SES enclosures) and spin up enterprise SAS drives in parallel (`START STOP UNIT` with `IMMED=1`).
- **Legacy BIOS `[BOOT]` sorting & EBDA safety:** During POST, the Legacy ROM reads LBA 0 of each drive to find bootable MBRs (ignoring blank disks and GPT protective MBRs), sorts them first onto `DL=0x80` tagged `[BOOT]`, and uses `BAR4` I/O ports for a fast real-mode `INT 13h` hot path. To protect its DMA rings without clobbering the OS bootloader, it relocates the EBDA downward by 12 KiB (restoring it if no drives are attached or shadow RAM is read-only), updates the ROM 8-bit checksum, writes status to `BDA 40:74`, checks A20, and guards against double-hooking `INT 13h`.
- **Clean UEFI & OS handoff:** The UEFI driver preserves handles across repeated `Start()` calls, selects `FLUSH CACHE EXT` from ATA `IDENTIFY`, soft-resets on failed commit or `Stop()`, and performs a clean soft-reset in `ExitBootServices` so `pm8011_hba.ko` takes over cleanly.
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
