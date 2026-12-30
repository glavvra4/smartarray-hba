# Getting Started: Backup, Flash & Install

This guide walks through converting an HPE Smart Array PM8011 controller (`103c:323a`) to `pm8011-hba` while keeping your stock HPE firmware intact in the other flash bank.

For rollback, emergency bank switching, soldered-board (`P410i`) rules, and `vfio-pci` warnings, read **[Recovery & Safety (`docs/recovery.md`)](recovery.md)** before touching flash.

## 1. Before You Start

- **Download or build the tools:** Grab the latest `pm8011-fwtool`, `pm8011-vfio`, `pm8011-hba-<ver>.stripped.elf`, `pm8011-option-rom-<ver>.bin`, and `pm8011-hba-dkms_<ver>_all.deb` from [GitHub Releases](https://github.com/glavvra4/smartarray-hba/releases), or build them yourself ([`docs/building.md`](building.md)).
- **Update stock firmware to HPE `6.64` (`ILA 02.31`) first:** All verified builds and WCS checksums target HPE `6.64`.
- **Keep stock ILA untouched:** Never overwrite the first 64 KiB of flash (do not pass `--allow-ila-change`). `pm8011-hba` runs as an ILA payload in one 4 MiB bank while stock firmware stays in the other.
- **No proprietary binaries redistributed:** You always extract your card's own WCS microcode and assemble the 4 MiB flash image locally from your backup.
- **P212 vs. P410i:** Test on a removable PCIe card (like a P212) first. Soldered controllers (`P410i`, `P711m`, `P712m`) are write-protected by default and require `--allow-embedded` — read the [soldered-board precautions](recovery.md#4-soldered-controllers-p410i-p711m-p712m) before proceeding.
- **Disconnect production drives** and ensure stable AC power during flashing.

Locate your controller's PCI address and SCSI generic (`/dev/sg*`) node while running stock firmware under `hpsa`:

```sh
lspci -nn -d 103c:323a
sudo sg_map -i           # pick the Smart Array controller /dev/sgN, not a disk
```

## 2. Back Up Your Stock 8 MiB Flash Twice

Take two independent read-only dumps over `hpsa` (ideally separated by a cold reboot) and confirm they are byte-for-byte identical:

```sh
sudo pm8011-vfio bmic-dump /dev/sg0 dump-a.bin
sudo pm8011-vfio bmic-dump /dev/sg0 dump-b.bin

stat -c '%s %n' dump-a.bin dump-b.bin    # both must be 8388608 bytes
sha256sum dump-a.bin dump-b.bin
cmp dump-a.bin dump-b.bin                # must produce no output
```

If the two dumps differ, stop immediately and investigate before writing anything.

Validate the dump structure and bank checksums:

```sh
pm8011-fwtool inspect dump-a.bin
pm8011-fwtool extract-bank dump-a.bin 1 bank1-stock.bin
pm8011-fwtool verify bank1-stock.bin     # all checks must report [OK  ] and exit 0
```

> **Note:** On HPE `6.64`, `inspect` reports `103c:3241` (P212) from flash `boot_cfg` even on a P410i — ILA patches the true subsystem ID at boot. Trust `lspci -nn -v` as the board's real identity. Bank 2 without its own ILA copy is also normal; `extract-bank` combines Bank 1's ILA with Bank 2's payload automatically.

Copy `dump-a.bin`, `bank1-stock.bin`, and their `SHA256SUMS` to **at least two places off the test machine**. Never commit dumps to git.

## 3. Extract Your Card's WCS Microcode

The PM8011 SAS/SATA engine requires vendor WCS sequencer microcode. Extract it from your verified stock bank:

```sh
pm8011-fwtool extract-wcs bank1-stock.bin wcs-out/
```

For HPE `6.64`, verify the printed SHA-256 digests:

| File | Target ASIC | Expected SHA-256 (HPE 6.64) |
| --- | --- | --- |
| `wcs_rev1.bin` | Rev B | `0259ca0efc87d78e946de301ccb4842accef9fcf81f43abf5f81c36230ca2534` |
| `wcs_rev2.bin` | Rev C (e.g., P212) | `0dd1ba4a5a73287d9a60fda31120d59f5bf87b8de1c17fcc23485793942a9f4a` |

Install the extracted microcode for the Linux driver (optional when using `--with-wcs` in Step 4, but recommended as a runtime fallback and for `initramfs` bundling):

```sh
sudo install -D -m 0644 wcs-out/wcs_rev2.bin /lib/firmware/pm8011/wcs_rev2.bin
```

## 4. Build Your Local 4 MiB HBA Image

Inject the open-source `pm8011-hba` ELF, your card's WCS microcode (`--with-wcs`), the combined Legacy BIOS + UEFI x64 Option ROM (`--option-rom`), and the SAS HBA PCI class (`--pci-class sas`) into a copy of your stock bank:

```sh
pm8011-fwtool build-hba-image \
    bank1-stock.bin \
    pm8011-hba-0.3.1.stripped.elf \
    pm8011-hba-4mib.bin \
    --with-wcs \
    --option-rom pm8011-option-rom-0.3.1.bin \
    --pci-class sas

pm8011-fwtool verify pm8011-hba-4mib.bin
cmp -n 65536 bank1-stock.bin pm8011-hba-4mib.bin   # silent = stock ILA untouched
```

`--with-wcs` embeds your WCS tables directly into the image's unused `+0x300000` sector (`PM8011WC`) so drives initialize before OS boot (required for booting from attached disks). By default it checks WCS hashes against HPE `6.64`; only pass `--allow-unknown-wcs` if you have verified WCS offsets for another stock version.

> **Automatic flash slot scaling:** By default (`--aap1-slot auto`), if the compressed `pm8011-hba` image exceeds the default `64 KiB` `aap1.mem` slot (`65,007 B`), `build-hba-image` automatically swaps `aap1.mem` in `boot_cfg` into the unused `256 KiB` `aap2.mem` slot (or the `639 KiB` `firmware.stp` slot if needed) and expands the unpack buffer if the ELF exceeds `320 KiB`. Stock Bank 1 fallback is unaffected because ILA reads each bank's own `boot_cfg`.

## 5. Flash to the Inactive Bank

### First-Time Flash (From Stock HPE Firmware)

Keep the card bound to `hpsa` with no mounted volumes and run:

```sh
sudo pm8011-vfio bmic-flash /dev/sg0 pm8011-hba-4mib.bin
```

This writes the inactive bank (`0x010000..0x38ffff` or `0x410000..0x78ffff`), switches the bank selector, and takes up to 3 minutes. **Do not interrupt (`Ctrl-C`).**

Verify the written bank **before rebooting**:

```sh
sudo pm8011-vfio bmic-dump /dev/sg0 verify-after-flash.bin
# If Bank 2 was written (default when stock booted from Bank 1):
cmp -i 4259840:65536 -n 3670016 verify-after-flash.bin pm8011-hba-4mib.bin
# (If Bank 1 was written instead, use -i 65536:65536)
cmp -n 65536 verify-after-flash.bin bank1-stock.bin
```

Both `cmp` commands must be silent. If anything mismatches, **do not reboot** — investigate or re-flash stock first. Once verified, perform a full power-off and power-on.

### Subsequent Updates (Already Running `pm8011-hba`)

Once `pm8011-hba` is running, stock BMIC is inactive. Update in-OS through `/dev/pm8011_hba0`:

```sh
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-update-inactive pm8011-hba-4mib.bin
```

`flash-update-inactive` validates the image and ILA block, writes the inactive bank, verifies readback, and switches the bank selector for the next power cycle. To switch banks manually at any time, run:

```sh
sudo pm8011-vfio drv /dev/pm8011_hba0 flash-switch-bank <1|2>
```

## 6. Install the DKMS Driver & Verify

Install the DKMS package on Debian, Ubuntu, or Proxmox VE (installs `softdep hpsa pre: pm8011_hba` without blacklisting `hpsa`, builds `pm8011_hba.ko`, and bundles any `/lib/firmware/pm8011/wcs_rev*.bin` into `initramfs`):

```sh
sudo apt install ./pm8011-hba-dkms_0.3.1_all.deb
```

For non-Debian distributions, see the tarball instructions in [`packaging/README.md`](../packaging/README.md).

Reboot (or cold power-cycle after flashing), then confirm the controller and attached drives are healthy:

```sh
dmesg | grep pm8011_hba
sudo pm8011-vfio drv /dev/pm8011_hba0 probe
sudo pm8011-vfio drv /dev/pm8011_hba0 phy-info
sudo pm8011-vfio drv /dev/pm8011_hba0 target-list
sudo pm8011-vfio drv /dev/pm8011_hba0 read-log
lsblk -S
```

Need to roll back to stock HPE firmware or troubleshoot a boot issue? See **[Recovery & Safety (`docs/recovery.md`)](recovery.md)**.
