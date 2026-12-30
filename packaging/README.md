# Packaging, DKMS & Disk Verification

| Path | Role |
| --- | --- |
| [`build-dkms.sh`](build-dkms.sh) | Builds `pm8011-hba-dkms_<ver>_all.deb` and `pm8011-hba-dkms-<ver>.tar.gz` |
| [`modprobe.d/pm8011-hba.conf`](modprobe.d/pm8011-hba.conf) | `softdep hpsa pre: pm8011_hba` (load ahead of `hpsa` without blacklisting it) |
| [`initramfs-tools/hooks/pm8011-hba`](initramfs-tools/hooks/pm8011-hba) | Bundles `pm8011_hba.ko`, `softdep` config, and local `/lib/firmware/pm8011/wcs_rev*.bin` into `initrd` |
| [`../tools/scripts/build-release.sh`](../tools/scripts/build-release.sh) | Assembles a complete open-source release bundle + `SHA256SUMS` |
| [`../tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) | Automated scratch-disk integrity harness (**destroys all data on target disk**) |

Every script supports `--help`.

## DKMS Installation

Build packages from the repository root (`make dkms` or `packaging/build-dkms.sh --version 0.3.1 --out dist`), then install:

**Debian, Ubuntu, and Proxmox VE:**
```sh
sudo apt install ./dist/pm8011-hba-dkms_0.3.1_all.deb
dkms status -m pm8011-hba
```

The `.deb` recommends `linux-headers-amd64 | linux-headers-generic | proxmox-default-headers | pve-headers | linux-headers`, compiles `pm8011_hba.ko` for every kernel with headers installed, installs the `softdep` rule and `/usr/share/initramfs-tools/hooks/pm8011-hba`, and updates `initramfs`. With UEFI Secure Boot enabled, enroll your DKMS MOK key so the kernel accepts the signed module.

**Distro-independent tarball:**
```sh
sudo tar -xzf pm8011-hba-dkms-0.3.1.tar.gz -C /usr/src
sudo dkms install -m pm8011-hba -v 0.3.1
sudo install -m 0644 /usr/src/pm8011-hba-0.3.1/modprobe.d/pm8011-hba.conf /etc/modprobe.d/
sudo install -m 0755 /usr/src/pm8011-hba-0.3.1/initramfs-tools/hooks/pm8011-hba /etc/initramfs-tools/hooks/
sudo update-initramfs -u
```

**Why `softdep` instead of `blacklist hpsa`:** Both stock RAID and `pm8011-hba` controllers share PCI ID `103c:323a`. `softdep hpsa pre: pm8011_hba` lets `pm8011_hba` claim HBA-flashed cards first and return `-ENODEV` on stock cards, so any co-installed stock Smart Array controllers continue working under `hpsa` (requires `CONFIG_SCSI_HPSA=m`).

## WCS Microcode & `initramfs`

Proprietary WCS microcode is never included in DKMS packages. If your flashed image does not embed WCS (`--with-wcs`), extract `wcs_rev2.bin` / `wcs_rev1.bin` from your own backup ([`docs/getting-started.md`](../docs/getting-started.md#3-extract-your-cards-wcs-microcode)), place it in `/lib/firmware/pm8011/`, and rebuild `initramfs`:

```sh
sudo update-initramfs -u
lsinitramfs /boot/initrd.img-$(uname -r) | grep pm8011
```

Do not redistribute an `initrd` containing your extracted `wcs_rev*.bin`.

## Release Bundles & Disk Verification

- **Build a full release bundle** (firmware ELFs, Option ROMs, static `musl` CLIs, DKMS packages, and `SHA256SUMS`; see [`docs/building.md`](../docs/building.md)):
  ```sh
  make release VERSION=0.3.1
  ```
- **Run destructive disk integrity verification** on a dedicated scratch drive (see [`docs/testing.md`](../docs/testing.md#4-automated-disk-integrity-testing-verify-disksh) for safety rules and `fio` profiles):
  ```sh
  sudo tools/scripts/verify-disk.sh --device /dev/disk/by-id/<scratch-disk> --pci 0000:01:00.0 --mode quick --i-understand-this-destroys-data
  sudo RUNTIME=3600 tools/scripts/verify-disk.sh --device /dev/disk/by-id/<scratch-disk> --mode soak --i-understand-this-destroys-data
  ```
