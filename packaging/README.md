# Packaging: DKMS, `softdep hpsa`, initramfs, and Release Bundles

| Path | Description |
|---|---|
| [`build-dkms.sh`](build-dkms.sh) | Builds `pm8011-hba-dkms-<version>.tar.gz` and `pm8011-hba-dkms_<version>_all.deb` |
| [`modprobe.d/pm8011-hba.conf`](modprobe.d/pm8011-hba.conf) | `softdep hpsa pre: pm8011_hba` |
| [`initramfs-tools/hooks/pm8011-hba`](initramfs-tools/hooks/pm8011-hba) | `initramfs-tools` hook bundling the module, local WCS microcode, and `softdep` config |
| [`../tools/scripts/build-release.sh`](../tools/scripts/build-release.sh) | Builds the complete release bundle (firmware, host CLI tools, DKMS packages, checksums) |
| [`../tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) | Automated data-integrity test harness on a dedicated test disk; **destroys all data on target disk** |

Every script supports `--help`.

## DKMS Packages

Building the DKMS packages requires `dpkg-deb`, `tar`, and `gzip` (kernel headers are not needed at package build time):

```sh
packaging/build-dkms.sh --version 0.1.0 --out .cache/release
```

Installing on Debian and Ubuntu compiles `pm8011_hba.ko` for every installed kernel that has headers and updates `initramfs` for those kernels:

```sh
sudo apt install ./.cache/release/pm8011-hba-dkms_0.1.0_all.deb
dkms status -m pm8011-hba
```

If the module fails to build for the currently running kernel, installation fails; failures for other installed kernels emit a warning. On systems with UEFI Secure Boot enabled, the DKMS signing key must be enrolled in MOK or the kernel will refuse to load the module.

Manual installation from the source tarball (without `.deb`):

```sh
sudo tar -xzf pm8011-hba-dkms-0.1.0.tar.gz -C /usr/src
sudo dkms install -m pm8011-hba -v 0.1.0
sudo install -m 0644 /usr/src/pm8011-hba-0.1.0/modprobe.d/pm8011-hba.conf /etc/modprobe.d/
sudo install -m 0755 /usr/src/pm8011-hba-0.1.0/initramfs-tools/hooks/pm8011-hba /etc/initramfs-tools/hooks/
sudo update-initramfs -u
```

`build-dkms.sh` copies `dkms.conf` from `driver/linux/` and substitutes the target package version.

## Why `softdep` Instead of `blacklist hpsa`

Controllers running `pm8011-hba` and stock HPE Smart Array controllers share the same PCI ID (`103c:323a`). Using `softdep hpsa pre: pm8011_hba` ensures `pm8011_hba` loads before `hpsa`: it binds to cards carrying the `PM8011H` signature and returns `-ENODEV` without touching stock cards, letting `hpsa` claim them normally. Using `blacklist hpsa` instead would leave any co-installed stock Smart Array controllers in the same server without a driver.

Note: if `hpsa` is built directly into the kernel (`CONFIG_SCSI_HPSA=y`) rather than as a loadable module (`=m`), `modprobe.d` `softdep` directives do not apply to it.

## WCS Microcode and `initramfs`

Without SAS WCS microcode, a card running `pm8011-hba` operates without disk access. Proprietary WCS binaries are **not** included in the repository or DKMS packages. Extract `wcs_rev1.bin` (ASIC rev B) or `wcs_rev2.bin` (ASIC rev C, including P212) from your own card's verified stock flash dump ([Flashing and Recovery §3.4](../docs/flashing-and-recovery.md#34-pm8011-hba)) and place it in `/lib/firmware/pm8011/`.

The `initramfs-tools` hook copies any `/lib/firmware/pm8011/wcs_rev*.bin` present on the local machine into `initrd`, so regenerate `initramfs` after placing the file:

```sh
sudo update-initramfs -u
lsinitramfs /boot/initrd.img-$(uname -r) | grep pm8011
```

> **Note:** An `initrd` generated with your local `wcs_rev*.bin` contains proprietary vendor microcode and must not be redistributed.

## Release Bundle

Building a full release bundle requires `rustup` with the toolchain pinned in `firmware/rust-toolchain.toml` (`1.100.1` + `rust-src`), `binutils-mipsel-linux-gnu`, `dpkg-deb`, and optionally the `musl` target for statically linked host CLI binaries:

```sh
rustup target add --toolchain 1.100.1 x86_64-unknown-linux-musl
tools/scripts/build-release.sh --version 0.1.0 --out .cache/release
```

If the `musl` target is not installed, native-architecture CLI binaries are built dynamically with a warning; cross-architecture CLI builds require `musl`. The git tree must be clean unless `--allow-dirty` is passed.

The release bundle contains **only** artifacts built from this repository — never stock HPE firmware images or `wcs_rev*.bin` files — and `build-release.sh` refuses to write into a directory containing unrelated files. Verify downloaded release artifacts with:

```sh
sha256sum -c SHA256SUMS
```

Metadata fields recorded in `pm8011-hba-<version>.build-info`:

| Field | Meaning |
|---|---|
| `source_commit`, `source_dirty` | Latest commit touching `firmware/` or `driver/protocol/`, and whether either has uncommitted changes |
| `project_commit`, `project_dirty` | Repository `HEAD` commit and overall dirty flag |
| `overlay_sha256` | SHA-256 over the sorted `(digest, path)` listing of all files in `firmware/` and `driver/protocol/` as built |
| `build_date` | `SOURCE_DATE_EPOCH` or `HEAD` commit timestamp (UTC) |

## Disk Verification

Use [`tools/scripts/verify-disk.sh`](../tools/scripts/verify-disk.sh) only on a dedicated scratch disk attached to a controller bound to `pm8011_hba`. **All existing data on the target disk will be destroyed.**

```sh
sudo tools/scripts/verify-disk.sh --device /dev/disk/by-id/<test-disk> --pci 0000:01:00.0 --mode quick --i-understand-this-destroys-data
sudo RUNTIME=3600 tools/scripts/verify-disk.sh --device /dev/disk/by-id/<test-disk> --mode soak --i-understand-this-destroys-data
```

Exit codes: `0` = PASS, `1` = FAIL, `2` = pre-flight refusal before any write. Run logs are written under `.cache/verify-disk/`. For the full verification matrix, see [Verification and Stress-Testing Plan §5](../docs/testing.md#5-level-3-phy-drives-and-data-integrity).
