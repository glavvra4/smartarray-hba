#!/usr/bin/env bash
# Builds the DKMS packages of the kernel module: a source archive and a Debian package. Everything is assembled in a
# temporary directory; only the two finished files appear in --out.
set -euo pipefail
export LC_ALL=C
umask 022

readonly NAME=pm8011-hba

packaging_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo_root=$(cd -- "$packaging_dir/.." && pwd -P)

version=''
out_dir=$repo_root/dist
src_dir=$repo_root/driver/linux
work=''

usage() {
    cat <<'EOF'
Usage: packaging/build-dkms.sh [--version <version>] [--out <dir>] [--src <dir>]

Builds DKMS packages for the pm8011_hba kernel module:
  pm8011-hba-dkms-<version>.tar.gz    sources, dkms.conf, softdep, and initramfs-tools hook
  pm8011-hba-dkms_<version>_all.deb   Debian/Ubuntu/Proxmox VE package that builds the module on install

  --version <version>  package version (default: read from PACKAGE_VERSION in dkms.conf)
  --out <dir>          output directory (default: dist in repository root)
  --src <dir>          module source directory (default: driver/linux in repository root)
  -h, --help           show this help message

File timestamps in packages use SOURCE_DATE_EPOCH, or the latest git commit timestamp if unset.
EOF
}

die() {
    printf 'build-dkms: %s\n' "$*" >&2
    exit 1
}

usage_error() {
    printf 'build-dkms: %s\nHelp: packaging/build-dkms.sh --help\n' "$*" >&2
    exit 2
}

cleanup() {
    if [[ -n $work ]]; then
        rm -rf -- "$work"
    fi
}

while (($# > 0)); do
    case $1 in
        --version | --out | --src)
            [[ -n ${2:-} ]] || usage_error "$1 requires a value"
            case $1 in
                --version) version=$2 ;;
                --out) out_dir=$2 ;;
                --src) src_dir=$2 ;;
            esac
            shift 2
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *) usage_error "unknown argument '$1'" ;;
    esac
done

[[ -d $src_dir ]] || die "source directory not found: $src_dir"
src_dir=$(cd -- "$src_dir" && pwd -P)
if [[ -z $version ]]; then
    if [[ -f $src_dir/dkms.conf ]]; then
        version=$(sed -nE "s/^PACKAGE_VERSION=[\"']?([^\"'[:space:]]+)[\"']?[[:space:]]*\$/\\1/p" \
            "$src_dir/dkms.conf" | head -n 1)
        [[ -n $version ]] || die "$src_dir/dkms.conf: failed to read PACKAGE_VERSION"
    else
        version=0.3.0
    fi
fi
# The version goes into file names, dkms.conf, the maintainer scripts and the version field of Debian.
[[ $version =~ ^[0-9][A-Za-z0-9.+~]*$ ]] ||
    usage_error "invalid version '$version': must start with a digit, followed by ASCII letters, digits, or . + ~"
for tool in dpkg-deb tar gzip install find sed; do
    command -v "$tool" >/dev/null || die "required tool not found: $tool"
done
for file in Kbuild Makefile; do
    [[ -f $src_dir/$file ]] || die "required file not found: $src_dir/$file"
done

epoch=${SOURCE_DATE_EPOCH:-}
if [[ -z $epoch ]]; then
    epoch=$(git -C "$repo_root" log -1 --format=%ct 2>/dev/null) || epoch=0
fi
[[ $epoch =~ ^[0-9]+$ ]] || die "SOURCE_DATE_EPOCH '$epoch' is not an integer number of seconds"
# dpkg-deb takes the time of the archive from it.
export SOURCE_DATE_EPOCH=$epoch

trap cleanup EXIT
work=$(mktemp -d "${TMPDIR:-/tmp}/build-dkms.XXXXXX")

tree=$work/$NAME-$version
deb=$work/deb
mkdir -- "$tree"

# The sources without tests/ and without what kbuild leaves next to them.
sources=0
while IFS= read -r -d '' file; do
    install -m 0644 -- "$file" "$tree/"
    sources=$((sources + 1))
done < <(find "$src_dir" -maxdepth 1 -type f -name '*.[ch]' ! -name '*.mod.c' ! -name '.*' -print0)
((sources > 0)) || die "no .c or .h files found in $src_dir"
install -m 0644 -- "$src_dir/Kbuild" "$src_dir/Makefile" "$tree/"

license=''
for file in "$src_dir/LICENSE" "$repo_root/LICENSE"; do
    if [[ -f $file ]]; then
        license=$file
        break
    fi
done
if [[ -n $license ]]; then
    install -m 0644 -- "$license" "$tree/LICENSE"
else
    cat >"$tree/LICENSE" <<'EOF'
SPDX-License-Identifier: GPL-2.0-only

The pm8011_hba kernel module is free software; you can redistribute it and/or
modify it under the terms of the GNU General Public License version 2 as
published by the Free Software Foundation.

It is distributed in the hope that it will be useful, but WITHOUT ANY
WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
A PARTICULAR PURPOSE. See the GNU General Public License for more details.

The full text of the license: https://www.gnu.org/licenses/old-licenses/gpl-2.0.txt
On Debian systems: /usr/share/common-licenses/GPL-2
EOF
fi

if [[ -f $src_dir/dkms.conf ]]; then
    grep -qE "^PACKAGE_NAME=[\"']?${NAME}[\"']?[[:space:]]*\$" "$src_dir/dkms.conf" ||
        die "$src_dir/dkms.conf: PACKAGE_NAME must be \"$NAME\" (used as the installed source directory name)"
    [[ $(grep -cE '^PACKAGE_VERSION=' "$src_dir/dkms.conf") == 1 ]] ||
        die "$src_dir/dkms.conf: must contain exactly one PACKAGE_VERSION= line"
    sed -E "s|^PACKAGE_VERSION=.*|PACKAGE_VERSION=\"$version\"|" "$src_dir/dkms.conf" >"$tree/dkms.conf"
else
    # The variables in MAKE and CLEAN are for dkms, which expands them itself.
    cat >"$tree/dkms.conf" <<EOF
PACKAGE_NAME="$NAME"
PACKAGE_VERSION="$version"
BUILT_MODULE_NAME[0]="pm8011_hba"
DEST_MODULE_LOCATION[0]="/updates/dkms"
MAKE[0]="make -C \${kernel_source_dir} M=\${dkms_tree}/\${PACKAGE_NAME}/\${PACKAGE_VERSION}/build modules"
CLEAN="make -C \${kernel_source_dir} M=\${dkms_tree}/\${PACKAGE_NAME}/\${PACKAGE_VERSION}/build clean"
AUTOINSTALL="yes"
EOF
fi
chmod 0644 "$tree/dkms.conf" "$tree/LICENSE"

# The Debian package gets the sources in /usr/src, softdep in /etc/modprobe.d and the hook in
# /usr/share/initramfs-tools/hooks (Debian Policy: /etc/initramfs-tools/hooks is reserved for local overrides).
mkdir -p -- "$deb/DEBIAN" "$deb/usr/src" "$deb/etc/modprobe.d" "$deb/usr/share/initramfs-tools/hooks"
cp -R -- "$tree" "$deb/usr/src/"
install -m 0644 -- "$packaging_dir/modprobe.d/pm8011-hba.conf" "$deb/etc/modprobe.d/pm8011-hba.conf"
install -m 0755 -- "$packaging_dir/initramfs-tools/hooks/pm8011-hba" "$deb/usr/share/initramfs-tools/hooks/pm8011-hba"

mkdir -p -- "$tree/modprobe.d" "$tree/initramfs-tools/hooks"
install -m 0644 -- "$packaging_dir/modprobe.d/pm8011-hba.conf" "$tree/modprobe.d/pm8011-hba.conf"
install -m 0755 -- "$packaging_dir/initramfs-tools/hooks/pm8011-hba" "$tree/initramfs-tools/hooks/pm8011-hba"

cat >"$deb/DEBIAN/control" <<EOF
Package: $NAME-dkms
Version: $version
Architecture: all
Section: kernel
Priority: optional
Depends: dkms (>= 2.1.0.0)
Recommends: linux-headers-amd64 | linux-headers-generic | proxmox-default-headers | pve-headers | linux-headers
Maintainer: PM8011-HBA Maintainers
Description: HBA driver for HPE Smart Array cards with PM8011-HBA firmware (DKMS)
 Sources of the pm8011_hba kernel module, built by DKMS for the installed
 kernels. The module serves HPE Smart Array controllers on the PMC-Sierra
 PM8011 (PCI 103c:323a) that run the open PM8011-HBA firmware. Cards with the
 stock firmware stay with the hpsa driver of the kernel.
 .
 The microcode of the SAS block is not included: the owner of a card extracts
 it from a flash dump of that card.
EOF
printf '/etc/modprobe.d/pm8011-hba.conf\n' >"$deb/DEBIAN/conffiles"
chmod 0644 "$deb/DEBIAN/control" "$deb/DEBIAN/conffiles"

# Writes a maintainer script from the standard input with the version in place of @VERSION@. The scripts start with
# #!/bin/bash, as Debian wants it, and add the sbin directories to PATH: dkms and update-initramfs are there, and after
# `su` without `-` PATH may lack them.
maintainer_script() {
    sed "s|@VERSION@|$version|g" >"$deb/DEBIAN/$1"
    chmod 0755 "$deb/DEBIAN/$1"
}

maintainer_script postinst <<'EOF'
#!/bin/bash
set -euo pipefail
export PATH="/usr/sbin:/sbin:$PATH"

name=pm8011-hba
version='@VERSION@'

case "${1:-}" in
    # After an aborted upgrade or removal prerm has already taken the module out of DKMS.
    configure | abort-upgrade | abort-remove | abort-deconfigure) ;;
    *) exit 0 ;;
esac

# The same version again: DKMS would keep the module built from the old sources.
if [[ -n "$(dkms status -m "$name" -v "$version")" ]]; then
    dkms remove -m "$name" -v "$version" --all
fi
dkms add -m "$name" -v "$version"

running=$(uname -r)
running_failed=0
built=()
for dir in /lib/modules/*; do
    kernel=${dir##*/}
    # No headers, nothing to build with.
    [[ -d $dir/build ]] || continue
    if dkms build -m "$name" -v "$version" -k "$kernel" && dkms install -m "$name" -v "$version" -k "$kernel"; then
        built+=("$kernel")
    else
        echo "$name-dkms: the module is not installed for the kernel $kernel" >&2
        if [[ $kernel == "$running" ]]; then
            running_failed=1
        fi
    fi
done

if ((${#built[@]} == 0)); then
    echo "$name-dkms: the module is not built for any kernel; install the kernel headers and run dkms autoinstall" >&2
elif command -v update-initramfs >/dev/null; then
    for kernel in "${built[@]}"; do
        update-initramfs -u -k "$kernel"
    done
fi

exit "$running_failed"
EOF

maintainer_script prerm <<'EOF'
#!/bin/bash
set -euo pipefail
export PATH="/usr/sbin:/sbin:$PATH"

name=pm8011-hba
version='@VERSION@'

case "${1:-}" in
    remove | upgrade | deconfigure)
        if command -v dkms >/dev/null && [[ -n "$(dkms status -m "$name" -v "$version")" ]]; then
            dkms remove -m "$name" -v "$version" --all
        fi
        ;;
esac
EOF

# Without it the initramfs would go on loading the removed module. prerm is too early: the hook is still installed.
# Do not fail package removal if an unrelated old kernel image cannot rebuild its initramfs.
maintainer_script postrm <<'EOF'
#!/bin/bash
set -euo pipefail
export PATH="/usr/sbin:/sbin:$PATH"

case "${1:-}" in
    remove)
        if command -v update-initramfs >/dev/null; then
            if ! update-initramfs -u -k all; then
                echo "pm8011-hba-dkms: WARNING: update-initramfs -u -k all failed; continuing package removal" >&2
            fi
        fi
        ;;
esac
EOF

find "$tree" "$deb" -exec touch --no-dereference --date="@$epoch" -- {} +

tar_name=$NAME-dkms-$version.tar.gz
deb_name=$NAME-dkms_${version}_all.deb
tar --sort=name --format=gnu --mtime="@$epoch" --owner=0 --group=0 --numeric-owner -C "$work" -cf - \
    "$NAME-$version" | gzip -9 -n >"$work/$tar_name"
# The compression is named because its default depends on the distribution.
dpkg-deb --root-owner-group -Zxz --build "$deb" "$work/$deb_name" >/dev/null

mkdir -p -- "$out_dir"
out_dir=$(cd -- "$out_dir" && pwd -P)
install -m 0644 -- "$work/$tar_name" "$work/$deb_name" "$out_dir/"
printf '%s\n' "$out_dir/$tar_name" "$out_dir/$deb_name"
