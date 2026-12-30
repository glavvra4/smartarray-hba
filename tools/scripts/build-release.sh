#!/usr/bin/env bash
# Builds the release set from the sources of the repository: the MIPS firmware, the host tools and the DKMS packages.
# Only what this script has built gets into the set. Images of HPE and the microcode wcs_rev*.bin never do: the names of
# the files are a closed list, and --out must hold nothing else.
set -euo pipefail
export LC_ALL=C
umask 022

readonly FIRMWARE_TARGET=mipsel-unknown-none
readonly UEFI_TARGET=x86_64-unknown-uefi
# The boot block of the flash.
readonly BOOT_MAX_BYTES=65536
# What a CPQ_LZH container may take in the 64 KiB slot of aap1.mem, in the 256 KiB slot of aap2.mem, and in the
# 639 KiB slot of firmware.stp.
readonly AAP1_SLOT_BYTES=65007
readonly AAP2_SLOT_BYTES=261615
readonly IOP_SLOT_BYTES=654575
# The 16-bit Legacy BIOS Option ROM budget during POST. The runtime image kept in shadow RAM after DDIM shrink
# (<= 16 KiB) is enforced by rom.ld and fixrom.py.
readonly LEGACY_ROM_MAX_BYTES=32768

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo_root=$(cd -- "$script_dir/../.." && pwd -P)
build_dir=$repo_root/target/release-build

default_version=''
if [[ -f $repo_root/driver/linux/dkms.conf ]]; then
    default_version=$(sed -nE "s/^PACKAGE_VERSION=[\"']?([^\"'[:space:]]+)[\"']?[[:space:]]*\$/\\1/p" \
        "$repo_root/driver/linux/dkms.conf" | head -n 1 || true)
fi
version=${default_version:-0.3.0}
out_dir=$repo_root/dist
target_arch=x86_64
with_firmware=1
with_option_rom=1
with_cli=1
with_dkms=1
allow_dirty=0
offline=0
work=''

usage() {
    cat <<'EOF'
Usage: tools/scripts/build-release.sh [options]

Builds the release artifact bundle from repository sources:
  pm8011-hba-<version>.elf, .stripped.elf    HBA firmware with and without debug symbols
  pm8011-boot-<version>.bin                  ila-boot bootloader block
  pm8011-payload-<version>.elf               pm8011-boot payload for ILA boot (ila-payload)
  pm8011-legacy-<version>.rom                16-bit Legacy BIOS Option ROM (INT 13h, <= 32 KiB POST, <= 16 KiB runtime)
  pm8011-uefi-<version>.efi                  UEFI x86_64 Boot Service Driver (PE32+)
  pm8011-option-rom-<version>.bin            combined PCI Option ROM (Legacy + UEFI x64)
  pm8011-fwtool-<version>-linux-<arch>, pm8011-vfio-<version>-linux-<arch>
  pm8011-hba-dkms-<version>.tar.gz, pm8011-hba-dkms_<version>_all.deb
  SHA256SUMS                                 checksums of all bundle files

  --version <version>     bundle version (default: read from driver/linux/dkms.conf, fallback 0.3.0)
  --out <dir>             output directory (default: dist in repository root).
                          Existing files of the same version are replaced; any foreign file aborts the build
  --target-arch <arch>    x86_64, aarch64, or both for host CLI tools (default: x86_64)
  --skip-firmware         skip firmware build
  --skip-option-rom       skip Legacy/UEFI PCI Option ROM build
  --skip-cli              skip host CLI tools
  --skip-dkms             skip DKMS packages
  --allow-dirty           allow building from a working tree with uncommitted changes
  --offline               pass --offline to cargo (all workspace crates have zero external dependencies)
  -h, --help              show this help message

Cargo build state is stored in target/release-build. Package timestamps use SOURCE_DATE_EPOCH, or the
latest git commit timestamp if unset. Proprietary HPE images and wcs_rev*.bin microcode are never included.
EOF
}

die() {
    printf 'build-release: %s\n' "$*" >&2
    exit 1
}

warn() {
    printf 'build-release: WARNING: %s\n' "$*" >&2
}

step() {
    printf '== %s\n' "$*" >&2
}

usage_error() {
    printf 'build-release: %s\nHelp: tools/scripts/build-release.sh --help\n' "$*" >&2
    exit 2
}

cleanup() {
    if [[ -n $work ]]; then
        rm -rf -- "$work"
    fi
}

while (($# > 0)); do
    case $1 in
        --version | --out | --target-arch)
            [[ -n ${2:-} ]] || usage_error "$1 requires a value"
            case $1 in
                --version) version=$2 ;;
                --out) out_dir=$2 ;;
                --target-arch) target_arch=$2 ;;
            esac
            shift 2
            ;;
        --skip-firmware)
            with_firmware=0
            shift
            ;;
        --skip-option-rom)
            with_option_rom=0
            shift
            ;;
        --skip-cli)
            with_cli=0
            shift
            ;;
        --skip-dkms)
            with_dkms=0
            shift
            ;;
        --allow-dirty)
            allow_dirty=1
            shift
            ;;
        --offline)
            offline=1
            shift
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *) usage_error "unknown argument '$1'" ;;
    esac
done

[[ $version =~ ^[0-9][A-Za-z0-9.+~]*$ ]] ||
    usage_error "invalid version '$version': must start with a digit, followed by ASCII letters, digits, or . + ~"
case $target_arch in
    x86_64 | aarch64) arches=("$target_arch") ;;
    both) arches=(x86_64 aarch64) ;;
    *) usage_error "invalid architecture '$target_arch': expected x86_64, aarch64, or both" ;;
esac
((with_firmware || with_option_rom || with_cli || with_dkms)) || usage_error 'all bundle components are skipped; nothing to build'

need() {
    command -v "$1" >/dev/null || die "required tool not found: $1${2:+ ($2)}"
}
need git
need sha256sum
if ((with_firmware || with_option_rom || with_cli)); then
    need cargo 'rustup is required so rust-toolchain.toml selects the toolchain version'
    need rustc 'rustup is required so rust-toolchain.toml selects the toolchain version'
fi
if ((with_firmware)); then
    need mipsel-linux-gnu-strip 'package binutils-mipsel-linux-gnu'
    need mipsel-linux-gnu-objcopy 'package binutils-mipsel-linux-gnu'
fi
if ((with_option_rom)); then
    need gcc 'C compiler for 16-bit Legacy Option ROM'
    need make 'Legacy Option ROM build'
    need python3 'Legacy Option ROM finalizer'
    printf 'void _start(void) {}\n' | gcc -m16 -ffreestanding -nostdlib -x c -c - -o /dev/null 2>/dev/null ||
        die 'gcc -m16 failed (16/32-bit x86 toolchain support is required, e.g. gcc-multilib)'
fi
if ((with_dkms)); then
    mod_version=$(sed -nE 's/^MODULE_VERSION\("([^"]+)"\);$/\1/p' "$repo_root/driver/linux/pm8011_main.c" | head -n 1 || true)
    [[ $mod_version == "$version" ]] ||
        die "MODULE_VERSION in driver/linux/pm8011_main.c ('${mod_version:-not found}') does not match --version $version"
fi

# The names a set of this version may have, for every architecture.
stem=pm8011-hba-$version
artifacts=(
    SHA256SUMS
    "$stem.elf"
    "$stem.stripped.elf"
    "pm8011-boot-$version.bin"
    "pm8011-payload-$version.elf"
    "pm8011-legacy-$version.rom"
    "pm8011-uefi-$version.efi"
    "pm8011-option-rom-$version.bin"
    "pm8011-fwtool-$version-linux-"{x86_64,aarch64}
    "pm8011-vfio-$version-linux-"{x86_64,aarch64}
    "pm8011-hba-dkms-$version.tar.gz"
    "pm8011-hba-dkms_${version}_all.deb"
)

is_artifact() {
    local name
    for name in "${artifacts[@]}"; do
        if [[ $name == "$1" ]]; then
            return 0
        fi
    done
    return 1
}

# Fails if a directory holds anything but the files of this set.
check_names() {
    local path
    while IFS= read -r -d '' path; do
        if [[ ! -f $path || -L $path ]] || ! is_artifact "${path##*/}"; then
            die "$path is not part of release $version; use an empty directory or one from the same version"
        fi
    done < <(find "$1" -mindepth 1 -maxdepth 1 -print0)
}

mkdir -p -- "$out_dir"
out_dir=$(cd -- "$out_dir" && pwd -P)
check_names "$out_dir"

is_dirty() {
    local changes
    changes=$(git -C "$repo_root" status --porcelain --untracked-files=normal -- "$@") || die 'git status failed'
    [[ -n $changes ]]
}

git -C "$repo_root" rev-parse --verify HEAD >/dev/null || die "$repo_root is not a git repository"
if is_dirty .; then
    ((allow_dirty)) || die 'uncommitted changes in working tree (git status); commit them or pass --allow-dirty'
    warn 'building from a working tree with uncommitted changes'
fi

epoch=${SOURCE_DATE_EPOCH:-$(git -C "$repo_root" log -1 --format=%ct)}
[[ $epoch =~ ^[0-9]+$ ]] || die "SOURCE_DATE_EPOCH '$epoch' is not an integer number of seconds"
export SOURCE_DATE_EPOCH=$epoch

trap cleanup EXIT
work=$(mktemp -d "${TMPDIR:-/tmp}/build-release.XXXXXX")
stage=$work/stage
mkdir -- "$stage"

# The flags of the caller would change the result.
unset RUSTFLAGS CARGO_BUILD_RUSTFLAGS CARGO_BUILD_TARGET CARGO_TARGET_DIR

# Fails unless the toolchain that the directory selects is the one its rust-toolchain.toml names: cargo without rustup
# ignores that file.
check_toolchain() {
    local wanted found
    wanted=$(sed -nE 's/^channel = "([^"]+)"$/\1/p' "$1/rust-toolchain.toml")
    found=$(cd -- "$1" && rustc --version) || die "toolchain missing for $1: run 'rustup toolchain install $wanted'"
    [[ $found == "rustc $wanted "* ]] || die "$1: expected rustc $wanted, found $found"
}

if ((with_option_rom)); then
    check_toolchain "$repo_root/option-rom/uefi"
    uefi_sysroot=$(cd -- "$repo_root/option-rom/uefi" && rustc --print sysroot)
    [[ -d $uefi_sysroot/lib/rustlib/$UEFI_TARGET/lib ]] ||
        die "target $UEFI_TARGET not installed in $repo_root/option-rom/uefi toolchain: run 'rustup target add $UEFI_TARGET'"
fi

# run_cargo <workspace> <state> <argument>...: cargo in the directory of a workspace, so that its rust-toolchain.toml
# and its .cargo/config.toml apply. The paths of this machine are cut from the debug information and the panic messages.
# extra_rustflags are the flags of rustc for one kind of program; only build_firmware sets them.
extra_rustflags=()
run_cargo() {
    local dir=$1 state=$2 sysroot cargo_home flags flag
    local cargo_args=(--release --locked)
    shift 2
    sysroot=$(cd -- "$dir" && rustc --print sysroot)
    cargo_home=${CARGO_HOME:-${HOME:-/nonexistent}/.cargo}
    flags=--remap-path-prefix=$repo_root=/pm8011-hba
    flags+=$'\x1f'--remap-path-prefix=$cargo_home=/cargo
    flags+=$'\x1f'--remap-path-prefix=$sysroot=/rust
    for flag in "${extra_rustflags[@]}"; do
        flags+=$'\x1f'$flag
    done
    if ((offline)); then
        cargo_args+=(--offline)
    fi
    (cd -- "$dir" && CARGO_TARGET_DIR=$build_dir/$state CARGO_ENCODED_RUSTFLAGS=$flags \
        cargo "$@" "${cargo_args[@]}")
}

# Builds pm8011-fwtool for this machine; cargo does nothing when it is up to date.
fwtool=$build_dir/tools/release/pm8011-fwtool
ensure_fwtool() {
    check_toolchain "$repo_root/tools/rust"
    run_cargo "$repo_root/tools/rust" tools build -p pm8011-fwtool
}

# report_sizes <elf>: prints the sizes of the firmware, its ELF sections, and its CPQ_LZH container for flash.
# The container is measured only and never included in the release bundle.
report_sizes() {
    local elf=$1 container=$work/aap1.cpq packed name size
    "$fwtool" pack-lzh aap1.mem "$elf" "$container" >/dev/null
    packed=$(stat -c %s -- "$container")

    step "sizes of ${elf##*/}"
    printf '  %-12s %7d B\n' ELF "$(stat -c %s -- "$elf")" >&2
    if command -v readelf >/dev/null; then
        # Columns after the section number in brackets: name, type, address, offset, size.
        while read -r name _ _ _ size _; do
            case $name in
                .payload | .text | .rodata | .data | .bss) printf '  %-12s %7d B\n' "$name" "$((16#$size))" >&2 ;;
            esac
        done < <(readelf -SW -- "$elf" | sed -nE 's/^ *\[ *[0-9]+\] +//p')
    fi
    printf '  %-12s %7d / %d B (64 KiB slot), %d / %d B (256 KiB slot), %d / %d B (639 KiB slot)\n' \
        CPQ_LZH "$packed" "$AAP1_SLOT_BYTES" "$packed" "$AAP2_SLOT_BYTES" "$packed" "$IOP_SLOT_BYTES" >&2
    if ((packed > IOP_SLOT_BYTES)); then
        die "compressed aap1.mem is $packed B, exceeding even the 639 KiB slot ($IOP_SLOT_BYTES B)"
    elif ((packed > AAP2_SLOT_BYTES)); then
        warn "compressed aap1.mem exceeds the 256 KiB slot by $((packed - AAP2_SLOT_BYTES)) B:" \
            "build-hba-image --aap1-slot auto will swap aap1.mem and firmware.stp slots in boot_cfg (639 KiB)"
    elif ((packed > AAP1_SLOT_BYTES)); then
        warn "compressed aap1.mem exceeds the 64 KiB slot by $((packed - AAP1_SLOT_BYTES)) B:" \
            "build-hba-image --aap1-slot auto will swap aap1.mem and aap2.mem slots in boot_cfg (256 KiB)"
    fi
}

build_firmware() {
    local release=$build_dir/firmware/$FIRMWARE_TARGET/release size
    local build=(
        build --target "$FIRMWARE_TARGET"
        -Z "build-std=core,compiler_builtins" -Z build-std-features=compiler-builtins-mem
    )
    check_toolchain "$repo_root/firmware"
    check_toolchain "$repo_root/tools/rust"
    # build-std and the MIPS assembler are unstable, and the toolchain is a stable release.
    export RUSTC_BOOTSTRAP=1
    # A panic becomes a trap at once: no message, no #[panic_handler] and no core::fmt behind them. The packed
    # pm8011-hba must fit its flash slot.
    extra_rustflags=(-Zunstable-options -Cpanic=immediate-abort)

    step 'firmware pm8011-hba'
    run_cargo "$repo_root/firmware" firmware "${build[@]}" -p pm8011-hba
    install -m 0644 -- "$release/pm8011-hba" "$stage/$stem.elf"
    mipsel-linux-gnu-strip -o "$stage/$stem.stripped.elf" "$stage/$stem.elf"
    chmod 0644 "$stage/$stem.stripped.elf"
    # The version the controller reports is a constant of the firmware.
    grep -aqF "pm8011-hba $version" "$stage/$stem.stripped.elf" ||
        die "firmware does not report version $version to host: update FW_VERSION and FW_BUILD in firmware/crates/pm8011-hba/src/hw/mod.rs"

    # Both modes of pm8011-boot write the same file, so each one is taken before the next build.
    step 'boot block pm8011-boot (ila-boot)'
    run_cargo "$repo_root/firmware" firmware "${build[@]}" -p pm8011-boot
    mipsel-linux-gnu-objcopy -O binary "$release/pm8011-boot" "$stage/pm8011-boot-$version.bin"
    chmod 0644 "$stage/pm8011-boot-$version.bin"
    size=$(stat -c %s -- "$stage/pm8011-boot-$version.bin")
    ((size > 0 && size <= BOOT_MAX_BYTES)) || die "boot block is $size B, expected between 1 and $BOOT_MAX_BYTES"

    step 'pm8011-boot (ila-payload)'
    run_cargo "$repo_root/firmware" firmware "${build[@]}" -p pm8011-boot --features ila-payload
    mipsel-linux-gnu-strip -o "$stage/pm8011-payload-$version.elf" "$release/pm8011-boot"
    chmod 0644 "$stage/pm8011-payload-$version.elf"
    # pm8011-fwtool below is a program of the host.
    unset RUSTC_BOOTSTRAP
    extra_rustflags=()

    step 'checking ELF compatibility with ILA loader (pm8011-fwtool check-elf)'
    ensure_fwtool
    "$fwtool" check-elf "$stage/$stem.stripped.elf" >&2 ||
        die "$stem.stripped.elf: ELF rejected by ILA compatibility check"
    report_sizes "$stage/$stem.stripped.elf"
}

# build_tool <workspace> <state> <package> <architecture>
build_tool() {
    local dir=$1 state=$2 package=$3 arch=$4
    local target=$arch-unknown-linux-musl sysroot binary linker name=$package-$version-linux-$arch
    step "$package for $arch"
    check_toolchain "$dir"
    sysroot=$(cd -- "$dir" && rustc --print sysroot)
    if [[ -d $sysroot/lib/rustlib/$target/lib ]]; then
        (
            # For the other architecture the C compiler of the host is no linker; the one of Rust is, as the target
            # musl brings its own start files.
            linker=CARGO_TARGET_${target^^}_LINKER
            linker=${linker//-/_}
            if [[ $arch != "$(uname -m)" && -z ${!linker:-} ]]; then
                export "$linker=rust-lld"
            fi
            run_cargo "$dir" "$state" build -p "$package" --target "$target"
        )
        binary=$build_dir/$state/$target/release/$package
        if command -v readelf >/dev/null && [[ $(readelf -lW -- "$binary") == *INTERP* ]]; then
            die "$package: built for $target, but binary is not statically linked"
        fi
    elif [[ $arch == "$(uname -m)" ]]; then
        warn "target $target not installed: building $name dynamically against host libc (may not run on older systems)." \
            "For a static binary, run: rustup target add $target"
        run_cargo "$dir" "$state" build -p "$package"
        binary=$build_dir/$state/release/$package
    else
        die "target required for $arch: run 'rustup target add $target' (in the toolchain from $dir/rust-toolchain.toml)"
    fi
    install -m 0755 -- "$binary" "$stage/$name"
}

build_option_rom() {
    local legacy_work=$work/legacy-rom uefi_bin size
    step 'Legacy BIOS Option ROM (16-bit x86)'
    cp -a -- "$repo_root/option-rom/legacy" "$legacy_work"
    make -C "$legacy_work" clean >/dev/null
    make -C "$legacy_work" all verify >&2
    install -m 0644 -- "$legacy_work/pm8011-legacy.rom" "$stage/pm8011-legacy-$version.rom"
    size=$(stat -c %s -- "$stage/pm8011-legacy-$version.rom")
    ((size > 0 && size <= LEGACY_ROM_MAX_BYTES)) ||
        die "Legacy Option ROM is $size B, expected between 1 and $LEGACY_ROM_MAX_BYTES"

    step 'UEFI x86_64 Option ROM driver (pm8011-uefi)'
    check_toolchain "$repo_root/option-rom/uefi"
    extra_rustflags=()
    run_cargo "$repo_root/option-rom/uefi" uefi build --target "$UEFI_TARGET"
    uefi_bin=$build_dir/uefi/$UEFI_TARGET/release/pm8011-uefi.efi
    [[ -f $uefi_bin ]] || die "expected UEFI binary not found: $uefi_bin"
    install -m 0644 -- "$uefi_bin" "$stage/pm8011-uefi-$version.efi"

    step 'combined PCI Option ROM (Legacy + UEFI x64)'
    ensure_fwtool
    "$fwtool" build-option-rom \
        --legacy "$stage/pm8011-legacy-$version.rom" \
        --uefi "$stage/pm8011-uefi-$version.efi" \
        "$stage/pm8011-option-rom-$version.bin" >&2
    "$fwtool" inspect-rom "$stage/pm8011-option-rom-$version.bin" >&2
}

if ((with_firmware)); then
    build_firmware
fi
if ((with_option_rom)); then
    build_option_rom
fi
if ((with_cli)); then
    for arch in "${arches[@]}"; do
        build_tool "$repo_root/tools/rust" tools pm8011-fwtool "$arch"
        build_tool "$repo_root/driver/vfio" vfio pm8011-vfio "$arch"
    done
fi
if ((with_dkms)); then
    step 'DKMS packages'
    "$repo_root/packaging/build-dkms.sh" --version "$version" --out "$stage" >&2
fi

step 'verifying artifacts and generating checksums'
check_names "$stage"
# The packages are compressed, but they hold only sources from git.
for path in "$repo_root" "${HOME:-}"; do
    [[ -n $path && $path != / ]] || continue
    if leaks=$(grep -rlaF -- "$path/" "$stage"); then
        die "host path '$path' leaked into bundle files: ${leaks//$'\n'/, }"
    fi
done
(
    cd -- "$stage"
    find . -maxdepth 1 -type f ! -name SHA256SUMS -printf '%P\0' | sort -z | xargs -0 sha256sum -- >"$work/SHA256SUMS"
)
mv -- "$work/SHA256SUMS" "$stage/SHA256SUMS"

# The old files go all at once: a file of an earlier build must not pass for a part of this one.
for name in "${artifacts[@]}"; do
    rm -f -- "$out_dir/$name"
done
cp -p -- "$stage"/* "$out_dir/"
(cd -- "$out_dir" && sha256sum --check --strict --quiet SHA256SUMS) || die "$out_dir: checksum verification failed"

step "release bundle $version: $out_dir"
cat -- "$out_dir/SHA256SUMS"
