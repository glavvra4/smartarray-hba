#!/usr/bin/env bash
# Data integrity run on one disk behind a PM8011-HBA controller. It overwrites the disk, so everything that can refuse
# does it before the first write. The state of the controller is saved before and after the run, and the verdict counts
# the errors of fio, the PHY counters, the AER counters and the new lines of the kernel log.
set -euo pipefail
export LC_ALL=C

readonly DRIVER=pm8011_hba
# The offsets of quick-verify.fio are parts of the disk; on a smaller one the last job would not fit.
readonly MIN_BYTES=$((16 * 1024 * 1024 * 1024))
readonly EXIT_FAIL=1 EXIT_REFUSED=2

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
repo_root=$(cd -- "$script_dir/../.." && pwd -P)

device=''
pci=''
mode=quick
out_dir=$repo_root/dist/verify-disk
confirmed=0
runtime=${RUNTIME:-1800}

usage() {
    cat <<'EOF'
Usage: tools/scripts/verify-disk.sh --device <disk> --i-understand-this-destroys-data [options]

Verifies data integrity on a disk attached to a PM8011-HBA controller (fio, verify=crc32c).
DESTROYS ALL DATA ON THE TARGET DISK.

  --device <disk>    whole disk device: /dev/sdX, or preferably /dev/disk/by-id/... (sdX names can change)
  --i-understand-this-destroys-data
                     required safety confirmation; without it the script refuses to run
  --pci <address>    controller PCI address (e.g. 0000:01:00.0); the disk must be behind it.
                     Auto-detected from sysfs if omitted
  --mode <mode>      quick (default) — 512 B, 4 KiB, 128 KiB, 1 MiB blocks at queue depths 1 and 32;
                     soak — mixed workload for RUNTIME seconds (env var, default: 1800)
  --out <dir>        parent directory for the run log directory (default: dist/verify-disk in repo root)
  -h, --help         show this help message

Before writing, the script refuses partitions, the system disk, any disk with a mount point or swap,
members of md, LVM, ZFS, btrfs, or device-mapper, and any disk not behind the pm8011_hba driver.
Requires root and fio; smartctl is optional.

PASS requires zero fio errors, unchanged PHY and AER error counters, and no new kernel log errors.
Exit codes: 0 — PASS, 1 — FAIL, 2 — refused before writing or invalid arguments.

Example: sudo RUNTIME=3600 tools/scripts/verify-disk.sh --device /dev/disk/by-id/ata-TEST --mode soak \
            --i-understand-this-destroys-data
EOF
}

refuse() {
    printf 'verify-disk: REFUSED: %s\nNothing was written to the disk.\n' "$*" >&2
    exit "$EXIT_REFUSED"
}

usage_error() {
    printf 'verify-disk: %s\nHelp: tools/scripts/verify-disk.sh --help\n' "$*" >&2
    exit "$EXIT_REFUSED"
}

note() {
    printf 'verify-disk: %s\n' "$*" >&2
}

while (($# > 0)); do
    case $1 in
        --device | --pci | --mode | --out)
            [[ -n ${2:-} ]] || usage_error "$1 requires a value"
            case $1 in
                --device) device=$2 ;;
                --pci) pci=$2 ;;
                --mode) mode=$2 ;;
                --out) out_dir=$2 ;;
            esac
            shift 2
            ;;
        --i-understand-this-destroys-data)
            confirmed=1
            shift
            ;;
        -h | --help)
            usage
            exit 0
            ;;
        *) usage_error "unknown argument '$1'" ;;
    esac
done

[[ -n $device ]] || usage_error '--device is required'
[[ $mode == quick || $mode == soak ]] || usage_error "invalid mode '$mode': expected quick or soak"
[[ $runtime =~ ^[1-9][0-9]*$ ]] || usage_error "invalid RUNTIME '$runtime': expected a positive integer number of seconds"
[[ -z $pci || $pci =~ ^[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]$ ]] ||
    usage_error "invalid PCI address '$pci': expected lowercase format like 0000:01:00.0"
((confirmed)) ||
    refuse "this run will destroy all data on $device; if intended, pass --i-understand-this-destroys-data"

for tool in lsblk findmnt readlink blkid awk; do
    command -v "$tool" >/dev/null || refuse "required tool '$tool' not found; cannot verify disk safety"
done

# Matches stdin lines whose first whitespace-delimited token equals one of the exact device paths/names in "$1"
# (newline-separated). Uses awk hash-table lookup — no regex matching on device paths.
zfs_mentions_token() {
    awk -v raw_tokens="$1" '
        BEGIN {
            n = split(raw_tokens, arr, "\n")
            for (i = 1; i <= n; i++) {
                if (arr[i] != "") want[arr[i]] = 1
            }
        }
        NF > 0 && ($1 in want) { found = 1; exit 0 }
        END { exit(found ? 0 : 1) }
    '
}

# Refuses unless the device is a whole disk that nothing uses, behind the controller. Sets disk, name, pci, pci_dir and
# identity. It runs twice: the state could change while the first snapshot was taken.
identity=''
check_disk() {
    local sys mounts types signatures holders holder target mount_src mount_disks swap_dev swap_real swap_disks
    local parttypes devnode blkid_rc blkid_type zfs_tokens link_path link_target pools importable addresses driver found
    local -a disk_nodes=()

    disk=$(readlink -e -- "$device") || refuse "device not found: $device"
    [[ -b $disk ]] || refuse "$device is not a block device"
    name=${disk##*/}
    sys=/sys/class/block/$name
    [[ -d $sys ]] || refuse "$sys does not exist; cannot verify disk"
    [[ ! -e $sys/partition ]] || refuse "$disk is a partition; a whole disk is required"
    [[ $(lsblk -dnro TYPE -- "$disk") == disk ]] || refuse "$disk is not a physical disk"
    [[ $(<"$sys/ro") == 0 ]] || refuse "$disk is read-only"
    (($(<"$sys/size") * 512 >= MIN_BYTES)) || refuse "$disk is smaller than $((MIN_BYTES >> 30)) GiB"

    # lsblk before 2.37 has only MOUNTPOINT. Swap is a mount point here too.
    mounts=$(lsblk -nro MOUNTPOINTS -- "$disk" 2>/dev/null) || mounts=$(lsblk -nro MOUNTPOINT -- "$disk") ||
        refuse "lsblk failed to read mount points for $disk"
    [[ ! $mounts =~ [^[:space:]] ]] || refuse "$disk or one of its partitions is mounted: ${mounts//[[:space:]]/ }"

    # Check critical system mount points (/, /boot, /boot/efi, /var). The source of a btrfs subvolume ends with its path
    # in brackets. A mount without a block device has no disk.
    for target in / /boot /boot/efi /var; do
        if [[ $target != / && ! -e $target ]]; then
            continue
        fi
        mount_src=$(findmnt -nro SOURCE --target "$target" 2>/dev/null) || {
            [[ $target == / ]] && refuse 'cannot determine root filesystem device'
            continue
        }
        mount_src=${mount_src%%\[*}
        if [[ -b $mount_src ]]; then
            mount_disks=$(lsblk -snro KNAME -- "$mount_src") ||
                refuse "cannot determine underlying disk for filesystem $target ($mount_src)"
            if grep -qxF -- "$name" <<<"$mount_disks"; then
                refuse "$disk is a system disk ($target)"
            fi
        fi
    done

    # Check active swaps in /proc/swaps directly (including swap on LVM/dm backed by this disk).
    if [[ -r /proc/swaps ]]; then
        while read -r swap_dev _; do
            [[ -n $swap_dev && $swap_dev != Filename ]] || continue
            swap_real=$(readlink -e -- "$swap_dev" 2>/dev/null || true)
            if [[ -b $swap_real ]]; then
                swap_disks=$(lsblk -snro KNAME -- "$swap_real" 2>/dev/null || true)
                if grep -qxF -- "$name" <<<"$swap_disks"; then
                    refuse "$disk is used as swap ($swap_dev)"
                fi
            fi
        done </proc/swaps
    fi

    for holders in "$sys/holders" "$sys/$name"*/holders; do
        [[ -d $holders ]] || continue
        holder=$(ls -A -- "$holders") || refuse "cannot read $holders"
        [[ -z $holder ]] || refuse "$disk is in use by ${holder//$'\n'/, } (md, LVM, or device-mapper)"
    done
    types=$(lsblk -nro TYPE -- "$disk") || refuse "lsblk failed to read partitions for $disk"
    if grep -qvxE 'disk|part' <<<"$types"; then
        refuse "other devices exist on top of $disk: ${types//$'\n'/, }"
    fi

    # Refuse EFI System Partition (GPT c12a7328-... / MBR 0xef) and Linux swap (GPT 0657fd6d-... / MBR 0x82).
    parttypes=$(lsblk -nro PARTTYPE -- "$disk" 2>/dev/null | tr '[:upper:]' '[:lower:]' || true)
    parttypes=$(grep -xE 'c12a7328-f81f-11d2-ba4b-00a0c93ec93b|0657fd6d-a4ab-43c4-84e5-0933c84b4f4f|0xef|0x82' \
        <<<"$parttypes" || true)
    [[ -z $parttypes ]] ||
        refuse "$disk contains a system partition (PARTTYPE: ${parttypes//$'\n'/, })"

    # ZFS has no holders, btrfs shows the mount point on one of its disks only, and an array may be stopped.
    signatures=$(lsblk -nro FSTYPE -- "$disk") || refuse "lsblk failed to read filesystem signatures for $disk"
    signatures=$(grep -E '_member$|^(btrfs|crypto_LUKS|bcache|bcachefs|drbd|ceph_bluestore|swap)$' <<<"$signatures" || true)
    [[ -z $signatures ]] ||
        refuse "$disk has signature(s) ${signatures//$'\n'/, }; if the disk is truly empty, clear them with: wipefs -a"

    mapfile -t disk_nodes < <(lsblk -nrpo NAME -- "$disk") || refuse "lsblk failed to list device nodes for $disk"

    # Direct superblock probe on the whole disk and every partition, bypassing any stale udev cache.
    if ((EUID == 0)); then
        for devnode in "${disk_nodes[@]}"; do
            [[ -n $devnode ]] || continue
            blkid_rc=0
            blkid_type=$(blkid -p -o value -s TYPE -- "$devnode" 2>/dev/null) || blkid_rc=$?
            if ((blkid_rc != 0 && blkid_rc != 2)); then
                refuse "blkid -p failed to probe $devnode (exit code $blkid_rc)"
            fi
            [[ -z $blkid_type ]] ||
                refuse "signature detected on $devnode (blkid -p): ${blkid_type//$'\n'/, }; if the disk is truly empty, clear it with: wipefs -a"
        done
    fi

    # Build exact token set for ZFS checks: canonical paths, basenames and /dev/disk/by-* symlinks for disk + partitions.
    zfs_tokens=''
    for devnode in "${disk_nodes[@]}"; do
        [[ -n $devnode ]] || continue
        zfs_tokens+="$devnode"$'\n'"${devnode##*/}"$'\n'
    done
    if [[ -d /dev/disk ]]; then
        for link_path in /dev/disk/*/*; do
            [[ -L $link_path ]] || continue
            link_target=$(readlink -e -- "$link_path" 2>/dev/null || true)
            for devnode in "${disk_nodes[@]}"; do
                if [[ -n $link_target && $link_target == "$devnode" ]]; then
                    zfs_tokens+="$link_path"$'\n'"${link_path##*/}"$'\n'
                    break
                fi
            done
        done
    fi
    if [[ -e /sys/module/zfs ]] && command -v zpool >/dev/null; then
        pools=$(zpool status -LP 2>/dev/null) || refuse 'zfs module is loaded, but zpool status failed'
        if zfs_mentions_token "$zfs_tokens" <<<"$pools"; then
            refuse "$disk belongs to a ZFS pool"
        fi
    fi
    if ((EUID == 0)) && command -v zpool >/dev/null; then
        importable=$(zpool import 2>/dev/null || true)
        if [[ -n $importable ]] && zfs_mentions_token "$zfs_tokens" <<<"$importable"; then
            refuse "$disk belongs to an exported ZFS pool (zpool import)"
        fi
    fi

    # The path of the disk in sysfs goes through all its bridges; the last address is the controller.
    addresses=$(readlink -e -- "$sys/device" | grep -oE '[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]') ||
        refuse "$disk is not attached to a PCI device"
    addresses=${addresses##*$'\n'}
    [[ -z $pci || $pci == "$addresses" ]] || refuse "$disk is attached to $addresses, not $pci"
    pci=$addresses
    pci_dir=/sys/bus/pci/devices/$pci
    driver=$(readlink -e -- "$pci_dir/driver") || refuse "controller $pci has no bound driver"
    [[ ${driver##*/} == "$DRIVER" ]] || refuse "controller $pci is bound to ${driver##*/}, expected $DRIVER"

    # After a hot swap the same name may be another disk; diskseq (Linux 5.15) is unique until the next boot.
    found="$disk $(<"$sys/dev") $(cat -- "$sys/diskseq" 2>/dev/null || true)"
    [[ -z $identity || $identity == "$found" ]] || refuse "$device changed to a different disk during preparation"
    identity=$found
}

check_disk
((EUID == 0)) || refuse 'root privileges are required'
for tool in fio dmesg; do
    command -v "$tool" >/dev/null || refuse "required tool '$tool' not found"
done
profile=$script_dir/fio/$mode-verify.fio
[[ -r $profile ]] || refuse "fio profile not readable: $profile"

started=$(date -u +%Y%m%dT%H%M%SZ)
log_dir=$out_dir/$started-$name-$mode
mkdir -p -- "$out_dir"
mkdir -- "$log_dir" || refuse "log directory already exists: $log_dir"
log_dir=$(cd -- "$log_dir" && pwd -P)

# snapshot <directory>: what the disk and the controller say about themselves. A file that cannot be read is absent.
snapshot() {
    local dir=$1 attr
    mkdir -- "$dir"
    for attr in board fw_version asic_rev state heartbeat last_error capabilities fw_dma_mask_bits phy_info \
        aer_dev_correctable aer_dev_nonfatal aer_dev_fatal; do
        [[ -e $pci_dir/$attr ]] || continue
        if ! cat -- "$pci_dir/$attr" >"$dir/$attr" 2>/dev/null; then
            rm -f -- "$dir/$attr"
            note "failed to read $pci_dir/$attr"
        fi
    done
    lsblk -o NAME,SIZE,TYPE,MODEL,SERIAL,TRAN,FSTYPE,MOUNTPOINT >"$dir/lsblk" 2>&1 || true
    if command -v smartctl >/dev/null; then
        # The exit code is a set of flags, also about old errors of the disk.
        smartctl -a "$disk" >"$dir/smartctl" 2>&1 || true
    fi
}

# Succeeds if the counter of the firmware grows. The protocol promises a step at least every second.
is_alive() {
    local first second
    first=$(cat -- "$pci_dir/heartbeat" 2>/dev/null) || return 1
    sleep 3
    second=$(cat -- "$pci_dir/heartbeat" 2>/dev/null) || return 1
    [[ $first != "$second" ]]
}

note "log directory: $log_dir"
command -v smartctl >/dev/null || note 'smartctl not found; SMART data will be omitted'
{
    printf 'started=%s\n' "$started"
    printf 'kernel=%s\n' "$(uname -r)"
    # Under sudo the repository belongs to another user, and the script may also run from a copy without git.
    printf 'commit=%s\n' "$(git -c safe.directory="$repo_root" -C "$repo_root" rev-parse HEAD 2>/dev/null || echo unknown)"
    printf 'fio=%s\n' "$(fio --version)"
    printf 'device=%s\ndisk=%s\npci=%s\nmode=%s\n' "$device" "$disk" "$pci" "$mode"
    if [[ $mode == soak ]]; then
        printf 'runtime=%s\n' "$runtime"
    fi
} >"$log_dir/run-info"
snapshot "$log_dir/before"
[[ -s $log_dir/before/phy_info ]] || refuse "failed to read PHY counters: $pci_dir/phy_info"
is_alive || refuse "controller $pci firmware is not responding: heartbeat is not advancing"
[[ -e $log_dir/before/aer_dev_correctable ]] ||
    note 'AER counters are unavailable (OS does not own AER); PCIe errors will only appear in kernel log'

# The mark in the kernel log divides the old lines from the new ones. If it is gone at the end, lines were lost.
marker="verify-disk-start-$started-$$"
{ printf '<5>%s\n' "$marker" >/dev/kmsg; } 2>/dev/null || refuse 'failed to write marker to /dev/kmsg'
dmesg -x >"$log_dir/before/dmesg" || refuse 'failed to read kernel log'
grep -qF -- "$marker" "$log_dir/before/dmesg" || refuse 'marker not found in kernel log (printk.devkmsg=off?)'

block_size=$(<"/sys/class/block/$name/queue/logical_block_size")
small_bs=512
if ((block_size > 512)); then
    small_bs=$block_size
    note "disk logical block size is $block_size B: using $small_bs B instead of 512 B blocks"
fi
seed=$(od -An -N4 -tu4 /dev/urandom)
seed=${seed//[[:space:]]/}
printf 'small_bs=%s\nseed=%s\n' "$small_bs" "$seed" >>"$log_dir/run-info"

check_disk

fio_pid=''
interrupted=0
on_signal() {
    interrupted=1
    if [[ -n $fio_pid ]]; then
        kill -TERM "$fio_pid" 2>/dev/null || true
    fi
}
trap on_signal INT TERM

note "starting write pass on $disk (mode: $mode)"
# fio leaves the blocks that do not match (verify_dump) in its working directory.
(
    cd -- "$log_dir"
    export FILENAME=$disk SMALL_BS=$small_bs SEED=$seed RUNTIME=$runtime
    exec fio --output="$log_dir/fio.log" "$profile" 2>"$log_dir/fio.stderr"
) &
fio_pid=$!
fio_status=0
wait "$fio_pid" || fio_status=$?
# A signal ends the first wait before fio has stopped.
while kill -0 "$fio_pid" 2>/dev/null; do
    fio_status=0
    wait "$fio_pid" || fio_status=$?
done
fio_pid=''

# The last messages of the kernel may come after the last command.
sleep 3
snapshot "$log_dir/after"

failures=()
fail() {
    failures+=("$*")
}

((interrupted == 0)) || fail 'run was interrupted'

((fio_status == 0)) || fail "fio exited with status $fio_status"
touch -- "$log_dir/fio.log" "$log_dir/fio.stderr"
if grep -hE '(^|[^_])verify:|verify failed|err= *-?[1-9]' "$log_dir/fio.log" "$log_dir/fio.stderr" >"$log_dir/fio.errors"; then
    fail "fio reported errors: see fio.errors"
fi
jobs_wanted=$(grep -E '^\[' "$profile" | grep -cvxF '[global]' || true)
jobs_clean=$(grep -cE '\): err= *0:' "$log_dir/fio.log" || true)
((jobs_wanted > 0 && jobs_clean == jobs_wanted)) ||
    fail "clean fio jobs: $jobs_clean of $jobs_wanted"

if [[ -s $log_dir/after/phy_info ]]; then
    # Columns: phy link rate protocol sas_address invalid_dword disparity loss_of_sync reset_failed. A counter that went
    # down means that the controller was restarted.
    awk '
        FNR == 1 { file++; next }
        file == 1 { for (i = 2; i <= 9; i++) before[$1, i] = $i; rows++; next }
        {
            seen++
            if (before[$1, 2] == "up")
                for (i = 2; i <= 5; i++)
                    if ($i != before[$1, i]) printf "PHY %s: %s -> %s\n", $1, before[$1, i], $i
            for (i = 6; i <= 9; i++)
                if ($i != before[$1, i]) printf "PHY %s: %s %s -> %s\n", $1, title[i], before[$1, i], $i
        }
        BEGIN { title[6] = "invalid_dword"; title[7] = "disparity"; title[8] = "loss_of_sync"; title[9] = "reset_failed" }
        END { if (!rows || rows != seen) printf "PHY: %d rows before, %d after\n", rows, seen }
    ' "$log_dir/before/phy_info" "$log_dir/after/phy_info" >"$log_dir/phy.changes" ||
        fail 'failed to compare PHY counters'
    [[ ! -s $log_dir/phy.changes ]] || fail 'PHY error counters or link state changed: see phy.changes'
else
    fail "failed to read PHY counters after run: $pci_dir/phy_info"
fi

for attr in aer_dev_correctable aer_dev_nonfatal aer_dev_fatal; do
    [[ -e $log_dir/before/$attr ]] || continue
    cmp -s -- "$log_dir/before/$attr" "$log_dir/after/$attr" || fail "$attr counters changed"
done
cmp -s -- "$log_dir/before/state" "$log_dir/after/state" || fail 'controller state changed: see state'
is_alive || fail 'controller firmware is not responding: heartbeat is not advancing'

if dmesg -x >"$log_dir/after/dmesg" && grep -qF -- "$marker" "$log_dir/after/dmesg"; then
    awk -v marker="$marker" 'found { print } index($0, marker) { found = 1 }' "$log_dir/after/dmesg" \
        >"$log_dir/dmesg.new"
    # The kernel reports a hung task as "blocked for more than N seconds". A line of the driver is an error from the
    # level warn up: at the level info it tells about found disks and the microcode.
    kernel_errors='Oops|\bBUG\b|WARNING|KASAN|DMA-API|DMAR|AMD-Vi|\bAER\b|hung task|blocked for more than'
    grep -E "$kernel_errors|$DRIVER" "$log_dir/dmesg.new" >"$log_dir/dmesg.filtered" || true
    grep -E "$kernel_errors|^[a-z0-9]+ *:(emerg|alert|crit|err|warn) *:.*$DRIVER" "$log_dir/dmesg.filtered" \
        >"$log_dir/dmesg.errors" || true
    [[ ! -s $log_dir/dmesg.errors ]] || fail 'new errors found in kernel log: see dmesg.errors'
else
    fail 'kernel log is incomplete: start marker was evicted or log could not be read'
fi

{
    if ((${#failures[@]} == 0)); then
        printf 'PASS\n'
    else
        printf 'FAIL\n'
        printf -- '- %s\n' "${failures[@]}"
    fi
    printf 'Disk %s, controller %s, mode %s\nLog: %s\n' "$disk" "$pci" "$mode" "$log_dir"
} | tee -- "$log_dir/result"

((${#failures[@]} == 0)) || exit "$EXIT_FAIL"
