#!/usr/bin/env bash
set -Eeuo pipefail

TARGET=/dev/sda
EXPECTED_SIZE=31272730624
EXPECTED_MODEL='USB Flash Disk'
EXPECTED_ROOT_UUID='ca1756ae-fb89-419b-86d9-f138892010b4'
BACKUP="/tmp/orangepi-emmc-gpt-before-repair-$(date +%Y%m%d-%H%M%S).bin"

die() {
    echo "REFUSE: $*" >&2
    exit 1
}

run_fsck() {
    local name=$1
    shift
    set +e
    "$@"
    local status=$?
    set -e
    case "$status" in
        0|1|2)
            echo "$name accepted exit status: $status"
            ;;
        *)
            die "$name failed with exit status $status"
            ;;
    esac
}

[[ ${EUID} -eq 0 ]] || die "run with sudo"
[[ -b ${TARGET} ]] || die "${TARGET} is not a block device"

target_type=$(lsblk -dnro TYPE "${TARGET}")
target_transport=$(lsblk -dnro TRAN "${TARGET}")
target_removable=$(lsblk -dnro RM "${TARGET}")
target_size=$(blockdev --getsize64 "${TARGET}")
target_model=$(lsblk -dn -o MODEL "${TARGET}" | sed 's/[[:space:]]*$//')
root_source=$(findmnt -n -o SOURCE /)
root_parent=$(lsblk -dnro PKNAME "${root_source}" 2>/dev/null | head -n 1 || true)

[[ ${target_type} == disk ]] || die "${TARGET} is not a whole disk"
[[ ${target_transport} == usb ]] || die "${TARGET} is not connected through USB"
[[ ${target_removable} == 1 ]] || die "${TARGET} is not removable"
[[ ${target_size} == "${EXPECTED_SIZE}" ]] || \
    die "unexpected size ${target_size}; expected ${EXPECTED_SIZE}"
[[ ${target_model} == "${EXPECTED_MODEL}" ]] || \
    die "unexpected model '${target_model}'; expected '${EXPECTED_MODEL}'"
[[ ${root_source} != "${TARGET}" && ${root_source} != "${TARGET}"* ]] || \
    die "${TARGET} backs the running root filesystem"
[[ ${root_parent:-} != "$(basename "${TARGET}")" ]] || \
    die "${TARGET} is the parent of the running root filesystem"

echo "TARGET_CONFIRMED"
lsblk -b -o NAME,PATH,TRAN,RM,SIZE,MODEL,TYPE,FSTYPE,UUID,PARTUUID,MOUNTPOINTS \
    "${TARGET}"

while read -r partition; do
    [[ -n ${partition} ]] || continue
    umount "${partition}" 2>/dev/null || true
done < <(lsblk -lnpo NAME,TYPE "${TARGET}" | awk '$2 == "part" {print $1}')

if findmnt -rn -S "${TARGET}" >/dev/null; then
    die "${TARGET} is mounted"
fi

echo "GPT_PREFLIGHT"
set +e
table=$(sgdisk -p "${TARGET}" 2>&1)
table_status=$?
set -e
printf '%s\n' "${table}"
echo "sgdisk preflight exit status: ${table_status}"
grep -Eq '^[[:space:]]*1[[:space:]]+[0-9]+' <<<"${table}" || \
    die "backup GPT does not expose partition 1"
grep -Eq '^[[:space:]]*2[[:space:]]+[0-9]+' <<<"${table}" || \
    die "backup GPT does not expose partition 2"

sgdisk --backup="${BACKUP}" "${TARGET}"
[[ -s ${BACKUP} ]] || die "failed to save GPT backup"
echo "GPT_BACKUP=${BACKUP}"

# sgdisk loads the valid backup structures when the main GPT is invalid.
# Moving the secondary header forces both main and backup GPT structures to be
# rewritten consistently without changing partition start/end LBAs.
sgdisk --move-second-header "${TARGET}"
sync
blockdev --flushbufs "${TARGET}"
partprobe "${TARGET}"
udevadm settle

for _ in $(seq 1 20); do
    [[ -b ${TARGET}1 && -b ${TARGET}2 ]] && break
    udevadm settle
    sleep 0.25
done
[[ -b ${TARGET}1 ]] || die "${TARGET}1 did not appear after GPT repair"
[[ -b ${TARGET}2 ]] || die "${TARGET}2 did not appear after GPT repair"

umount "${TARGET}1" 2>/dev/null || true
umount "${TARGET}2" 2>/dev/null || true

echo "GPT_VERIFY"
sgdisk -v "${TARGET}"

echo "FILESYSTEM_REPAIR"
run_fsck fsck.vfat fsck.vfat -a "${TARGET}1"
run_fsck e2fsck e2fsck -f -y "${TARGET}2"

root_uuid=$(blkid -s UUID -o value "${TARGET}2")
[[ -n ${root_uuid} ]] || die "root partition has no filesystem UUID"
if [[ ${root_uuid} != "${EXPECTED_ROOT_UUID}" ]]; then
    die "root UUID is ${root_uuid}; boot configuration expects ${EXPECTED_ROOT_UUID}"
fi

verify_dir=$(mktemp -d /tmp/orangepi-emmc-repair-verify.XXXXXX)
cleanup() {
    umount "${verify_dir}/boot" 2>/dev/null || true
    umount "${verify_dir}/root" 2>/dev/null || true
    rmdir "${verify_dir}/boot" "${verify_dir}/root" "${verify_dir}" 2>/dev/null || true
}
trap cleanup EXIT
mkdir -p "${verify_dir}/boot" "${verify_dir}/root"
mount -o ro "${TARGET}1" "${verify_dir}/boot"
mount -o ro,noload "${TARGET}2" "${verify_dir}/root"
[[ -s "${verify_dir}/root/etc/os-release" ]] || die "rootfs lacks /etc/os-release"
[[ -e "${verify_dir}/root/sbin/init" ]] || die "rootfs lacks /sbin/init"
[[ -s "${verify_dir}/boot/orangepiEnv.txt" ]] || die "boot partition lacks orangepiEnv.txt"

echo "ORANGEPI_ENV"
sed -n '1,80p' "${verify_dir}/boot/orangepiEnv.txt"
echo "ROOT_OS_RELEASE"
sed -n '1,20p' "${verify_dir}/root/etc/os-release"

cleanup
trap - EXIT
sync
blockdev --flushbufs "${TARGET}"

echo "FINAL_LAYOUT"
lsblk -b -o NAME,PATH,TRAN,RM,SIZE,MODEL,TYPE,FSTYPE,UUID,PARTUUID,MOUNTPOINTS \
    "${TARGET}"
echo "REPAIR_SUCCESS"
