#!/usr/bin/env bash
set -Eeuo pipefail

IMAGE='/home/hhhhh/下载/linuximg/Orangepi5plus_1.2.0_ubuntu_jammy_desktop_xfce_linux6.1.43.img'
EXPECTED_IMAGE_SHA256='62a1c878f7ebb4efafeeeea4d7e11648d4750f8c8842b0dc1e86f2fb901bc0c7'
EXPECTED_TARGET_SIZE='31272730624'
EXPECTED_ROOT_UUID='ca1756ae-fb89-419b-86d9-f138892010b4'

die() {
    echo "REFUSE: $*" >&2
    exit 1
}

[[ ${EUID} -eq 0 ]] || die "run this script with sudo"
[[ -f ${IMAGE} ]] || die "image not found: ${IMAGE}"

# Select only a whole, removable USB disk whose byte size exactly matches the
# eMMC module previously identified in this recovery session. Refuse if the
# match is ambiguous instead of guessing a /dev/sdX name.
mapfile -t target_candidates < <(
    lsblk -bdnpo NAME,TRAN,RM,SIZE,TYPE | \
        awk -v size="${EXPECTED_TARGET_SIZE}" \
            '$2 == "usb" && $3 == 1 && $4 == size && $5 == "disk" {print $1}'
)
[[ ${#target_candidates[@]} == 1 ]] || \
    die "expected exactly one removable USB disk of ${EXPECTED_TARGET_SIZE} bytes; found ${#target_candidates[@]}"
TARGET=${target_candidates[0]}
[[ -b ${TARGET} ]] || die "target is not a block device: ${TARGET}"

root_source=$(findmnt -n -o SOURCE /)
root_parent=$(lsblk -dnro PKNAME "${root_source}" 2>/dev/null | head -n 1 || true)
target_name=$(basename "${TARGET}")
target_type=$(lsblk -dnro TYPE "${TARGET}")
target_transport=$(lsblk -dnro TRAN "${TARGET}")
target_removable=$(lsblk -dnro RM "${TARGET}")
target_size=$(blockdev --getsize64 "${TARGET}")
target_model=$(lsblk -dnro MODEL "${TARGET}" | sed 's/[[:space:]]*$//')
image_size=$(stat -c %s "${IMAGE}")

[[ ${target_type} == disk ]] || die "${TARGET} is not a whole disk"
[[ ${target_transport} == usb ]] || die "${TARGET} is not connected through USB"
[[ ${target_removable} == 1 ]] || die "${TARGET} is not marked removable"
[[ ${target_size} == "${EXPECTED_TARGET_SIZE}" ]] || \
    die "unexpected target size ${target_size}; expected ${EXPECTED_TARGET_SIZE}"
[[ ${target_size} -ge ${image_size} ]] || die "image is larger than target"
[[ ${root_source} != "${TARGET}" && ${root_source} != "${TARGET}"* ]] || \
    die "${TARGET} backs the running root filesystem"
[[ -z ${root_parent} || ${root_parent} != "${target_name}" ]] || \
    die "${TARGET} is the parent disk of the running root filesystem"

actual_sha256=$(sha256sum "${IMAGE}" | awk '{print $1}')
[[ ${actual_sha256} == "${EXPECTED_IMAGE_SHA256}" ]] || \
    die "image SHA-256 changed: ${actual_sha256}"
sgdisk -v "${IMAGE}"

echo "SAFETY_OK"
echo "  running root : ${root_source} (parent ${root_parent:-unknown})"
echo "  image        : ${IMAGE}"
echo "  image bytes  : ${image_size}"
echo "  image sha256 : ${actual_sha256}"
echo "  target       : ${TARGET}"
echo "  target model : ${target_model}"
echo "  target bytes : ${target_size}"
echo "WARNING: all existing data on ${TARGET} will be overwritten."

while read -r partition; do
    [[ -n ${partition} ]] || continue
    umount "${partition}" 2>/dev/null || true
done < <(lsblk -lnpo NAME,TYPE "${TARGET}" | awk '$2 == "part" {print $1}')

while read -r partition; do
    [[ -n ${partition} ]] || continue
    if findmnt -rn -S "${partition}" >/dev/null; then
        die "partition is still mounted: ${partition}"
    fi
done < <(lsblk -lnpo NAME,TYPE "${TARGET}" | awk '$2 == "part" {print $1}')

echo "WRITE_START"
dd if="${IMAGE}" of="${TARGET}" bs=16M status=progress conv=fsync
sync
blockdev --flushbufs "${TARGET}"
echo "WRITE_COMPLETE"

echo "VERIFY_START"
cmp -n "${image_size}" "${IMAGE}" "${TARGET}"
echo "BYTE_VERIFY_OK"

# The source image is smaller than the physical eMMC. Relocate the backup GPT
# to the real end of the device and rewrite both GPT headers consistently.
echo "GPT_RELOCATE_START"
sgdisk --move-second-header "${TARGET}"
sync
blockdev --flushbufs "${TARGET}"
sgdisk -v "${TARGET}"
echo "GPT_VERIFY_OK"

partprobe "${TARGET}" || true
udevadm settle

# Desktop automounters may mount the freshly discovered partitions. Unmount
# them again before performing read-only filesystem checks.
for partition in "${TARGET}1" "${TARGET}2"; do
    umount "${partition}" 2>/dev/null || true
done

echo "FILESYSTEM_VERIFY_START"
fsck.vfat -n "${TARGET}1"
e2fsck -fn "${TARGET}2"

actual_root_uuid=$(blkid -s UUID -o value "${TARGET}2")
[[ ${actual_root_uuid} == "${EXPECTED_ROOT_UUID}" ]] || \
    die "unexpected root UUID ${actual_root_uuid}; expected ${EXPECTED_ROOT_UUID}"
echo "ROOT_UUID_OK=${actual_root_uuid}"

verify_dir=$(mktemp -d /tmp/orangepi-emmc-verify.XXXXXX)
mkdir -p "${verify_dir}/boot" "${verify_dir}/root"
cleanup_verify_mounts() {
    umount "${verify_dir}/boot" 2>/dev/null || true
    umount "${verify_dir}/root" 2>/dev/null || true
    rmdir "${verify_dir}/boot" "${verify_dir}/root" "${verify_dir}" 2>/dev/null || true
}
trap cleanup_verify_mounts EXIT

mount -o ro "${TARGET}1" "${verify_dir}/boot"
mount -o ro,noload "${TARGET}2" "${verify_dir}/root"
[[ -s "${verify_dir}/root/etc/os-release" ]] || die "root filesystem lacks /etc/os-release"
[[ -e "${verify_dir}/root/sbin/init" ]] || die "root filesystem lacks /sbin/init"
if ! find "${verify_dir}/boot" -maxdepth 3 -type f -print -quit | grep -q .; then
    die "boot partition contains no files"
fi
echo "BOOT_FILES"
find "${verify_dir}/boot" -maxdepth 2 -type f -printf '  %P\n' | sort | head -n 40
echo "ROOT_OS_RELEASE"
sed -n '1,20p' "${verify_dir}/root/etc/os-release"
cleanup_verify_mounts
trap - EXIT
echo "FILESYSTEM_VERIFY_OK"

echo "FINAL_LAYOUT"
lsblk -b -o NAME,PATH,TRAN,RM,SIZE,TYPE,FSTYPE,LABEL,UUID,PARTUUID,MOUNTPOINTS "${TARGET}"
echo "FLASH_SUCCESS"

sync
blockdev --flushbufs "${TARGET}"
echo "POWER_OFF_READER"
udisksctl power-off -b "${TARGET}"
echo "READER_POWERED_OFF_SAFE_TO_REMOVE"
