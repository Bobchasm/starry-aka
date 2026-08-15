#!/usr/bin/env bash
set -Eeuo pipefail

IMAGE='/home/hhhhh/下载/linuximg/Orangepi5plus_1.2.0_ubuntu_jammy_desktop_xfce_linux6.1.43.img'
LOADER='/home/hhhhh/contest/project3136859-381631/tgoskits/docs/rk3588/MiniLoaderAll.bin'
EXPECTED_IMAGE_SIZE='8791261184'
EXPECTED_IMAGE_SHA256='62a1c878f7ebb4efafeeeea4d7e11648d4750f8c8842b0dc1e86f2fb901bc0c7'
EXPECTED_LOADER_SHA256='03f7e1d045d26b23416c514a740d1561ba4fb037f51f035917559d403ca69baf'

die() {
    echo "REFUSE: $*" >&2
    exit 1
}

[[ ${EUID} -eq 0 ]] || die "run with sudo"
[[ -f ${IMAGE} ]] || die "image not found: ${IMAGE}"
[[ -f ${LOADER} ]] || die "loader not found: ${LOADER}"
[[ $(stat -c %s "${IMAGE}") == "${EXPECTED_IMAGE_SIZE}" ]] || \
    die "image size changed"
[[ $(sha256sum "${IMAGE}" | awk '{print $1}') == "${EXPECTED_IMAGE_SHA256}" ]] || \
    die "image SHA-256 mismatch"
[[ $(sha256sum "${LOADER}" | awk '{print $1}') == "${EXPECTED_LOADER_SHA256}" ]] || \
    die "loader SHA-256 mismatch"

devices=$(rkdeveloptool list)
printf '%s\n' "${devices}"
device_count=$(grep -c '^DevNo=' <<<"${devices}" || true)
[[ ${device_count} == 1 ]] || die "expected exactly one Rockchip device, found ${device_count}"
grep -q 'Vid=0x2207,Pid=0x350b' <<<"${devices}" || die "unexpected Rockchip USB identity"
grep -q 'Maskrom' <<<"${devices}" || die "device is not in MaskROM mode"

echo "MASKROM_CONFIRMED"
echo "IMAGE_SHA256=${EXPECTED_IMAGE_SHA256}"
echo "LOADER_SHA256=${EXPECTED_LOADER_SHA256}"

loader_ready=0
flash_info=''
if flash_info=$(rkdeveloptool read-flash-info 2>&1); then
    loader_ready=1
    echo "LOADER_ALREADY_READY"
else
    echo "BOOT_LOADER_START"
    rkdeveloptool boot "${LOADER}"
fi

for _ in $(seq 1 60); do
    [[ ${loader_ready} == 1 ]] && break
    sleep 0.25
    devices=$(rkdeveloptool list 2>/dev/null || true)
    if flash_info=$(rkdeveloptool read-flash-info 2>&1); then
        loader_ready=1
        break
    fi
done
[[ ${loader_ready} == 1 ]] || die "loader started but eMMC flash info remained unreadable"
printf '%s\n' "${devices}"
echo "LOADER_READY"
printf '%s\n' "${flash_info}"

required_sectors=$(( (EXPECTED_IMAGE_SIZE + 511) / 512 ))
flash_sectors=$(awk '/Flash Size: [0-9]+ Sectors/ {print $3; exit}' <<<"${flash_info}")
[[ ${flash_sectors:-} =~ ^[0-9]+$ ]] || die "could not parse current flash capacity"

if (( flash_sectors < required_sectors )); then
    die "loader exposes only ${flash_sectors} sectors (16 MiB SPI NOR), not the eMMC; do not write it. Use scripts/flash-orangepi-emmc.sh with the USB eMMC reader"
fi

[[ ${flash_sectors:-} =~ ^[0-9]+$ ]] || die "could not parse selected flash capacity"
(( flash_sectors >= required_sectors )) || \
    die "selected storage has ${flash_sectors} sectors; image needs ${required_sectors}"
echo "EMMC_CAPACITY_CONFIRMED=${flash_sectors}_sectors"

rkdeveloptool read-chip-info

echo "WRITE_START"
echo "Writing ${EXPECTED_IMAGE_SIZE} bytes to the eMMC from sector 0."
rkdeveloptool write 0 "${IMAGE}"
echo "WRITE_COMPLETE"

echo "PARTITION_TABLE"
rkdeveloptool list-partitions

echo "RESET_START"
rkdeveloptool reset
echo "MASKROM_REFLASH_SUCCESS"
