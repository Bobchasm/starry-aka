#!/usr/bin/env bash
set -Eeuo pipefail

LOADER='/home/hhhhh/contest/project3136859-381631/tgoskits/docs/rk3588/MiniLoaderAll.bin'
EXPECTED_LOADER_SHA256='03f7e1d045d26b23416c514a740d1561ba4fb037f51f035917559d403ca69baf'
EXPECTED_SPI_SECTORS='32768'
EXPECTED_SPI_BYTES='16777216'
BACKUP_DIR='/home/hhhhh/contest/project3136859-381631/recovery-backups'

die() {
    echo "REFUSE: $*" >&2
    exit 1
}

[[ ${EUID} -eq 0 ]] || die "run with sudo"
[[ -f ${LOADER} ]] || die "loader not found: ${LOADER}"
[[ $(sha256sum "${LOADER}" | awk '{print $1}') == "${EXPECTED_LOADER_SHA256}" ]] || \
    die "loader SHA-256 mismatch"

devices=$(rkdeveloptool list)
printf '%s\n' "${devices}"
device_count=$(grep -c '^DevNo=' <<<"${devices}" || true)
[[ ${device_count} == 1 ]] || \
    die "expected exactly one Rockchip device, found ${device_count}"
grep -q 'Vid=0x2207,Pid=0x350b' <<<"${devices}" || \
    die "unexpected Rockchip USB identity"
grep -qi 'Maskrom' <<<"${devices}" || \
    die "device is not in MaskROM mode"
echo "MASKROM_CONFIRMED"

flash_info=''
if flash_info=$(rkdeveloptool read-flash-info 2>&1); then
    echo "LOADER_ALREADY_READY"
else
    echo "BOOT_LOADER_START"
    rkdeveloptool boot "${LOADER}"
    for _ in $(seq 1 60); do
        sleep 0.25
        if flash_info=$(rkdeveloptool read-flash-info 2>&1); then
            break
        fi
    done
fi
[[ -n ${flash_info} ]] || die "loader started but flash info is unreadable"
printf '%s\n' "${flash_info}"

flash_sectors=$(awk '/Flash Size: [0-9]+ Sectors/ {print $3; exit}' \
    <<<"${flash_info}")
flash_megabytes=$(awk '/Flash Size: [0-9]+ MB/ {print $3; exit}' \
    <<<"${flash_info}")
[[ ${flash_sectors:-} == "${EXPECTED_SPI_SECTORS}" ]] || \
    die "selected storage has ${flash_sectors:-unknown} sectors, not the expected 16 MiB SPI NOR"
[[ ${flash_megabytes:-} == 16 ]] || \
    die "selected storage reports ${flash_megabytes:-unknown} MB, not 16 MB"
echo "SPI_CAPACITY_CONFIRMED=${flash_sectors}_sectors"

install -d -m 0755 "${BACKUP_DIR}"
backup="${BACKUP_DIR}/orangepi-spi-before-clear-$(date +%Y%m%d-%H%M%S).bin"
echo "SPI_BACKUP_START=${backup}"
rkdeveloptool read 0 "${EXPECTED_SPI_BYTES}" "${backup}"
[[ -f ${backup} ]] || die "SPI backup was not created"
[[ $(stat -c %s "${backup}") == "${EXPECTED_SPI_BYTES}" ]] || \
    die "SPI backup has the wrong size"
backup_sha256=$(sha256sum "${backup}" | awk '{print $1}')
echo "SPI_BACKUP_OK=${backup}"
echo "SPI_BACKUP_SHA256=${backup_sha256}"

echo "SPI_ERASE_START"
rkdeveloptool erase-flash
echo "SPI_ERASE_COMPLETE"

# Some loader versions disconnect immediately after an erase. Reset if the
# device is still available; otherwise the next cold power cycle is sufficient.
if rkdeveloptool list 2>/dev/null | grep -q '^DevNo='; then
    rkdeveloptool reset || true
fi
echo "SPI_CLEAR_SUCCESS"
echo "Disconnect Type-C and board power, release MaskROM, then cold-boot from eMMC."
