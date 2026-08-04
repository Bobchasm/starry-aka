#!/bin/bash
# Build and install script for aka-rk3588.
# On the board, it builds natively and installs tennis + tennis.conf into APP_DIR.
# On a PC, it still supports cross-compilation but skips installation.
#
# Usage:
#   ./build_rk3588.sh          # INFO logs
#   ./build_rk3588.sh DEBUG    # DEBUG logs
#   ./build_rk3588.sh WARN     # WARN logs

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
YOLOV8_ROOT="${YOLOV8_ROOT:-${SCRIPT_DIR}/../yolov8}"
APP_DIR="${APP_DIR:-/home/orangepi/starry/app}"

# ── Defaults ──────────────────────────────────────────────────────────────────
BUILD_TYPE="${BUILD_TYPE:-Release}"
LOG_LEVEL="${1:-INFO}"
GCC_COMPILER=${GCC_COMPILER:-aarch64-linux-gnu}
CLEAN=ON

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    echo "Usage: $0 [DEBUG|INFO|WARN|ERROR]"
    echo ""
    echo "Log levels:"
    echo "  DEBUG  show detailed frame/detection logs"
    echo "  INFO   show normal startup and test progress logs"
    echo "  WARN   show warnings and errors only"
    echo "  ERROR  show errors only"
    exit 0
fi

if [ $# -gt 1 ]; then
    echo "Usage: $0 [DEBUG|INFO|WARN|ERROR]"
    exit 1
fi

case "${LOG_LEVEL}" in
    DEBUG|INFO|WARN|ERROR) ;;
    *)
        echo "ERROR: invalid log level: ${LOG_LEVEL}"
        echo "Usage: $0 [DEBUG|INFO|WARN|ERROR]"
        exit 1
        ;;
esac

if [ ! -d "${YOLOV8_ROOT}/utils" ] || [ ! -d "${YOLOV8_ROOT}/examples/yolov8/cpp" ]; then
    echo "ERROR: YOLOV8_ROOT is not a valid rknn_model_zoo/yolov8 tree: ${YOLOV8_ROOT}"
    echo "Expected default layout:"
    echo "  /home/orangepi/starry/aka-rk3588"
    echo "  /home/orangepi/starry/yolov8"
    exit 1
fi

# ── Auto-detect native vs cross build ────────────────────────────────────────
ARCH=$(uname -m)
if [ "${ARCH}" = "aarch64" ]; then
    echo "  MODE       : native (running on board)"
    NATIVE=ON
    CC=gcc
    CXX=g++
else
    echo "  MODE       : cross-compile"
    NATIVE=OFF
    CC="${GCC_COMPILER}-gcc"
    CXX="${GCC_COMPILER}-g++"
fi

if ! command -v "${CXX}" >/dev/null 2>&1; then
    echo "ERROR: ${CXX} not found."
    if [ "${NATIVE}" = "OFF" ]; then
        echo "Install: sudo apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu"
    fi
    exit 1
fi

echo "=== aka-rk3588 build ==="
echo "  BUILD_TYPE : ${BUILD_TYPE}"
echo "  LOG_LEVEL  : ${LOG_LEVEL}"
echo "  YOLOV8_ROOT: ${YOLOV8_ROOT}"
echo "  APP_DIR    : ${APP_DIR}"
echo "  CLEAN      : ${CLEAN}"
echo "  CXX        : ${CXX}"
echo ""

BUILD_DIR="${SCRIPT_DIR}/build"
if [ "${CLEAN}" = "ON" ]; then
    rm -rf "${BUILD_DIR}"
fi
mkdir -p "${BUILD_DIR}"

cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    -DCMAKE_C_COMPILER="${CC}" \
    -DCMAKE_CXX_COMPILER="${CXX}" \
    -DLOG_LEVEL="${LOG_LEVEL}" \
    -DYOLOV8_ROOT="${YOLOV8_ROOT}" \
    -DTARGET_SOC=rk3588 \
    -DNATIVE_BUILD="${NATIVE}"

cmake --build "${BUILD_DIR}" -- -j"$(nproc)"

echo ""
echo "=== Build done: ${BUILD_DIR}/tennis ==="

if [ "${NATIVE}" = "ON" ]; then
    echo "=== Install to ${APP_DIR} ==="
    install -d -m 0755 "${APP_DIR}"
    install -m 0755 "${BUILD_DIR}/tennis" "${APP_DIR}/tennis"
    install -m 0644 "${SCRIPT_DIR}/tennis.conf" "${APP_DIR}/tennis.conf"
    echo "=== Installed ==="
    echo "  ${APP_DIR}/tennis"
    echo "  ${APP_DIR}/tennis.conf"
else
    echo "=== Cross build done; installation skipped on non-aarch64 host ==="
fi
