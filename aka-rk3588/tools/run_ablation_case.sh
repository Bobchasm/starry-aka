#!/usr/bin/env bash
set -euo pipefail

APP_DIR="${APP_DIR:-/home/orangepi/starry/app}"
LD_DIR="${LD_DIR:-$APP_DIR/runtime_lib}"
RESULT_DIR="${RESULT_DIR:-$APP_DIR/result}"
MODEL="${MODEL:-tennis.rknn}"
IMAGE="${IMAGE:-test-images/sample.jpg}"
UVC_INDEX="${UVC_INDEX:-0}"
MOTOR_UART="${MOTOR_UART:-/dev/ttyS6}"
ARM_UART="${ARM_UART:-/dev/ttyS3}"
WARMUP="${WARMUP:-5}"
REPEAT="${REPEAT:-50}"
TIMEOUT_MS="${TIMEOUT_MS:-500}"
MODE="${MODE:-observe}"
REQUIRE_BALL="${REQUIRE_BALL:-on}"
OUTPUT_MODE="${OUTPUT_MODE:-fp32}"

case_name="${1:-}"
if [ -z "$case_name" ]; then
  cat <<'USAGE'
Usage:
  run_ablation_case.sh CASE

Cases:
  baseline-auto
  npu0
  rr-auto
  rr-npu0
  rr-npu012
  aggressive
  aggressive-npu012
  image-auto
  image-npu0
  image-npu012

Environment:
  APP_DIR=/home/orangepi/starry/app
  MODE=observe|drive
  REPEAT=50
  REQUIRE_BALL=on|off
  OUTPUT_MODE=fp32|fp16|auto
USAGE
  exit 2
fi

perf_mode="baseline"
npu_cores="auto"
bench_kind="live"

case "$case_name" in
  baseline-auto)
    perf_mode="baseline"
    npu_cores="auto"
    ;;
  npu0)
    perf_mode="npu0"
    npu_cores="0"
    ;;
  rr-auto)
    perf_mode="rr"
    npu_cores="auto"
    ;;
  rr-npu0)
    perf_mode="rr"
    npu_cores="0"
    ;;
  rr-npu012)
    perf_mode="rr"
    npu_cores="0_1_2"
    ;;
  aggressive)
    perf_mode="aggressive"
    npu_cores="0"
    ;;
  aggressive-npu012)
    perf_mode="aggressive"
    npu_cores="0_1_2"
    ;;
  image-auto)
    bench_kind="image"
    npu_cores="auto"
    ;;
  image-npu0)
    bench_kind="image"
    npu_cores="0"
    ;;
  image-npu012)
    bench_kind="image"
    npu_cores="0_1_2"
    ;;
  *)
    echo "Unknown case: $case_name" >&2
    exit 2
    ;;
esac

ts="$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RESULT_DIR"
cd "$APP_DIR"

echo "case=$case_name"
echo "bench_kind=$bench_kind"
echo "perf_mode=$perf_mode"
echo "npu_cores=$npu_cores"
echo "mode=$MODE repeat=$REPEAT warmup=$WARMUP"

if [ "$bench_kind" = "image" ]; then
  csv="$RESULT_DIR/bench-image-${case_name}-${OUTPUT_MODE}_${ts}.csv"
  env LD_LIBRARY_PATH="$LD_DIR" \
    ./tennis bench-image "$MODEL" "$IMAGE" \
    --warmup "$WARMUP" \
    --repeat "$REPEAT" \
    --mode inference \
    --output-mode "$OUTPUT_MODE" \
    --npu-cores "$npu_cores" \
    --csv "$csv"
else
  csv="$RESULT_DIR/bench-live-${MODE}-${case_name}-${OUTPUT_MODE}_${ts}.csv"
  motor="none"
  arm="none"
  if [ "$MODE" = "drive" ]; then
    motor="$MOTOR_UART"
    arm="$ARM_UART"
  fi
  env LD_LIBRARY_PATH="$LD_DIR" \
    TENNIS_PERF_MODE="$perf_mode" \
    TENNIS_NPU_CORES="$npu_cores" \
    ./tennis bench-live "$MODEL" "$motor" "$UVC_INDEX" "$arm" \
    --warmup "$WARMUP" \
    --repeat "$REPEAT" \
    --timeout-ms "$TIMEOUT_MS" \
    --mode "$MODE" \
    --require-ball "$REQUIRE_BALL" \
    --output-mode "$OUTPUT_MODE" \
    --csv "$csv"
fi

echo "csv=$csv"
