#!/usr/bin/env bash
set -euo pipefail

APP_DIR="${APP_DIR:-/home/orangepi/starry/app}"
LD_DIR="${LD_DIR:-$APP_DIR/runtime_lib}"
OUT_DIR="${OUT_DIR:-$APP_DIR/test-images}"
UVC_INDEX="${1:-0}"
COUNT="${2:-20}"
SLEEP_SEC="${SLEEP_SEC:-0.2}"

mkdir -p "$OUT_DIR"
cd "$APP_DIR"

echo "=== collect-bench-images ==="
echo "app_dir   : $APP_DIR"
echo "out_dir   : $OUT_DIR"
echo "uvc_index : $UVC_INDEX"
echo "count     : $COUNT"
echo "sleep_sec : $SLEEP_SEC"
echo

for i in $(seq 1 "$COUNT"); do
  printf '[%03d/%03d] capture\n' "$i" "$COUNT"
  ts="$(date +%Y%m%d_%H%M%S)"
  out="$OUT_DIR/frame_${ts}_$(printf '%03d' "$i").jpg"
  env LD_LIBRARY_PATH="$LD_DIR" ./tennis test-uvc "$UVC_INDEX" "$out" >/tmp/tennis_collect_uvc.log 2>&1
  sleep "$SLEEP_SEC"
done

echo
echo "saved $(find "$OUT_DIR" -maxdepth 1 -type f \( -name '*.jpg' -o -name '*.jpeg' \) | wc -l) JPEG file(s) in $OUT_DIR"
