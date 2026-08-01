#!/usr/bin/env bash
set -euo pipefail

APP_DIR="${APP_DIR:-/home/orangepi/starry/app}"
MODEL="${1:-tennis.rknn}"
UVC_INDEX="${2:-0}"
ARM_DEV="${3:-/dev/ttyS3}"
LD_DIR="${LD_DIR:-$APP_DIR/runtime_lib}"
CSV="${CSV:-$APP_DIR/grab_range_samples.csv}"

TS="$(date +%Y%m%d_%H%M%S)"
LOG_FILE="$(mktemp)"

cd "$APP_DIR"

echo "=== photo-infer-pick ==="
echo "model      : $MODEL"
echo "uvc_index  : $UVC_INDEX"
echo "arm_dev    : $ARM_DEV"
echo "config     : ${TENNIS_CONFIG:-$APP_DIR/tennis.conf}"
echo "csv        : $CSV"
echo

echo "[1/3] capture + yolo inference"
sudo env LD_LIBRARY_PATH="$LD_DIR" ${TENNIS_CONFIG:+TENNIS_CONFIG="$TENNIS_CONFIG"} \
  ./tennis test-yolo "$MODEL" "$UVC_INDEX" | tee "$LOG_FILE"

if [[ -f capture.jpg ]]; then
  cp capture.jpg "capture_${TS}.jpg"
fi
if [[ -f result.jpg ]]; then
  cp result.jpg "result_${TS}.jpg"
fi

echo
echo "[2/3] arm pick"
sudo env LD_LIBRARY_PATH="$LD_DIR" ${TENNIS_CONFIG:+TENNIS_CONFIG="$TENNIS_CONFIG"} \
  ./tennis test-arm "$ARM_DEV" pick

echo
read -r -p "[3/3] human result, did it grab the ball? (y/n/skip): " HUMAN_RESULT
case "$HUMAN_RESULT" in
  y|Y|yes|YES) HUMAN_RESULT="1" ;;
  n|N|no|NO) HUMAN_RESULT="0" ;;
  *) HUMAN_RESULT="skip" ;;
esac

python3 - "$LOG_FILE" "${TENNIS_CONFIG:-$APP_DIR/tennis.conf}" "$CSV" "$TS" "$HUMAN_RESULT" <<'PY'
import csv
import os
import re
import sys

log_path, conf_path, csv_path, ts, human_result = sys.argv[1:6]

text = open(log_path, "r", errors="ignore").read()
matches = re.findall(
    r"\[\d+\]\s+cls=(\d+)\s+score=([0-9.]+)\s+bbox=\(([0-9.+-]+),([0-9.+-]+),([0-9.+-]+),([0-9.+-]+)\)",
    text,
)

cfg = {}
if os.path.exists(conf_path):
    for line in open(conf_path, "r", errors="ignore"):
        line = line.split("#", 1)[0].strip()
        if not line or "=" not in line:
            continue
        k, v = [x.strip() for x in line.split("=", 1)]
        cfg[k] = v

def cfg_float(key, default):
    try:
        return float(cfg.get(key, default))
    except ValueError:
        return float(default)

def cfg_int(key, default):
    try:
        return int(float(cfg.get(key, default)))
    except ValueError:
        return int(default)

aim_center = 320 + cfg_int("CAMERA_TO_GRIPPER_OFFSET_PX", 0)
frame_area = 640 * 480

fieldnames = [
    "timestamp",
    "human_grab_success",
    "detected",
    "cls",
    "score",
    "cx",
    "cy",
    "w",
    "h",
    "area_ratio",
    "bottom_y",
    "aim_center",
    "offset",
    "GRAB_AREA",
    "TOO_CLOSE_AREA",
    "GRAB_BOTTOM_Y",
    "GRAB_CENTER_MARGIN",
    "TRACK_CONF_THRESH",
    "ACTION_CONF_THRESH",
    "capture_file",
    "result_file",
]

row = {
    "timestamp": ts,
    "human_grab_success": human_result,
    "detected": 0,
    "capture_file": f"capture_{ts}.jpg",
    "result_file": f"result_{ts}.jpg",
    "aim_center": aim_center,
    "GRAB_AREA": cfg.get("GRAB_AREA", ""),
    "TOO_CLOSE_AREA": cfg.get("TOO_CLOSE_AREA", ""),
    "GRAB_BOTTOM_Y": cfg.get("GRAB_BOTTOM_Y", ""),
    "GRAB_CENTER_MARGIN": cfg.get("GRAB_CENTER_MARGIN", ""),
    "TRACK_CONF_THRESH": cfg.get("TRACK_CONF_THRESH", ""),
    "ACTION_CONF_THRESH": cfg.get("ACTION_CONF_THRESH", ""),
}

if matches:
    cls, score, cx, cy, w, h = matches[0]
    score = float(score)
    cx = float(cx)
    cy = float(cy)
    w = float(w)
    h = float(h)
    area_ratio = (w * h) / frame_area
    bottom_y = cy + h * 0.5
    offset = cx - aim_center
    row.update({
        "detected": 1,
        "cls": cls,
        "score": f"{score:.4f}",
        "cx": f"{cx:.1f}",
        "cy": f"{cy:.1f}",
        "w": f"{w:.1f}",
        "h": f"{h:.1f}",
        "area_ratio": f"{area_ratio:.4f}",
        "bottom_y": f"{bottom_y:.1f}",
        "offset": f"{offset:.1f}",
    })
    print()
    print("=== sample metrics ===")
    print(f"score      = {score:.4f}")
    print(f"cx,cy      = {cx:.1f}, {cy:.1f}")
    print(f"w,h        = {w:.1f}, {h:.1f}")
    print(f"area_ratio = {area_ratio:.4f}")
    print(f"bottom_y   = {bottom_y:.1f}")
    print(f"aim_center = {aim_center}")
    print(f"offset     = {offset:.1f}")
else:
    print()
    print("=== sample metrics ===")
    print("No detection parsed from test-yolo output.")

exists = os.path.exists(csv_path)
with open(csv_path, "a", newline="") as f:
    writer = csv.DictWriter(f, fieldnames=fieldnames)
    if not exists:
        writer.writeheader()
    writer.writerow(row)

print(f"CSV appended: {csv_path}")
PY

rm -f "$LOG_FILE"
