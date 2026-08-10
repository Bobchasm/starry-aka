#!/usr/bin/env bash
set -uo pipefail

HISTORY_DIR="${HISTORY_DIR:-/home/bobchasm/os/history}"
TFTPBOOT_DIR="${TFTPBOOT_DIR:-/mnt/g/OS/tftpboot}"
LOG_DIR="${LOG_DIR:-$TFTPBOOT_DIR/history-build-logs}"
TARGET_TRIPLE="${TARGET_TRIPLE:-aarch64-unknown-none-softfloat}"
BUILD_CMD="${BUILD_CMD:-cargo xtask starry quick-start orangepi-5-plus build}"
STOP_ON_FAIL="${STOP_ON_FAIL:-0}"

usage() {
  cat <<'USAGE'
Usage:
  scripts/build-history-starry.sh [version ...]

Examples:
  scripts/build-history-starry.sh
  scripts/build-history-starry.sh v0-base v5-live-rr v7-clock

Environment:
  HISTORY_DIR=/home/bobchasm/os/history
  TFTPBOOT_DIR=/mnt/g/OS/tftpboot
  LOG_DIR=$TFTPBOOT_DIR/history-build-logs
  STOP_ON_FAIL=0|1

Output:
  $TFTPBOOT_DIR/starryos-<version>.bin
  $TFTPBOOT_DIR/history-build-manifest.csv
USAGE
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  usage
  exit 0
fi

mkdir -p "$TFTPBOOT_DIR" "$LOG_DIR"

manifest="$TFTPBOOT_DIR/history-build-manifest.csv"
printf 'version,worktree,commit,status,output,log\n' > "$manifest"

declare -a worktrees=()
if (($# > 0)); then
  for version in "$@"; do
    dir="$HISTORY_DIR/ablate-$version"
    if [[ ! -d "$dir" ]]; then
      echo "missing worktree: $dir" >&2
      printf '%s,%s,%s,%s,%s,%s\n' "$version" "$dir" "" "missing" "" "" >> "$manifest"
      [[ "$STOP_ON_FAIL" == "1" ]] && exit 1
      continue
    fi
    worktrees+=("$dir")
  done
else
  while IFS= read -r dir; do
    worktrees+=("$dir")
  done < <(find "$HISTORY_DIR" -maxdepth 1 -type d -name 'ablate-v*' | sort -V)
fi

if ((${#worktrees[@]} == 0)); then
  echo "no history worktree found under $HISTORY_DIR" >&2
  exit 1
fi

overall_status=0

for worktree in "${worktrees[@]}"; do
  name="$(basename "$worktree")"
  version="${name#ablate-}"
  tgoskits="$worktree/tgoskits"
  output="$TFTPBOOT_DIR/starryos-$version.bin"
  log="$LOG_DIR/build-$version.log"

  echo
  echo "==== build $version ===="
  echo "worktree: $worktree"
  echo "output  : $output"
  echo "log     : $log"

  if [[ ! -d "$tgoskits" ]]; then
    echo "missing tgoskits: $tgoskits" | tee "$log"
    printf '%s,%s,%s,%s,%s,%s\n' "$version" "$worktree" "" "missing-tgoskits" "$output" "$log" >> "$manifest"
    overall_status=1
    [[ "$STOP_ON_FAIL" == "1" ]] && exit 1
    continue
  fi

  commit="$(git -C "$worktree" rev-parse --short HEAD 2>/dev/null || true)"
  bin="$tgoskits/target/$TARGET_TRIPLE/release/starryos.bin"

  (
    cd "$tgoskits" || exit 1
    echo "commit: $commit"
    echo "cmd: $BUILD_CMD"
    $BUILD_CMD
  ) >"$log" 2>&1
  status=$?

  if [[ $status -ne 0 ]]; then
    echo "FAILED: $version (see $log)" >&2
    printf '%s,%s,%s,%s,%s,%s\n' "$version" "$worktree" "$commit" "build-failed" "$output" "$log" >> "$manifest"
    overall_status=1
    [[ "$STOP_ON_FAIL" == "1" ]] && exit "$status"
    continue
  fi

  if [[ ! -f "$bin" ]]; then
    echo "FAILED: $version did not produce $bin" >&2
    printf '%s,%s,%s,%s,%s,%s\n' "$version" "$worktree" "$commit" "missing-bin" "$output" "$log" >> "$manifest"
    overall_status=1
    [[ "$STOP_ON_FAIL" == "1" ]] && exit 1
    continue
  fi

  cp "$bin" "$output"
  sha256sum "$output" > "$output.sha256"
  printf '%s,%s,%s,%s,%s,%s\n' "$version" "$worktree" "$commit" "ok" "$output" "$log" >> "$manifest"
  echo "OK: $output"
done

echo
echo "manifest: $manifest"
exit "$overall_status"
