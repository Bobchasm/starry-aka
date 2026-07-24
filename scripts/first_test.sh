#!/usr/bin/env bash
# Orange Pi 5 Plus camera -> RKNN -> UART actuator end-to-end validation.
#
# Host-side modes prepare a StarryOS image and deploy the application to the
# eMMC rootfs while the board is running Linux.  The runtime mode is executed
# inside StarryOS and validates the real camera, NPU IRQ completion path and
# UART actuator before optionally enabling physical motion.

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
RKNPU_TEST_SCRIPT="${RKNPU_TEST_SCRIPT:-$SCRIPT_DIR/test-rknpu-busy-wait.sh}"

# Host/deployment configuration.
BOARD_IP="${BOARD_IP:-192.168.1.101}"
BOARD_USER="${BOARD_USER:-orangepi}"
STARRY_ROOTFS_DEVICE="${STARRY_ROOTFS_DEVICE:-/dev/mmcblk0p2}"
STARRY_ROOTFS_MOUNT="${STARRY_ROOTFS_MOUNT:-/mnt/starry-e2e}"
TENNIS_BINARY="${TENNIS_BINARY:-$REPO_ROOT/aka-rk3588/build/tennis}"
TENNIS_MODEL_SOURCE="${TENNIS_MODEL_SOURCE:-$REPO_ROOT/tgoskits/app/tennis.rknn}"
RUNTIME_LIB_DIR="${RUNTIME_LIB_DIR:-$REPO_ROOT/tgoskits/app/runtime_lib}"
DEPLOY_RUNTIME_LIBS="${DEPLOY_RUNTIME_LIBS:-no}"
BUILD_APP="${BUILD_APP:-yes}"
START_BOARD_NET="${START_BOARD_NET:-yes}"

# Paths as seen by StarryOS.
TENNIS_APP="${TENNIS_APP:-/usr/bin/tennis}"
MODEL_PATH="${MODEL_PATH:-/root/tennis.rknn}"
UART_DEVICE="${UART_DEVICE:-/dev/ttyS3}"
UVC_INDEX="${UVC_INDEX:-0}"
RKNPU_DEVICE="${RKNPU_DEVICE:-/dev/dri/card1}"
RKNPU_STATS_PATH="${RKNPU_STATS_PATH:-/proc/rknpu_stats}"
INSTALLED_SCRIPT="${INSTALLED_SCRIPT:-/usr/bin/test-async-inference-e2e.sh}"
INSTALLED_RKNPU_SCRIPT="${INSTALLED_RKNPU_SCRIPT:-/usr/bin/test-rknpu-busy-wait.sh}"

# Runtime acceptance criteria.
TEST_SECONDS="${TEST_SECONDS:-30}"
MIN_LIVE_FRAMES="${MIN_LIVE_FRAMES:-3}"
MIN_AVG_FPS="${MIN_AVG_FPS:-0}"
BASELINE_AVG_FPS="${BASELINE_AVG_FPS:-0}"
MIN_FPS_GAIN_PERCENT="${MIN_FPS_GAIN_PERCENT:-0}"
BASELINE_CPU_PERCENT="${BASELINE_CPU_PERCENT:-0}"
MIN_CPU_REDUCTION_PERCENT="${MIN_CPU_REDUCTION_PERCENT:-0}"
MAX_CPU_PERCENT="${MAX_CPU_PERCENT:-100}"
CPU_CHECK_MODE="${CPU_CHECK_MODE:-warn}"
MIN_UART_ACKS="${MIN_UART_ACKS:-6}"
ALLOW_MOTION="${ALLOW_MOTION:-no}"
RESULT_DIR="${RESULT_DIR:-/root/async-inference-e2e}"

PASS_COUNT=0
FAIL_COUNT=0

usage() {
    cat <<'EOF'
摄像头 -> RKNN 异步完成 -> UART 运动执行器完整链路测试

用法：
  scripts/test-async-inference-e2e.sh source
  scripts/test-async-inference-e2e.sh build-app
  scripts/test-async-inference-e2e.sh deploy-app
  scripts/test-async-inference-e2e.sh image
  scripts/test-async-inference-e2e.sh prepare
  scripts/test-async-inference-e2e.sh boot
  scripts/test-async-inference-e2e.sh runtime
  scripts/test-async-inference-e2e.sh onekey

模式：
  source      静态检查摄像头 latest-only、RKNPU IRQ 和 UART 控制链路
  build-app   交叉编译最新 tennis，自动查找仓库同级 yolov8 依赖
  deploy-app  板子运行 Linux 时，将程序、模型和测试脚本部署到 eMMC rootfs
  image       构建 StarryOS uImage、复制 DTB，并启动主机网络/TFTP
  prepare     依次执行 source、deploy-app、image
  boot        通过现有 U-Boot runner 启动 StarryOS（串口交互）
  runtime     在 StarryOS 内执行硬件预检；显式允许后运行真实追球链路
  onekey      执行 prepare 和 boot；进入 StarryOS 后按提示执行 runtime

首次推荐：
  TENNIS_BINARY=/path/to/new/tennis \
    ./scripts/test-async-inference-e2e.sh prepare
  ./scripts/test-async-inference-e2e.sh boot

StarryOS 安全预检（摄像头、单帧推理、UART 零速命令，不运动）：
  /usr/bin/test-async-inference-e2e.sh runtime

StarryOS 完整动态测试（会驱动车体，先架空轮子并清空周围区域）：
  ALLOW_MOTION=yes TEST_SECONDS=30 MIN_LIVE_FRAMES=3 \
    /usr/bin/test-async-inference-e2e.sh runtime

对优化版执行 FPS 基线门槛：
  ALLOW_MOTION=yes BASELINE_AVG_FPS=0.90 MIN_FPS_GAIN_PERCENT=5 \
    BASELINE_CPU_PERCENT=95 MIN_CPU_REDUCTION_PERCENT=20 \
    /usr/bin/test-async-inference-e2e.sh runtime

常用环境变量：
  BOARD_USER=orangepi BOARD_IP=192.168.1.101
  STARRY_ROOTFS_DEVICE=/dev/mmcblk0p2
  TENNIS_BINARY=aka-rk3588/build/tennis
  TENNIS_MODEL_SOURCE=tgoskits/app/tennis.rknn
  BUILD_APP=yes             prepare 时是否重新构建应用
  DEPLOY_RUNTIME_LIBS=no   仅在 rootfs 缺少依赖库时设为 yes
  TENNIS_APP=/usr/bin/tennis MODEL_PATH=/root/tennis.rknn
  UART_DEVICE=/dev/ttyS3 UVC_INDEX=0
  TEST_SECONDS=30 MIN_LIVE_FRAMES=3 MIN_AVG_FPS=0
  BASELINE_AVG_FPS=0 MIN_FPS_GAIN_PERCENT=0
  BASELINE_CPU_PERCENT=0 MIN_CPU_REDUCTION_PERCENT=0
  MAX_CPU_PERCENT=100 CPU_CHECK_MODE=warn
  ALLOW_MOTION=no         默认只发零速/停止命令，不允许物理运动

判定说明：
  - runtime 必须完成真实 UVC 抓帧和 camera -> RKNN 单帧检测；
  - UART 必须收到足够 ACK，且不得出现 FAIL/NACK；
  - 动态测试必须由 /proc/rknpu_stats 证明 submit/IRQ/wait/wakeup 闭环，
    且 fallback、timeout、unexpected_irq 均为 0；
  - 未设置 BASELINE_AVG_FPS 时只证明优化路径生效，不宣称 FPS 提升；
  - 当前仓库的夹爪触发仍是 TODO，本脚本验证的是已经接入的 UART 双电机执行链路。
EOF
}

log() {
    printf '[async-e2e] %s\n' "$*"
}

die() {
    log "ERROR: $*" >&2
    exit 1
}

pass() {
    PASS_COUNT=$((PASS_COUNT + 1))
    printf '  PASS  %s\n' "$*"
}

fail() {
    FAIL_COUNT=$((FAIL_COUNT + 1))
    printf '  FAIL  %s\n' "$*" >&2
}

require_command() {
    command -v "$1" >/dev/null 2>&1 || die "找不到命令：$1"
}

require_file() {
    [[ -f "$1" ]] || die "找不到文件：$1"
}

require_executable() {
    [[ -x "$1" ]] || die "文件不存在或不可执行：$1"
}

validate_absolute_path() {
    local name="$1"
    local value="$2"
    [[ "$value" =~ ^/[A-Za-z0-9._/-]+$ ]] || \
        die "$name 必须是不含空格的绝对路径，当前值：$value"
}

is_nonnegative_number() {
    [[ "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]
}

assert_contains() {
    local file="$1"
    local pattern="$2"
    local description="$3"
    if grep -Fq -- "$pattern" "$file"; then
        pass "$description"
    else
        fail "$description（缺少：$pattern）"
    fi
}

source_test() {
    local capture_h="$REPO_ROOT/aka-rk3588/capture/uvc_capture.hpp"
    local capture_cpp="$REPO_ROOT/aka-rk3588/capture/uvc_capture.cpp"
    local app="$REPO_ROOT/aka-rk3588/tennis.cpp"
    local rknpu="$REPO_ROOT/tgoskits/os/StarryOS/kernel/src/pseudofs/dev/card1.rs"

    log "检查完整链路源码"
    require_file "$capture_h"
    require_file "$capture_cpp"
    require_file "$app"
    require_file "$rknpu"

    assert_contains "$capture_h" "Single-slot frame ring" \
        "UVC 使用单槽 latest-only 缓冲，不积压旧帧"
    assert_contains "$capture_cpp" "has_pending_ = true" \
        "UVC 回调异步发布最新帧"
    assert_contains "$app" "capture.getFrame" "应用消费真实摄像头帧"
    assert_contains "$app" "detect_run(&rknn_ctx" "摄像头帧进入 RKNN 推理"
    assert_contains "$app" "Motor motor(MotorDriverType::UART" \
        "推理状态机接入 UART 运动执行器"
    assert_contains "$app" "static volatile sig_atomic_t g_running" \
        "动态测试支持信号安全的停止请求"
    assert_contains "$app" "if (!g_running) break" \
        "测试超时后不会基于旧推理结果发出新动作"
    assert_contains "$rknpu" "wait_timeout_until" "NPU 完成路径阻塞等待 IRQ"
    assert_contains "$rknpu" "notify_one(false)" "NPU IRQ 唤醒等待任务"
    assert_contains "$rknpu" "irq_mode=irq" "内核导出可验证的 IRQ 模式"

    log "源码检查完成：PASS=$PASS_COUNT FAIL=$FAIL_COUNT"
    (( FAIL_COUNT == 0 ))
}

remote_target() {
    printf '%s@%s' "$BOARD_USER" "$BOARD_IP"
}

start_host_network() {
    if [[ "$START_BOARD_NET" != "yes" ]]; then
        log "跳过主机网络启动（START_BOARD_NET=$START_BOARD_NET）"
        return
    fi
    require_executable "$SCRIPT_DIR/board-net-host.sh"
    "$SCRIPT_DIR/board-net-host.sh" start
}

build_app() {
    local build_script="$REPO_ROOT/aka-rk3588/build_rk3588.sh"
    local yolo_root="${YOLOV8_ROOT:-}"
    require_executable "$build_script"

    if [[ -z "$yolo_root" ]]; then
        if [[ -d "$REPO_ROOT/yolov8/3rdparty" ]]; then
            yolo_root="$REPO_ROOT/yolov8"
        elif [[ -d "$REPO_ROOT/../yolov8/3rdparty" ]]; then
            yolo_root="$(cd -- "$REPO_ROOT/../yolov8" && pwd)"
        else
            die "找不到 yolov8 依赖；请设置 YOLOV8_ROOT=/absolute/path/to/yolov8"
        fi
    fi
    [[ -d "$yolo_root/3rdparty" && -d "$yolo_root/utils" ]] || \
        die "YOLOV8_ROOT 不是有效的 rknn_model_zoo/yolov8 目录：$yolo_root"

    log "构建最新 tennis 应用（YOLOV8_ROOT=$yolo_root）"
    (cd "$REPO_ROOT/aka-rk3588" && YOLOV8_ROOT="$yolo_root" ./build_rk3588.sh)
    require_file "$TENNIS_BINARY"
    if [[ "$REPO_ROOT/aka-rk3588/tennis.cpp" -nt "$TENNIS_BINARY" ]]; then
        die "构建结束后 TENNIS_BINARY 仍早于源码：$TENNIS_BINARY"
    fi
    log "应用构建完成：$TENNIS_BINARY"
}

deploy_app() {
    require_command ssh
    require_command scp
    require_file "$TENNIS_BINARY"
    require_file "$TENNIS_MODEL_SOURCE"
    require_executable "$RKNPU_TEST_SCRIPT"
    validate_absolute_path STARRY_ROOTFS_DEVICE "$STARRY_ROOTFS_DEVICE"
    validate_absolute_path STARRY_ROOTFS_MOUNT "$STARRY_ROOTFS_MOUNT"
    validate_absolute_path TENNIS_APP "$TENNIS_APP"
    validate_absolute_path MODEL_PATH "$MODEL_PATH"
    validate_absolute_path INSTALLED_SCRIPT "$INSTALLED_SCRIPT"
    validate_absolute_path INSTALLED_RKNPU_SCRIPT "$INSTALLED_RKNPU_SCRIPT"
    case "$DEPLOY_RUNTIME_LIBS" in yes|no) ;; *) die "DEPLOY_RUNTIME_LIBS 只能是 yes 或 no" ;; esac
    if [[ "$REPO_ROOT/aka-rk3588/tennis.cpp" -nt "$TENNIS_BINARY" ]]; then
        die "TENNIS_BINARY 早于 tennis.cpp，请先重新构建，避免部署旧程序"
    fi

    start_host_network

    local target staging revision binary_sha256
    target="$(remote_target)"
    staging="/tmp/async-e2e-deploy-$$"
    validate_absolute_path staging "$staging"
    revision="$(git -C "$REPO_ROOT" rev-parse --short=12 HEAD 2>/dev/null || printf unknown)"
    if [[ -n "$(git -C "$REPO_ROOT" status --short 2>/dev/null || true)" ]]; then
        revision="${revision}-dirty"
    fi
    if command -v sha256sum >/dev/null 2>&1; then
        binary_sha256="$(sha256sum "$TENNIS_BINARY" | awk '{print $1}')"
    else
        binary_sha256="unknown"
    fi

    log "在板端 Linux 创建临时部署目录：$target:$staging"
    ssh "$target" "mkdir -p '$staging/runtime_lib'"
    scp "$TENNIS_BINARY" "$target:$staging/tennis"
    scp "$TENNIS_MODEL_SOURCE" "$target:$staging/tennis.rknn"
    scp "$SCRIPT_DIR/test-async-inference-e2e.sh" \
        "$target:$staging/test-async-inference-e2e.sh"
    scp "$RKNPU_TEST_SCRIPT" "$target:$staging/test-rknpu-busy-wait.sh"
    if [[ "$DEPLOY_RUNTIME_LIBS" == "yes" ]]; then
        [[ -d "$RUNTIME_LIB_DIR" ]] || die "找不到运行库目录：$RUNTIME_LIB_DIR"
        scp -p "$RUNTIME_LIB_DIR"/* "$target:$staging/runtime_lib/"
    fi

    log "挂载 StarryOS eMMC rootfs 并安装应用"
    ssh -t "$target" sh -s -- \
        "$STARRY_ROOTFS_DEVICE" "$STARRY_ROOTFS_MOUNT" "$staging" \
        "$TENNIS_APP" "$MODEL_PATH" "$INSTALLED_SCRIPT" \
        "$INSTALLED_RKNPU_SCRIPT" "$DEPLOY_RUNTIME_LIBS" \
        "$revision" "$binary_sha256" <<'REMOTE'
set -eu
device="$1"
mount_dir="$2"
staging="$3"
app_path="$4"
model_path="$5"
script_path="$6"
rknpu_script_path="$7"
deploy_libs="$8"
revision="$9"
binary_sha256="${10}"

if [ "$(id -u)" -eq 0 ]; then
    SUDO=""
else
    SUDO="sudo"
fi

$SUDO mkdir -p "$mount_dir"
mounted_here=no
if ! awk -v target="$mount_dir" '$2 == target { found=1 } END { exit !found }' /proc/mounts; then
    $SUDO mount "$device" "$mount_dir"
    mounted_here=yes
fi

cleanup() {
    if [ "$mounted_here" = yes ]; then
        $SUDO umount "$mount_dir" || true
    fi
    rm -rf "$staging"
}
trap cleanup EXIT INT TERM

$SUDO install -D -m 0755 "$staging/tennis" "$mount_dir$app_path"
$SUDO install -D -m 0644 "$staging/tennis.rknn" "$mount_dir$model_path"
$SUDO install -D -m 0755 "$staging/test-async-inference-e2e.sh" "$mount_dir$script_path"
$SUDO install -D -m 0755 "$staging/test-rknpu-busy-wait.sh" "$mount_dir$rknpu_script_path"
$SUDO mkdir -p "$mount_dir/etc"
printf 'revision=%s\nbinary_sha256=%s\n' "$revision" "$binary_sha256" | \
    $SUDO tee "$mount_dir/etc/async-e2e-build" >/dev/null

if [ "$deploy_libs" = yes ]; then
    $SUDO mkdir -p "$mount_dir/usr/lib"
    for library in "$staging"/runtime_lib/*; do
        [ -f "$library" ] || continue
        $SUDO cp -p "$library" "$mount_dir/usr/lib/"
    done
fi

$SUDO test -x "$mount_dir$app_path"
$SUDO test -s "$mount_dir$model_path"
$SUDO test -x "$mount_dir$script_path"
$SUDO test -x "$mount_dir$rknpu_script_path"
sync
REMOTE

    log "部署完成：$TENNIS_APP、$MODEL_PATH 和两份测试脚本已写入 StarryOS rootfs"
}

image_test() {
    require_executable "$RKNPU_TEST_SCRIPT"
    START_BOARD_NET="$START_BOARD_NET" "$RKNPU_TEST_SCRIPT" deploy
}

prepare_test() {
    source_test
    case "$BUILD_APP" in
        yes) build_app ;;
        no) log "跳过应用构建（BUILD_APP=no）" ;;
        *) die "BUILD_APP 只能是 yes 或 no" ;;
    esac
    deploy_app
    image_test
    print_runtime_steps
}

boot_test() {
    require_executable "$RKNPU_TEST_SCRIPT"
    "$RKNPU_TEST_SCRIPT" boot
}

print_runtime_steps() {
    printf '\nStarryOS 启动后先执行安全预检：\n'
    printf '  %s runtime\n' "$INSTALLED_SCRIPT"
    printf '\n确认轮子已架空且周围安全后，执行完整动态测试：\n'
    printf '  ALLOW_MOTION=yes TEST_SECONDS=%s %s runtime\n' \
        "$TEST_SECONDS" "$INSTALLED_SCRIPT"
}

onekey_test() {
    prepare_test
    log "即将进入串口 U-Boot runner；StarryOS 启动后按上面的命令运行 runtime"
    boot_test
}

stats_value() {
    local line="$1"
    local key="$2"
    local token
    for token in $line; do
        case "$token" in
            "$key="*) printf '%s\n' "${token#*=}"; return 0 ;;
        esac
    done
    return 1
}

read_rknpu_stats() {
    local line
    [[ -r "$RKNPU_STATS_PATH" ]] || return 1
    line="$(grep '^RKNPU_STATS ' "$RKNPU_STATS_PATH" | tail -n 1 || true)"
    [[ -n "$line" ]] || return 1
    printf '%s\n' "$line"
}

stats_delta() {
    local before="$1"
    local after="$2"
    local key="$3"
    local before_value after_value
    before_value="$(stats_value "$before" "$key" || true)"
    after_value="$(stats_value "$after" "$key" || true)"
    [[ "$before_value" =~ ^[0-9]+$ && "$after_value" =~ ^[0-9]+$ ]] || return 1
    (( after_value >= before_value )) || return 1
    printf '%s\n' "$((after_value - before_value))"
}

validate_irq_delta() {
    local before="$1"
    local after="$2"
    local submit submit_success submit_error irq wait wakeup fallback timeout unexpected
    local mode registered
    submit="$(stats_delta "$before" "$after" submit || true)"
    submit_success="$(stats_delta "$before" "$after" submit_success || true)"
    submit_error="$(stats_delta "$before" "$after" submit_error || true)"
    irq="$(stats_delta "$before" "$after" irq || true)"
    wait="$(stats_delta "$before" "$after" wait || true)"
    wakeup="$(stats_delta "$before" "$after" wakeup || true)"
    fallback="$(stats_delta "$before" "$after" fallback || true)"
    timeout="$(stats_delta "$before" "$after" timeout || true)"
    unexpected="$(stats_delta "$before" "$after" unexpected_irq || true)"
    mode="$(stats_value "$after" irq_mode || true)"
    registered="$(stats_value "$after" irq_registered || true)"

    [[ -n "$submit" && -n "$submit_success" && -n "$submit_error" &&
       -n "$irq" && -n "$wait" && -n "$wakeup" &&
       -n "$fallback" && -n "$timeout" && -n "$unexpected" ]] || \
        die "RKNPU_STATS 字段不完整或计数器回退"
    (( submit_success == submit && submit_error == 0 )) || \
        die "RKNPU 提交存在失败：submit=$submit success=$submit_success error=$submit_error"
    (( submit > 0 && irq > 0 && wait > 0 && wakeup == wait )) || \
        die "单帧检测没有形成 submit -> IRQ -> wait/wakeup 闭环"
    (( fallback == 0 && timeout == 0 && unexpected == 0 )) || \
        die "检测到 polling fallback、IRQ timeout 或 unexpected IRQ"
    [[ "$mode" == "irq" && "$registered" == "1" ]] || \
        die "RKNPU 当前不是已注册的 IRQ 模式"

    printf 'RKNPU_E2E_DELTA submit=%s submit_success=%s submit_error=%s irq=%s wait=%s wakeup=%s fallback=%s timeout=%s unexpected_irq=%s\n' \
        "$submit" "$submit_success" "$submit_error" "$irq" "$wait" "$wakeup" \
        "$fallback" "$timeout" "$unexpected"
}

runtime_config_test() {
    require_executable "$TENNIS_APP"
    require_file "$MODEL_PATH"
    require_executable "$INSTALLED_RKNPU_SCRIPT"
    [[ -e "$UART_DEVICE" ]] || die "找不到 UART 设备：$UART_DEVICE"
    [[ -e "$RKNPU_DEVICE" ]] || die "找不到 RKNPU 设备：$RKNPU_DEVICE"
    [[ -d /dev/bus/usb ]] || die "找不到 /dev/bus/usb，摄像头 USBFS 未就绪"
    [[ "$UVC_INDEX" =~ ^[0-9]+$ ]] || die "UVC_INDEX 必须是非负整数"
    [[ "$TEST_SECONDS" =~ ^[0-9]+$ && "$TEST_SECONDS" -gt 0 ]] || \
        die "TEST_SECONDS 必须是正整数"
    [[ "$MIN_LIVE_FRAMES" =~ ^[0-9]+$ && "$MIN_UART_ACKS" =~ ^[0-9]+$ ]] || \
        die "MIN_LIVE_FRAMES 和 MIN_UART_ACKS 必须是非负整数"
    is_nonnegative_number "$MIN_AVG_FPS" || die "MIN_AVG_FPS 必须是非负数"
    is_nonnegative_number "$BASELINE_AVG_FPS" || die "BASELINE_AVG_FPS 必须是非负数"
    is_nonnegative_number "$MIN_FPS_GAIN_PERCENT" || \
        die "MIN_FPS_GAIN_PERCENT 必须是非负数"
    is_nonnegative_number "$BASELINE_CPU_PERCENT" || \
        die "BASELINE_CPU_PERCENT 必须是非负数"
    is_nonnegative_number "$MIN_CPU_REDUCTION_PERCENT" || \
        die "MIN_CPU_REDUCTION_PERCENT 必须是非负数"
    case "$ALLOW_MOTION" in yes|no) ;; *) die "ALLOW_MOTION 只能是 yes 或 no" ;; esac
}

run_camera_and_inference_preflight() {
    local camera_log="$1"
    local inference_log="$2"
    local work_dir="$3"
    local stats_before stats_after

    log "阶段 1/3：真实 UVC 摄像头抓帧"
    (
        cd "$work_dir"
        "$TENNIS_APP" test-uvc "$UVC_INDEX"
    ) 2>&1 | tee "$camera_log"
    [[ -s "$work_dir/capture.jpg" ]] || die "摄像头命令未生成有效 capture.jpg"

    stats_before="$(read_rknpu_stats)" || \
        die "无法读取 $RKNPU_STATS_PATH，不能证明异步 IRQ 优化生效"

    log "阶段 2/3：camera -> JPEG decode -> RKNN -> postprocess 单帧链路"
    (
        cd "$work_dir"
        "$TENNIS_APP" test-yolo "$MODEL_PATH" "$UVC_INDEX"
    ) 2>&1 | tee "$inference_log"
    [[ -s "$work_dir/result.jpg" ]] || die "单帧推理未生成有效 result.jpg"

    stats_after="$(read_rknpu_stats)" || die "单帧推理后无法读取 $RKNPU_STATS_PATH"
    validate_irq_delta "$stats_before" "$stats_after"
}

run_uart_preflight() {
    local motor_log="$1"
    local ack_count

    log "阶段 3/3：UART 控制器零速握手（不会主动驱动电机）"
    "$TENNIS_APP" test-motor "$UART_DEVICE" m1=0 m2=0 2>&1 | tee "$motor_log"

    if grep -Eq '\[(FAIL|NACK)\]' "$motor_log"; then
        die "UART 日志出现 FAIL/NACK，请勿进入动态测试"
    fi
    ack_count="$(grep -c '\[ACK ' "$motor_log" || true)"
    [[ "$ack_count" =~ ^[0-9]+$ ]] || ack_count=0
    (( ack_count >= MIN_UART_ACKS )) || \
        die "UART ACK 数不足：actual=$ack_count required=$MIN_UART_ACKS"
    printf 'UART_E2E_STATS ack=%d required=%d zero_speed=1\n' "$ack_count" "$MIN_UART_ACKS"
}

extract_live_avg_fps() {
    awk '
        /\[FPS\]/ {
            for (i = 1; i <= NF; i++) {
                if ($i == "avg:" && (i + 1) <= NF) value=$(i + 1)
            }
        }
        END { if (value != "") print value }
    ' "$1"
}

extract_live_cpu_percent() {
    awk '
        /CPU占用比例/ {
            value=$NF
            gsub(/%/, "", value)
        }
        END { if (value != "") print value }
    ' "$1"
}

run_live_pipeline() {
    local live_log="$1"
    local pipeline_rc frame_count avg_fps cpu_percent
    local gain_percent="n/a" cpu_reduction_percent="n/a"

    log "启动 ${TEST_SECONDS}s 真实动态链路；测试结束时会发送 TERM 并执行电机停止"
    set +e
    TEST_SECONDS="$TEST_SECONDS" \
    MAX_CPU_PERCENT="$MAX_CPU_PERCENT" \
    CPU_CHECK_MODE="$CPU_CHECK_MODE" \
    MIN_RUNTIME_MS=1000 \
    MIN_SLEEP_SAMPLES=0 \
    TERMINATION_GRACE_SECONDS=5 \
    RKNPU_DEVICE="$RKNPU_DEVICE" \
    RKNPU_STATS_PATH="$RKNPU_STATS_PATH" \
        "$INSTALLED_RKNPU_SCRIPT" runtime -- \
        "$TENNIS_APP" "$MODEL_PATH" "$UART_DEVICE" "$UVC_INDEX" \
        2>&1 | tee "$live_log"
    pipeline_rc=${PIPESTATUS[0]}
    set -e
    (( pipeline_rc == 0 )) || die "动态链路或 RKNPU IRQ 校验失败，状态码=$pipeline_rc"

    grep -Fq "Camera opened" "$live_log" || die "动态链路没有成功打开摄像头"
    grep -Fq "Model input" "$live_log" || die "动态链路没有成功初始化 RKNN 模型"
    frame_count="$(grep -c '\[FPS\]' "$live_log" || true)"
    [[ "$frame_count" =~ ^[0-9]+$ ]] || frame_count=0
    (( frame_count >= MIN_LIVE_FRAMES )) || \
        die "有效检测帧不足：actual=$frame_count required=$MIN_LIVE_FRAMES；请将网球放入画面"

    avg_fps="$(extract_live_avg_fps "$live_log")"
    is_nonnegative_number "${avg_fps:-}" || die "无法从动态链路日志解析平均 FPS"
    cpu_percent="$(extract_live_cpu_percent "$live_log")"
    is_nonnegative_number "${cpu_percent:-}" || die "无法从动态链路日志解析 CPU 占用"
    awk -v actual="$avg_fps" -v minimum="$MIN_AVG_FPS" \
        'BEGIN { exit !(actual >= minimum) }' || \
        die "平均 FPS 未达到门槛：actual=$avg_fps minimum=$MIN_AVG_FPS"

    if awk -v baseline="$BASELINE_AVG_FPS" 'BEGIN { exit !(baseline > 0) }'; then
        gain_percent="$(awk -v actual="$avg_fps" -v baseline="$BASELINE_AVG_FPS" \
            'BEGIN { printf "%.2f", (actual - baseline) * 100 / baseline }')"
        awk -v gain="$gain_percent" -v minimum="$MIN_FPS_GAIN_PERCENT" \
            'BEGIN { exit !(gain >= minimum) }' || \
            die "相对基线提升不足：gain=${gain_percent}% required=${MIN_FPS_GAIN_PERCENT}%"
    else
        log "未设置 BASELINE_AVG_FPS：不执行吞吐提升判定"
    fi

    if awk -v baseline="$BASELINE_CPU_PERCENT" 'BEGIN { exit !(baseline > 0) }'; then
        cpu_reduction_percent="$(awk \
            -v actual="$cpu_percent" -v baseline="$BASELINE_CPU_PERCENT" \
            'BEGIN { printf "%.2f", (baseline - actual) * 100 / baseline }')"
        awk -v reduction="$cpu_reduction_percent" -v minimum="$MIN_CPU_REDUCTION_PERCENT" \
            'BEGIN { exit !(reduction >= minimum) }' || \
            die "相对基线 CPU 降幅不足：reduction=${cpu_reduction_percent}% required=${MIN_CPU_REDUCTION_PERCENT}%"
    else
        log "未设置 BASELINE_CPU_PERCENT：不执行 CPU 降幅判定"
    fi

    printf 'ASYNC_E2E_STATS mode=live frames=%d avg_fps=%s baseline_fps=%s gain_percent=%s cpu_percent=%s baseline_cpu_percent=%s cpu_reduction_percent=%s irq_verified=1 camera=1 uart=1 motion=1\n' \
        "$frame_count" "$avg_fps" "$BASELINE_AVG_FPS" "$gain_percent" \
        "$cpu_percent" "$BASELINE_CPU_PERCENT" "$cpu_reduction_percent"
}

runtime_test() {
    runtime_config_test
    require_command awk
    require_command grep
    require_command tee
    validate_absolute_path RESULT_DIR "$RESULT_DIR"
    mkdir -p "$RESULT_DIR"

    local stamp run_dir
    stamp="$(date '+%Y%m%d-%H%M%S')"
    run_dir="$RESULT_DIR/$stamp"
    mkdir -p "$run_dir/work"

    log "结果目录：$run_dir"
    if [[ -r /etc/async-e2e-build ]]; then
        cp /etc/async-e2e-build "$run_dir/00-build-metadata.txt"
    else
        printf 'revision=unknown\nbinary_sha256=unknown\n' >"$run_dir/00-build-metadata.txt"
    fi
    run_camera_and_inference_preflight \
        "$run_dir/10-camera.log" "$run_dir/20-inference.log" "$run_dir/work"
    run_uart_preflight "$run_dir/30-uart.log"

    if [[ "$ALLOW_MOTION" != "yes" ]]; then
        printf 'ASYNC_E2E_STATS mode=safe-preflight irq_verified=1 camera=1 uart=1 motion=0\n'
        printf 'ASYNC_E2E_PASS mode=safe-preflight result_dir=%s\n' "$run_dir"
        log "安全预检通过。完整动态测试需先确保现场安全，再设置 ALLOW_MOTION=yes。"
        return 0
    fi

    run_live_pipeline "$run_dir/40-live-pipeline.log"
    printf 'ASYNC_E2E_PASS mode=live result_dir=%s\n' "$run_dir"
}

main() {
    local mode="${1:---help}"
    [[ $# -gt 0 ]] && shift
    case "$mode" in
        source)
            source_test
            ;;
        build-app|build)
            build_app
            ;;
        deploy-app|install)
            deploy_app
            ;;
        image)
            image_test
            ;;
        prepare)
            prepare_test
            ;;
        boot)
            boot_test
            ;;
        runtime)
            runtime_test
            ;;
        onekey)
            onekey_test
            ;;
        -h|--help|help)
            usage
            ;;
        *)
            log "未知模式：$mode"
            usage
            return 2
            ;;
    esac
}

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
    main "$@"
fi
