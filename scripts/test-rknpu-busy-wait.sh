#!/usr/bin/env bash
# 修改忙等待测试脚本
#
# 验证目标：StarryOS 的 RKNPU ioctl 在等待硬件完成时阻塞当前任务，
# 由 IRQ 唤醒，而不是在内核中持续轮询并占满一个 CPU 核心。

set -Eeuo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd -- "$SCRIPT_DIR/.." && pwd)"
TGOSKITS_DIR="$REPO_ROOT/tgoskits"

TEST_SECONDS="${TEST_SECONDS:-10}"
SAMPLE_INTERVAL="${SAMPLE_INTERVAL:-1}"
MAX_CPU_PERCENT="${MAX_CPU_PERCENT:-35}"
CPU_CHECK_MODE="${CPU_CHECK_MODE:-warn}"
MIN_RUNTIME_MS="${MIN_RUNTIME_MS:-500}"
CLK_TCK="${CLK_TCK:-100}"
AUTO_DETECT_CLK_TCK="${AUTO_DETECT_CLK_TCK:-no}"
RKNPU_DEVICE="${RKNPU_DEVICE:-/dev/dri/card1}"
RKNPU_STATS_PATH="${RKNPU_STATS_PATH:-/proc/rknpu_stats}"
REQUIRE_RKNPU_STATS="${REQUIRE_RKNPU_STATS:-yes}"
MIN_SLEEP_SAMPLES="${MIN_SLEEP_SAMPLES:-0}"
BOARD_NAME="${BOARD_NAME:-orangepi-5-plus}"
TARGET="${TARGET:-aarch64-unknown-none-softfloat}"
KERNEL_BIN="${KERNEL_BIN:-$TGOSKITS_DIR/target/$TARGET/release/starryos.bin}"
DTB_PATH="${DTB_PATH:-$TGOSKITS_DIR/os/StarryOS/configs/board/$BOARD_NAME.dtb}"
TFTP_DIR="${TFTP_DIR:-$HOME/tftpboot}"
UIMAGE_PATH="${UIMAGE_PATH:-$TFTP_DIR/uImage}"
TFTP_DTB_PATH="${TFTP_DTB_PATH:-$TFTP_DIR/$BOARD_NAME.dtb}"
IMAGE_LOAD_ADDR="${IMAGE_LOAD_ADDR:-0x40000000}"
IMAGE_ENTRY_ADDR="${IMAGE_ENTRY_ADDR:-0x40000000}"
ONEKEY_CLIPPY="${ONEKEY_CLIPPY:-no}"
START_BOARD_NET="${START_BOARD_NET:-yes}"
UBOOT_SERIAL="${UBOOT_SERIAL:-}"
UBOOT_BAUD="${UBOOT_BAUD:-1500000}"
BOARD_IP="${BOARD_IP:-192.168.1.101}"
BOARD_USER="${BOARD_USER:-orangepi}"
BOARD_RUNTIME_SCRIPT="${BOARD_RUNTIME_SCRIPT:-/home/orangepi/test-rknpu-busy-wait.sh}"

PASS_COUNT=0
FAIL_COUNT=0
WORKLOAD_PID=""

usage() {
    cat <<'EOF'
修改忙等待测试脚本（RKNPU IRQ 睡眠/唤醒验证）

用法：
  scripts/test-rknpu-busy-wait.sh source
  scripts/test-rknpu-busy-wait.sh clippy
  scripts/test-rknpu-busy-wait.sh all
  scripts/test-rknpu-busy-wait.sh image
  scripts/test-rknpu-busy-wait.sh deploy
  scripts/test-rknpu-busy-wait.sh board-script
  scripts/test-rknpu-busy-wait.sh onekey [-- <NPU测试程序> [参数...]]
  scripts/test-rknpu-busy-wait.sh boot
  scripts/test-rknpu-busy-wait.sh runtime -- <NPU测试程序> [参数...]

模式：
  source   检查源码是否仍使用 WaitQueue + IRQ 唤醒，并防止轮询回退
  clippy   编译检查 rockchip-npu、axplat-dyn 和 StarryOS rknpu 配置
  all      依次执行 source 和 clippy（开发电脑执行）
  image    构建 StarryOS，生成 U-Boot 可加载的 uImage，并复制 dtb 到 TFTP 目录
  deploy   执行 image 后启动 PC 端板卡网络/TFTP 状态检查
  board-script  板子运行 Linux 时，把本脚本复制到板端 StarryOS 根文件系统
  onekey   执行 source + image + deploy，最后打印板端 runtime 命令
           默认不跑 clippy；需要时设置 ONEKEY_CLIPPY=yes
  boot     通过 cargo xtask 的 U-Boot runner 构建并启动（需要串口）
  runtime  在启动了新内核的 StarryOS 板子上运行 NPU 程序并测量 CPU 占用

开发电脑一键示例：
  ./scripts/test-rknpu-busy-wait.sh onekey -- \
    /usr/bin/tennis test-npu /root/tennis.rknn 100

U-Boot 中启动 StarryOS：
  run starry_boot

板端示例：
  TEST_SECONDS=30 MIN_RUNTIME_MS=200 CPU_CHECK_MODE=fail MIN_SLEEP_SAMPLES=1 \
    ./test-rknpu-busy-wait.sh runtime -- \
    /usr/bin/tennis test-npu /root/tennis.rknn 100

可调参数：
  BOARD_NAME=orangepi-5-plus
  TARGET=aarch64-unknown-none-softfloat
  TFTP_DIR=$HOME/tftpboot
  KERNEL_BIN=tgoskits/target/aarch64-unknown-none-softfloat/release/starryos.bin
  DTB_PATH=tgoskits/os/StarryOS/configs/board/orangepi-5-plus.dtb
  UIMAGE_PATH=$TFTP_DIR/uImage
  TFTP_DTB_PATH=$TFTP_DIR/orangepi-5-plus.dtb
  IMAGE_LOAD_ADDR=0x40000000
  IMAGE_ENTRY_ADDR=0x40000000
  ONEKEY_CLIPPY=no      onekey 是否额外执行 clippy
  START_BOARD_NET=yes   deploy/onekey 是否调用 scripts/board-net-host.sh start
  UBOOT_SERIAL=/dev/ttyUSB0  boot 模式串口；不填时使用 xtask 默认配置
  UBOOT_BAUD=1500000
  BOARD_IP=192.168.1.101
  BOARD_USER=orangepi
  BOARD_RUNTIME_SCRIPT=/home/orangepi/test-rknpu-busy-wait.sh
  TEST_SECONDS=10       最长采样时间
  SAMPLE_INTERVAL=1     采样间隔（秒）；StarryOS 板测建议使用整数
  MAX_CPU_PERCENT=35    单进程 CPU 占用通过阈值
  CPU_CHECK_MODE=warn   CPU 超阈值时 warn、fail 或 off
  MIN_RUNTIME_MS=500    结果有效所需的最短运行时间
  CLK_TCK=100           /proc/<pid>/stat 每秒时钟滴答数
  AUTO_DETECT_CLK_TCK=no  是否调用 getconf 自动探测；板测建议保持 no
  RKNPU_DEVICE=/dev/dri/card1
  RKNPU_STATS_PATH=/proc/rknpu_stats
  REQUIRE_RKNPU_STATS=yes  必须校验内核 IRQ/等待计数器
  MIN_SLEEP_SAMPLES=0   至少采到多少次 S 状态；专用纯 NPU 测试建议设为 1

注意：runtime 后必须直接填写真正执行 NPU ioctl 的进程。若使用包装脚本、
后台子进程或包含大量 CPU 前后处理的程序，统计结果可能偏高或无效。
EOF
}

log() {
    printf '[RKNPU busy-wait test] %s\n' "$*"
}

die() {
    log "error: $*" >&2
    exit 1
}

require_command() {
    local name="$1"
    command -v "$name" >/dev/null 2>&1 || die "找不到命令：$name"
}

pass() {
    PASS_COUNT=$((PASS_COUNT + 1))
    printf '  PASS  %s\n' "$*"
}

fail() {
    FAIL_COUNT=$((FAIL_COUNT + 1))
    printf '  FAIL  %s\n' "$*" >&2
}

require_file() {
    local path="$1"
    if [[ -f "$path" ]]; then
        pass "存在 ${path#"$REPO_ROOT/"}"
    else
        fail "缺少 ${path#"$REPO_ROOT/"}"
    fi
}

require_contains() {
    local path="$1"
    local pattern="$2"
    local description="$3"
    if grep -Fq -- "$pattern" "$path"; then
        pass "$description"
    else
        fail "$description（未找到：$pattern）"
    fi
}

require_absent() {
    local path="$1"
    local pattern="$2"
    local description="$3"
    if grep -Fq -- "$pattern" "$path"; then
        fail "$description（发现禁止内容：$pattern）"
    else
        pass "$description"
    fi
}

require_order() {
    local path="$1"
    local first_pattern="$2"
    local second_pattern="$3"
    local description="$4"
    local first_line second_line

    first_line="$(grep -nF -- "$first_pattern" "$path" | head -n 1 | cut -d: -f1 || true)"
    second_line="$(grep -nF -- "$second_pattern" "$path" | head -n 1 | cut -d: -f1 || true)"
    if [[ -n "$first_line" && -n "$second_line" && "$first_line" -lt "$second_line" ]]; then
        pass "$description"
    else
        fail "$description"
    fi
}

print_summary() {
    log "检查完成：PASS=$PASS_COUNT FAIL=$FAIL_COUNT"
    (( FAIL_COUNT == 0 ))
}

source_test() {
    local core="$TGOSKITS_DIR/drivers/npu/rockchip-npu/src/ioctrl.rs"
    local platform="$TGOSKITS_DIR/platform/axplat-dyn/src/rknpu.rs"
    local starry="$TGOSKITS_DIR/os/StarryOS/kernel/src/pseudofs/dev/card1.rs"
    local procfs="$TGOSKITS_DIR/os/StarryOS/kernel/src/pseudofs/proc.rs"
    local hardware_test="$TGOSKITS_DIR/drivers/npu/rockchip-npu/tests/test.rs"

    log "执行源码回归检查"
    require_file "$core"
    require_file "$platform"
    require_file "$starry"
    require_file "$procfs"
    require_file "$hardware_test"

    require_contains "$starry" "wait_timeout_until" "StarryOS 使用 WaitQueue 阻塞等待"
    require_contains "$starry" "notify_one(false)" "IRQ 到来后唤醒一个等待任务"
    require_contains "$starry" "pub(crate) fn rknpu_stats()" "StarryOS 导出 RKNPU 运行时计数"
    require_contains "$procfs" '"rknpu_stats"' "procfs 提供 /proc/rknpu_stats"
    require_contains "$starry" "rknpu::submit_with_completion(args, &STARRY_RKNPU_COMPLETION)" \
        "StarryOS 提交路径使用 IRQ completion"
    require_absent "$starry" "rknpu::submit(args)" "StarryOS 不回退到轮询提交"
    require_contains "$platform" "unregister(*registered_irq)" "IRQ 部分注册失败时执行回滚"
    require_contains "$core" "RknpuError::NotSupported" "未实现的 NONBLOCK 不会伪装成阻塞提交"
    require_contains "$core" "if idx >= self.base.len()" "提交前检查 NPU 核心边界"
    require_contains "$hardware_test" "Duration::from_secs(5)" "裸机 IRQ 测试具有超时保护"
    require_order "$core" "completion.prepare(idx)" \
        "self.base[idx].submit_pc(&self.data, &job)?;" \
        "提交硬件命令前先准备 completion，避免丢失唤醒"

    print_summary
}

clippy_test() {
    [[ -d "$TGOSKITS_DIR" ]] || {
        log "找不到 tgoskits：$TGOSKITS_DIR"
        return 1
    }
    command -v cargo >/dev/null 2>&1 || {
        log "找不到 cargo，请在安装 Rust 的开发电脑上执行 clippy 模式"
        return 1
    }

    log "检查 rockchip-npu"
    (cd "$TGOSKITS_DIR" && cargo clippy -p rockchip-npu -- -D warnings)
    log "检查 axplat-dyn"
    (cd "$TGOSKITS_DIR" && cargo clippy -p axplat-dyn -- -D warnings)
    log "检查 StarryOS 的 rknpu 功能配置"
    (cd "$TGOSKITS_DIR" && cargo clippy -p starry-kernel --no-default-features --features rknpu)
    log "编译检查通过"
}

build_starry_image() {
    [[ -d "$TGOSKITS_DIR" ]] || die "找不到 tgoskits：$TGOSKITS_DIR"
    require_command cargo

    log "构建 StarryOS 镜像（board=$BOARD_NAME target=$TARGET）"
    (cd "$TGOSKITS_DIR" && cargo xtask starry quick-start "$BOARD_NAME" build)

    [[ -s "$KERNEL_BIN" ]] || die "构建后找不到内核二进制：$KERNEL_BIN"
    log "StarryOS 内核二进制：$KERNEL_BIN"
}

package_uimage() {
    require_command mkimage
    [[ -s "$KERNEL_BIN" ]] || die "找不到内核二进制：$KERNEL_BIN"
    [[ -f "$DTB_PATH" ]] || die "找不到设备树：$DTB_PATH"

    mkdir -p "$TFTP_DIR"
    log "生成 U-Boot uImage：$UIMAGE_PATH"
    mkimage -A arm64 -O linux -T kernel -C none \
        -a "$IMAGE_LOAD_ADDR" -e "$IMAGE_ENTRY_ADDR" \
        -n "StarryOS" \
        -d "$KERNEL_BIN" \
        "$UIMAGE_PATH"

    log "复制设备树到 TFTP 目录：$TFTP_DTB_PATH"
    cp "$DTB_PATH" "$TFTP_DTB_PATH"

    log "镜像产物："
    ls -lh "$UIMAGE_PATH" "$TFTP_DTB_PATH"
}

image_test() {
    build_starry_image
    package_uimage
}

start_board_network() {
    if [[ "$START_BOARD_NET" != "yes" ]]; then
        log "跳过 PC 端网络/TFTP 启动（START_BOARD_NET=$START_BOARD_NET）"
        return 0
    fi
    local host_script="$REPO_ROOT/scripts/board-net-host.sh"
    [[ -x "$host_script" ]] || die "找不到可执行脚本：${host_script#"$REPO_ROOT/"}"
    if (( EUID != 0 )) && command -v sudo >/dev/null 2>&1 && ! sudo -n true 2>/dev/null && [[ ! -t 0 ]]; then
        log "无法在非交互环境输入 sudo 密码；请在终端直接运行本脚本，或先执行 sudo -v，或设置 START_BOARD_NET=no"
        return 1
    fi
    log "启动 PC 端板卡网络和 TFTP 状态检查"
    "$host_script" start
}

deploy_test() {
    image_test
    start_board_network
}

print_next_steps() {
    printf '\n下一步：\n'
    printf '  1. 板子仍在 Linux 时复制测试脚本：\n'
    printf '     ./scripts/test-rknpu-busy-wait.sh board-script\n'
    printf '  2. 板子进入 U-Boot 后执行：run starry_boot\n'
    printf '  3. StarryOS 启动后，在板端执行 runtime 测试。\n'
    if (($# > 0)); then
        printf '     TEST_SECONDS=%s MAX_CPU_PERCENT=%s ./test-rknpu-busy-wait.sh runtime --' \
            "$TEST_SECONDS" "$MAX_CPU_PERCENT"
        printf ' %q' "$@"
        printf '\n'
    else
        printf '     ./test-rknpu-busy-wait.sh runtime -- <NPU测试程序> [参数...]\n'
    fi
    printf '\nTFTP 产物：\n'
    printf '  %s\n' "$UIMAGE_PATH"
    printf '  %s\n' "$TFTP_DTB_PATH"
}

install_board_script() {
    require_command scp
    require_command ssh
    [[ "$BOARD_RUNTIME_SCRIPT" =~ ^/[A-Za-z0-9._/-]+$ ]] || \
        die "BOARD_RUNTIME_SCRIPT 只能使用不含空格的绝对路径"

    local destination="$BOARD_USER@$BOARD_IP:$BOARD_RUNTIME_SCRIPT"
    log "复制板端 runtime 脚本：$destination"
    scp "$REPO_ROOT/scripts/test-rknpu-busy-wait.sh" "$destination"
    ssh "$BOARD_USER@$BOARD_IP" "chmod +x '$BOARD_RUNTIME_SCRIPT'"
    log "板端脚本已就绪：$BOARD_RUNTIME_SCRIPT"
}

onekey_test() {
    source_test
    if [[ "$ONEKEY_CLIPPY" == "yes" ]]; then
        clippy_test
    else
        log "跳过 clippy（需要时设置 ONEKEY_CLIPPY=yes）"
    fi
    deploy_test
    print_next_steps "$@"
}

boot_test() {
    [[ -d "$TGOSKITS_DIR" ]] || die "找不到 tgoskits：$TGOSKITS_DIR"
    require_command cargo

    local args=(xtask starry quick-start "$BOARD_NAME" run)
    if [[ -n "$UBOOT_SERIAL" ]]; then
        args+=(--serial "$UBOOT_SERIAL")
    fi
    if [[ -n "$UBOOT_BAUD" ]]; then
        args+=(--baud "$UBOOT_BAUD")
    fi

    log "通过 U-Boot runner 构建并启动 StarryOS：cargo ${args[*]}"
    (cd "$TGOSKITS_DIR" && cargo "${args[@]}")
}

now_ms() {
    if [[ -r /proc/uptime ]]; then
        local uptime seconds fraction
        read -r uptime _ </proc/uptime
        case "$uptime" in
            *.*)
                seconds="${uptime%%.*}"
                fraction="${uptime#*.}"
                ;;
            *)
                seconds="$uptime"
                fraction="0"
                ;;
        esac
        fraction="${fraction}000"
        fraction="${fraction:0:3}"
        printf '%d\n' "$((10#$seconds * 1000 + 10#$fraction))"
    else
        date '+%s000'
    fi
}

read_process_sample() {
    local pid="$1"
    local stat rest state stat_path ticks=0 thread_count=0 main_ticks
    [[ -r "/proc/$pid/stat" ]] || return 1
    stat="$(<"/proc/$pid/stat")"
    rest="${stat#*) }"
    set -- $rest
    [[ $# -ge 13 ]] || return 1
    state="$1"
    main_ticks=$(( ${12} + ${13} ))

    for stat_path in /proc/"$pid"/task/[0-9]*/stat; do
        [[ -r "$stat_path" ]] || continue
        stat="$(<"$stat_path")"
        rest="${stat#*) }"
        set -- $rest
        [[ $# -ge 13 ]] || continue
        ticks=$((ticks + ${12} + ${13}))
        thread_count=$((thread_count + 1))
    done
    if (( thread_count == 0 )); then
        ticks="$main_ticks"
    fi
    printf '%s %s\n' "$state" "$ticks"
}

read_rknpu_stats() {
    local line
    [[ -r "$RKNPU_STATS_PATH" ]] || return 1
    line="$(grep '^RKNPU_STATS ' "$RKNPU_STATS_PATH" | tail -n 1 || true)"
    [[ -n "$line" ]] || return 1
    printf '%s\n' "$line"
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

cleanup_runtime() {
    if [[ -n "$WORKLOAD_PID" ]] && kill -0 "$WORKLOAD_PID" 2>/dev/null; then
        kill -TERM "$WORKLOAD_PID" 2>/dev/null || true
        sleep 1
        kill -KILL "$WORKLOAD_PID" 2>/dev/null || true
    fi
}

runtime_test() {
    (($# > 0)) || {
        log "runtime 模式缺少 NPU 测试程序；请在 -- 后填写命令"
        usage
        return 2
    }
    [[ -e "$RKNPU_DEVICE" ]] || {
        log "找不到 $RKNPU_DEVICE；当前系统未加载 StarryOS RKNPU 设备"
        return 2
    }
    [[ -r /proc/self/stat && -r /proc/uptime ]] || {
        log "需要已挂载的 /proc，并支持 /proc/<pid>/stat 和 /proc/uptime"
        return 2
    }
    [[ "$TEST_SECONDS" =~ ^[0-9]+$ && "$TEST_SECONDS" -gt 0 ]] || {
        log "TEST_SECONDS 必须是正整数"
        return 2
    }
    [[ "$MAX_CPU_PERCENT" =~ ^[0-9]+$ ]] || {
        log "MAX_CPU_PERCENT 必须是非负整数"
        return 2
    }
    case "$CPU_CHECK_MODE" in
        warn|fail|off) ;;
        *)
            log "CPU_CHECK_MODE 必须是 warn、fail 或 off"
            return 2
            ;;
    esac
    [[ "$MIN_RUNTIME_MS" =~ ^[0-9]+$ && "$MIN_SLEEP_SAMPLES" =~ ^[0-9]+$ ]] || {
        log "MIN_RUNTIME_MS 和 MIN_SLEEP_SAMPLES 必须是非负整数"
        return 2
    }
    [[ "$SAMPLE_INTERVAL" =~ ^[0-9]+([.][0-9]+)?$ ]] &&
        awk -v value="$SAMPLE_INTERVAL" 'BEGIN { exit !(value > 0) }' || {
        log "SAMPLE_INTERVAL 必须是正数"
        return 2
    }

    local stats_before="" stats_after=""
    if ! stats_before="$(read_rknpu_stats)"; then
        if [[ "$REQUIRE_RKNPU_STATS" == "yes" ]]; then
            log "找不到有效的 $RKNPU_STATS_PATH；请确认已经启动本仓库新构建的 StarryOS 内核"
            return 2
        fi
        log "警告：未读取 RKNPU 内核计数器，只能进行 CPU 特征检查"
    fi

    if [[ "$AUTO_DETECT_CLK_TCK" == "yes" ]] && command -v getconf >/dev/null 2>&1; then
        local detected_hz
        detected_hz="$(getconf CLK_TCK 2>/dev/null || true)"
        [[ "$detected_hz" =~ ^[0-9]+$ && "$detected_hz" -gt 0 ]] && CLK_TCK="$detected_hz"
    fi

    trap cleanup_runtime EXIT INT TERM
    log "启动 NPU 测试程序：$*"
    "$@" &
    WORKLOAD_PID=$!

    local start_ms deadline_ms first_ticks=0 last_ticks=0 current_ticks now elapsed_ms
    local state sample
    local cpu_ticks cpu_ms cpu_percent samples=0 workload_rc=0 stopped_by_timer=0
    local running_samples=0 sleeping_samples=0 other_samples=0
    start_ms="$(now_ms)"
    deadline_ms=$((start_ms + TEST_SECONDS * 1000))
    if sample="$(read_process_sample "$WORKLOAD_PID" 2>/dev/null)"; then
        read -r state first_ticks <<<"$sample"
        last_ticks="$first_ticks"
    fi

    while kill -0 "$WORKLOAD_PID" 2>/dev/null; do
        if sample="$(read_process_sample "$WORKLOAD_PID" 2>/dev/null)"; then
            read -r state current_ticks <<<"$sample"
            last_ticks="$current_ticks"
            samples=$((samples + 1))
            case "$state" in
                R) running_samples=$((running_samples + 1)) ;;
                S) sleeping_samples=$((sleeping_samples + 1)) ;;
                *) other_samples=$((other_samples + 1)) ;;
            esac
        fi
        now="$(now_ms)"
        if (( now >= deadline_ms )); then
            stopped_by_timer=1
            break
        fi
        sleep "$SAMPLE_INTERVAL"
    done

    if (( stopped_by_timer )); then
        log "达到 ${TEST_SECONDS}s 采样时间，停止测试程序"
        cleanup_runtime
    fi
    wait "$WORKLOAD_PID" 2>/dev/null || workload_rc=$?
    WORKLOAD_PID=""
    trap - EXIT INT TERM

    if [[ -n "$stats_before" ]]; then
        stats_after="$(read_rknpu_stats || true)"
        [[ -n "$stats_after" ]] || {
            log "测试结束后无法读取 $RKNPU_STATS_PATH"
            return 2
        }
    fi

    now="$(now_ms)"
    elapsed_ms=$((now - start_ms))
    cpu_ticks=$((last_ticks - first_ticks))
    (( cpu_ticks < 0 )) && cpu_ticks=0
    cpu_ms=$((cpu_ticks * 1000 / CLK_TCK))
    if (( elapsed_ms > 0 )); then
        cpu_percent=$((cpu_ms * 100 / elapsed_ms))
    else
        cpu_percent=100
    fi

    printf '\n测试结果：\n'
    printf '  PID采样次数： %d\n' "$samples"
    printf '  运行状态采样： R=%d S=%d other=%d\n' \
        "$running_samples" "$sleeping_samples" "$other_samples"
    printf '  墙钟时间：    %d ms\n' "$elapsed_ms"
    printf '  CPU时间：     %d ms\n' "$cpu_ms"
    printf '  CPU占用比例： %d%%\n' "$cpu_percent"
    printf '  通过阈值：    <= %d%%\n' "$MAX_CPU_PERCENT"

    if (( elapsed_ms < MIN_RUNTIME_MS || samples < 2 )); then
        log "结果无效：程序运行太短。请增加推理循环次数或使用持续运行的 NPU 测试程序。"
        return 2
    fi
    if (( ! stopped_by_timer && workload_rc != 0 )); then
        log "FAIL：NPU 测试程序异常退出，状态码=$workload_rc"
        return 1
    fi
    if (( sleeping_samples < MIN_SLEEP_SAMPLES )); then
        log "FAIL：S 状态采样次数少于 MIN_SLEEP_SAMPLES=$MIN_SLEEP_SAMPLES"
        return 1
    fi
    if (( cpu_percent > MAX_CPU_PERCENT )); then
        case "$CPU_CHECK_MODE" in
            fail)
                log "FAIL：CPU 占用超过阈值。请确认程序主要耗时在 NPU ioctl，而不是 CPU 前后处理。"
                return 1
                ;;
            warn)
                log "警告：CPU 占用超过阈值；完整应用的解码/后处理会抬高该值，IRQ 计数仍会独立校验"
                ;;
            off) ;;
        esac
    fi

    if [[ -n "$stats_before" ]]; then
        local submit_delta submit_success_delta submit_error_delta irq_delta
        local wait_delta wakeup_delta fallback_delta timeout_delta unexpected_irq_delta
        submit_delta="$(stats_delta "$stats_before" "$stats_after" submit || true)"
        submit_success_delta="$(stats_delta "$stats_before" "$stats_after" submit_success || true)"
        submit_error_delta="$(stats_delta "$stats_before" "$stats_after" submit_error || true)"
        irq_delta="$(stats_delta "$stats_before" "$stats_after" irq || true)"
        wait_delta="$(stats_delta "$stats_before" "$stats_after" wait || true)"
        wakeup_delta="$(stats_delta "$stats_before" "$stats_after" wakeup || true)"
        fallback_delta="$(stats_delta "$stats_before" "$stats_after" fallback || true)"
        timeout_delta="$(stats_delta "$stats_before" "$stats_after" timeout || true)"
        unexpected_irq_delta="$(stats_delta "$stats_before" "$stats_after" unexpected_irq || true)"

        local irq_registered irq_mode
        irq_registered="$(stats_value "$stats_after" irq_registered || true)"
        irq_mode="$(stats_value "$stats_after" irq_mode || true)"
        printf '  RKNPU计数增量： submit=%s success=%s error=%s irq=%s wait=%s wakeup=%s fallback=%s timeout=%s unexpected_irq=%s\n' \
            "${submit_delta:-?}" "${submit_success_delta:-?}" "${submit_error_delta:-?}" \
            "${irq_delta:-?}" "${wait_delta:-?}" "${wakeup_delta:-?}" \
            "${fallback_delta:-?}" "${timeout_delta:-?}" "${unexpected_irq_delta:-?}"

        if [[ -z "$submit_delta" || -z "$submit_success_delta" || -z "$submit_error_delta" ||
              -z "$irq_delta" || -z "$wait_delta" || -z "$wakeup_delta" ||
              -z "$fallback_delta" || -z "$timeout_delta" || -z "$unexpected_irq_delta" ]]; then
            log "FAIL：RKNPU_STATS 缺少字段或计数器发生回退"
            return 1
        fi
        if (( submit_delta == 0 || submit_success_delta != submit_delta || submit_error_delta != 0 )); then
            log "FAIL：NPU 提交计数不符合预期"
            return 1
        fi
        if (( irq_delta == 0 || wait_delta == 0 || wakeup_delta != wait_delta )); then
            log "FAIL：没有形成完整的 IRQ 等待/唤醒闭环"
            return 1
        fi
        if (( fallback_delta != 0 || timeout_delta != 0 || unexpected_irq_delta != 0 )); then
            log "FAIL：检测到轮询回退、等待超时或异常中断"
            return 1
        fi
        if [[ "$irq_registered" != "1" || "$irq_mode" != "irq" ]]; then
            log "FAIL：RKNPU 中断未注册或当前不是 IRQ 模式"
            return 1
        fi
    fi

    log "PASS：NPU 提交通过 IRQ 完成，任务发生等待/唤醒，且未表现出持续忙等待特征"
}

main() {
    local mode="${1:-source}"
    [[ $# -gt 0 ]] && shift
    case "$mode" in
        source)
            source_test
            ;;
        clippy)
            clippy_test
            ;;
        all)
            source_test
            clippy_test
            ;;
        image|package)
            image_test
            ;;
        deploy)
            deploy_test
            ;;
        board-script)
            install_board_script
            ;;
        onekey|onekey-test)
            [[ "${1:-}" == "--" ]] && shift
            onekey_test "$@"
            ;;
        boot)
            boot_test
            ;;
        runtime)
            [[ "${1:-}" == "--" ]] && shift
            runtime_test "$@"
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

main "$@"
