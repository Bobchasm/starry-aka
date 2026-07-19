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
SAMPLE_INTERVAL="${SAMPLE_INTERVAL:-0.10}"
MAX_CPU_PERCENT="${MAX_CPU_PERCENT:-35}"
MIN_RUNTIME_MS="${MIN_RUNTIME_MS:-500}"
CLK_TCK="${CLK_TCK:-100}"
RKNPU_DEVICE="${RKNPU_DEVICE:-/dev/dri/card1}"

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
  scripts/test-rknpu-busy-wait.sh runtime -- <NPU测试程序> [参数...]

模式：
  source   检查源码是否仍使用 WaitQueue + IRQ 唤醒，并防止轮询回退
  clippy   编译检查 rockchip-npu、axplat-dyn 和 StarryOS rknpu 配置
  all      依次执行 source 和 clippy（开发电脑执行）
  runtime  在启动了新内核的 StarryOS 板子上运行 NPU 程序并测量 CPU 占用

板端示例：
  TEST_SECONDS=15 MAX_CPU_PERCENT=35 \
    ./test-rknpu-busy-wait.sh runtime -- /path/to/npu_test model.rknn

可调参数：
  TEST_SECONDS=10       最长采样时间
  SAMPLE_INTERVAL=0.10  采样间隔（秒）
  MAX_CPU_PERCENT=35    单进程 CPU 占用通过阈值
  MIN_RUNTIME_MS=500    结果有效所需的最短运行时间
  CLK_TCK=100           /proc/<pid>/stat 每秒时钟滴答数
  RKNPU_DEVICE=/dev/dri/card1

注意：runtime 后必须直接填写真正执行 NPU ioctl 的进程。若使用包装脚本、
后台子进程或包含大量 CPU 前后处理的程序，统计结果可能偏高或无效。
EOF
}

log() {
    printf '[RKNPU busy-wait test] %s\n' "$*"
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
    local hardware_test="$TGOSKITS_DIR/drivers/npu/rockchip-npu/tests/test.rs"

    log "执行源码回归检查"
    require_file "$core"
    require_file "$platform"
    require_file "$starry"
    require_file "$hardware_test"

    require_contains "$starry" "wait_timeout_until" "StarryOS 使用 WaitQueue 阻塞等待"
    require_contains "$starry" "notify_one(false)" "IRQ 到来后唤醒一个等待任务"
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

now_ms() {
    if [[ -r /proc/uptime ]]; then
        awk '{ printf "%.0f\n", $1 * 1000 }' /proc/uptime
    else
        date '+%s000'
    fi
}

read_cpu_ticks() {
    local pid="$1"
    local stat rest
    [[ -r "/proc/$pid/stat" ]] || return 1
    stat="$(<"/proc/$pid/stat")"
    rest="${stat#*) }"
    set -- $rest
    [[ $# -ge 13 ]] || return 1
    printf '%s\n' "$(( ${12} + ${13} ))"
}

cleanup_runtime() {
    if [[ -n "$WORKLOAD_PID" ]] && kill -0 "$WORKLOAD_PID" 2>/dev/null; then
        kill -TERM "$WORKLOAD_PID" 2>/dev/null || true
        sleep 0.1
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

    if command -v getconf >/dev/null 2>&1; then
        local detected_hz
        detected_hz="$(getconf CLK_TCK 2>/dev/null || true)"
        [[ "$detected_hz" =~ ^[0-9]+$ && "$detected_hz" -gt 0 ]] && CLK_TCK="$detected_hz"
    fi

    trap cleanup_runtime EXIT INT TERM
    log "启动 NPU 测试程序：$*"
    "$@" &
    WORKLOAD_PID=$!

    local start_ms deadline_ms first_ticks last_ticks current_ticks now elapsed_ms
    local cpu_ticks cpu_ms cpu_percent samples=0 workload_rc=0 stopped_by_timer=0
    start_ms="$(now_ms)"
    deadline_ms=$((start_ms + TEST_SECONDS * 1000))
    first_ticks="$(read_cpu_ticks "$WORKLOAD_PID" || printf '0\n')"
    last_ticks="$first_ticks"

    while kill -0 "$WORKLOAD_PID" 2>/dev/null; do
        now="$(now_ms)"
        if (( now >= deadline_ms )); then
            stopped_by_timer=1
            break
        fi
        if current_ticks="$(read_cpu_ticks "$WORKLOAD_PID" 2>/dev/null)"; then
            last_ticks="$current_ticks"
            samples=$((samples + 1))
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
    if (( cpu_percent <= MAX_CPU_PERCENT )); then
        log "PASS：等待 NPU 完成期间没有表现出持续占满 CPU 的忙等待特征"
        return 0
    fi

    log "FAIL：CPU 占用超过阈值。请确认程序主要耗时在 NPU ioctl，而不是 CPU 前后处理。"
    return 1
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
