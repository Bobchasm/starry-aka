# StarryOS 优先级调度移植说明

本文档记录从 `tennis-test` 搬入 `feat-queue` 的调度相关优化。当前分支仍以新 `main/base` 为系统和用户程序基线，只补充调度器能力，不回退应用程序、RKNPU、UART 或启动流程。

## 改动范围

核心实现：

| 路径 | 内容 |
| --- | --- |
| `tgoskits/components/axsched/src/round_robin.rs` | 将普通 RR ready queue 改为按优先级分组的 priority-aware RR |
| `tgoskits/components/axsched/src/lib.rs` | 为 `BaseScheduler` 增加 `should_preempt` 钩子 |
| `tgoskits/os/arceos/modules/axtask/src/run_queue.rs` | 支持按优先级入队、更新指定任务优先级 |
| `tgoskits/os/arceos/modules/axtask/src/api.rs` | 暴露 `spawn_task_with_priority` 和 `set_task_priority` |
| `tgoskits/os/StarryOS/kernel/src/task/mod.rs` | 为线程保存 POSIX 调度策略和优先级 |
| `tgoskits/os/StarryOS/kernel/src/syscall/task/schedule.rs` | 实现 `sched_*` 相关 syscall 的状态维护和校验 |

验证用例：

| 路径 | 内容 |
| --- | --- |
| `tgoskits/test-suit/starryos/normal/qemu-smp1/scheduler-api` | 调度 syscall 参数、权限、继承验证 |
| `tgoskits/test-suit/starryos/normal/qemu-smp1/scheduler-priority` | 优先级顺序、抢占和延迟验证 |

## 设计说明

RR 调度器现在按优先级维护多个 ready queue。优先级范围为 `0..=99`，数值越大越先被选中。同一优先级内仍保持 round-robin 行为。

StarryOS 用户态接口支持：

| syscall | 当前行为 |
| --- | --- |
| `sched_getscheduler` | 返回线程保存的调度策略 |
| `sched_setscheduler` | 校验策略和优先级后更新线程状态和调度器优先级 |
| `sched_getparam` | 返回线程调度优先级 |
| `sched_setparam` | 在当前策略下更新优先级 |
| `sched_get_priority_min/max` | 返回 `SCHED_OTHER` 和 `SCHED_RR` 的优先级范围 |

策略限制：

| 策略 | 优先级 |
| --- | --- |
| `SCHED_OTHER` | 只能为 `0` |
| `SCHED_RR` | `1..=99` |

权限模型暂按 StarryOS 当前 credential 能力实现：只有 `euid == 0` 的线程可以切换到 `SCHED_RR`。普通用户可以保持 `SCHED_OTHER`。

## 与机器人链路的关系

这次移植不改变 `aka-rk3588/tennis` 的状态机和控制参数。它提供的是系统层能力：后续如果要把采集、推理、控制拆成多个线程，可以通过 `SCHED_RR` 为控制线程、推理线程设置不同优先级，减少关键控制路径被普通任务拖慢的概率。

当前 StarryOS 已能稳定运行应用程序，但实时抓球效果仍受 NPU、UVC、调度和整体延迟影响。该分支只完成调度能力补充，不宣称已经解决完整抓球实时性问题。

## 建议验证

优先运行已有 Rust 单元测试：

```bash
cd /home/bobchasm/os/project3136859-381631/tgoskits/components/axsched
cargo test
```

StarryOS syscall 验证使用 QEMU 测试套件，不需要 Orange Pi 硬件：

```bash
cd /home/bobchasm/os/project3136859-381631/tgoskits
cargo xtask starry test qemu --arch x86_64 -g normal -c scheduler-api
cargo xtask starry test qemu --arch x86_64 -g normal -c scheduler-priority
```

测试配置位于：

```text
tgoskits/test-suit/starryos/normal/qemu-smp1/scheduler-api/qemu-x86_64.toml
tgoskits/test-suit/starryos/normal/qemu-smp1/scheduler-priority/qemu-x86_64.toml
```

`scheduler-priority` 也带有 `qemu-aarch64.toml`，可用于 AArch64 QEMU 验证：

```bash
cargo xtask starry test qemu --arch aarch64 -g normal -c scheduler-priority
```
