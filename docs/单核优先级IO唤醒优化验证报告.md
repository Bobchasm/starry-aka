# 单核优先级 I/O 与底盘动作时序优化验证报告

## 1. 目标与结论

本阶段不处理已经确认存在、但不影响数据落盘的后台进程退出 panic，也不启用 RK3588 多核。目标是验证一个更直接的假设：单核 StarryOS 中，关键电机任务从 UART/I/O 等待中醒来后，能否依据固定优先级立即抢占普通 UVC/NPU 任务。

结论：机制验证和 RK3588 板端验收均已通过。QEMU 中优先级 50 的 I/O 等待者由优先级 0 的任务唤醒后，连续 32 次都在通知者返回用户态前完成抢占。合成竞争负载下，优先级路径的唤醒延迟 p50 为 59 μs、p99 为 176 μs；普通优先级路径约为 150 ms。板端完整 UVC + RKNPU + 双轮电机流程中，动作幅度过大问题已消失，启动、识别和控制输出正常。

## 2. 实现范围

### 内核

`axtask::unblock_task()` 在本地 CPU 唤醒任务后执行以下判断：

- 原调用方传入 `resched=true` 时，继续保持强制重调度语义；
- 使用优先级 RR 时，即使 I/O waker 传入 `false`，只要 ready queue 中存在比当前任务更高优先级的任务，也设置 `preempt_pending`；
- 同优先级和更低优先级唤醒保持旧行为；
- 远端 CPU 唤醒仍不立即抢占，因为当前 RK3588 平台尚未实现可用的 reschedule IPI。

因此没有把 RKNPU、UVC 或 UART 中的 `notify_one(false)` 全部粗暴改为 `true`，也没有关闭摄像头。

### 用户态测试工具

`tennis bench-motor` 新增：

```text
--sched-priority 0..99
```

- 不传参数：继承原策略，保持兼容；
- `0`：显式设置并回读 `SCHED_OTHER 0`；
- `1..99`：设置并回读 `SCHED_RR`；
- 设置或回读不一致时测试直接失败；
- CSV 新增 `sched_policy,sched_priority`，防止把未生效的实验误记为实时优先级实验。

完整抓球流程可通过 `TENNIS_SCHED_PRIORITY=0..99` 设置底盘动作窗口的策略。程序先验证该优先级能够设置并正确回读，随后在 UVC/RKNN 创建工作线程前恢复为 `SCHED_OTHER 0`；只有每次底盘 `SET → pulse sleep → STOP` 的控制窗口进入 RR，动作结束后恢复普通优先级。启动日志通过 `LIVE_MOTOR_SCHED ... scope=action-window verified=1` 确认。不设置环境变量时保持原行为。

UART 电机协议仍使用固件支持的逐轮命令，但启动和停止均改为先连续发送 M1/M2 两个帧，再按请求顺序读取两个 ACK。这样第一条 ACK 的调度延迟不会继续推迟第二个轮子的命令发送。
动作脉冲使用从 SET 开始计算的绝对截止时间：SET/ACK 已消耗的时间从后续 sleep 中扣除，避免在 ACK 长尾之后再次完整睡满请求时长。CSV 使用 `pulse_overshoot_us` 直接表示较长一侧的主机活动时间超出请求脉冲多少。

## 3. 本地验证记录

### 3.1 调度器与任务系统

| 验证项                                               | 结果                                            |
| ---------------------------------------------------- | ----------------------------------------------- |
| `cargo test -p ax-sched`                           | 15 项单测 + 1 项文档测试通过                    |
| `cargo test -p ax-task --features sched-fifo,test` | 6 项单测 + 1 项文档测试通过                     |
| `cargo xtask clippy --package ax-task`             | 14 种 feature 组合全部通过，启用`-D warnings` |

宿主机 `ax-task` 的 `sched-rr` 测试模式本身无法模拟真实抢占计数，因此关键语义放到 StarryOS QEMU 用户态用例验证，没有放宽内核断言。

### 3.2 StarryOS 单核 QEMU

命令：

```bash
cargo xtask starry test qemu --arch x86_64 -g normal -c scheduler-priority
```

关键输出：

```text
SCHED_BENCH,priority_io_wakeup_preempted,1
SCHED_BENCH,priority_io_wakeup_samples,32
SCHED_BENCH,baseline_latency_p50_us,149986
SCHED_BENCH,baseline_latency_p99_us,150248
SCHED_BENCH,priority_latency_p50_us,59
SCHED_BENCH,priority_latency_p99_us,176
SCHED_PRIORITY_TESTS_PASSED
```

`background_iterations` 只用于确认后台任务没有完全饿死，不能直接当吞吐量比较，因为两条延迟测试的总运行时间不同。

### 3.3 RK3588 产物

| 产物                                                                    | SHA-256                                                              |
| ----------------------------------------------------------------------- | -------------------------------------------------------------------- |
| `aka-rk3588/build/tennis`                                             | `5f83e9b599d337a75127c176f44fa901a1745cd766f2334aa3bca6addc0c65a1` |
| `tgoskits/target/aarch64-unknown-none-softfloat/release/starryos.bin` | `17c116fdbd0f9be2bad7e2efad4d41f0df6038e3979f98f16b6dc10da24580e2` |

`tennis` 已交叉编译为 AArch64 ELF，StarryOS 已按 Orange Pi 5 Plus、`smp=1`、RKNPU 配置完成 release 构建。宿主机不能直接执行该 `tennis`：现有交叉 sysroot 的 glibc 低于板端 runtime library 要求；这不影响板端部署，但 CLI 和真实 UART 行为需在板上验证。

## 4. RK3588 板端验收

使用第 3.3 节列出的内核、AArch64 `tennis`、模型和配置，在 StarryOS 中以前台单进程运行完整流程：

```bash
cd /home/orangepi/starry/app
export LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib
TENNIS_SCHED_PRIORITY=50 ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

启动日志确认了新的作用域，而不是旧的整进程 RR：

```text
LIVE_MOTOR_SCHED requested_priority=50 action_policy=2 action_priority=50 idle_policy=0 idle_priority=0 scope=action-window verified=1
MOTOR_UART_IO mode=paired
```

板端实测结果：摄像头、RKNPU、底盘和机械臂均正常初始化，完整跑动过程中原有的动作幅度过大问题消失，动作输出符合预期。该验收是现场功能验收，没有伪造为微秒级定量数据；已有分段 CSV 负责证明旧版本的 UART ACK 等待会被叠加到动作脉冲，本次实测负责确认修复后的整车行为。

## 5. 保留边界

- 当前验证基于单核 StarryOS；多核仍缺少远端 reschedule IPI，不应直接宣称具备跨核实时抢占语义。
- RR 50 只用于短暂底盘动作窗口。若 UART 固件异常导致长时间超时，该窗口仍可能暂时压缩普通任务的 CPU 时间。
- 成对 UART 帧默认启用。若更换控制器固件后不支持连续帧，可设置 `TENNIS_MOTOR_PAIRED_IO=0` 回退到逐轮命令模式。
- 后台进程退出 panic 与本次动作时序修复无关；本次验收使用前台单进程，不把失败的后台回收试验纳入性能结论。
