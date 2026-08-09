# NPU 时钟与 RR 调度

- NPU clock gate 与频率配置
- RR 调度优先级配置

## 背景

抓球程序的一次主循环大致包含：

1. 摄像头采集图像
2. JPEG 解码和预处理
3. 调用 RKNN runtime 提交 NPU 推理
4. 获取 NPU 输出
5. 后处理得到球的位置
6. 状态机决策
7. 通过串口控制底盘和机械臂

性能瓶颈主要体现在方面：

- `rknn_run` 耗时高：NPU 推理阶段慢，导致小车看到的是较旧的画面。
- 循环总耗时和尾延迟高：即使平均值能接受，某些帧耗时过长，也会让动作出现延迟和抖动。

抓球是一个实时控制问题。小车不是只需要识别对一次球，而是需要持续基于最新画面修正方向和距离。如果一轮循环过慢，小车会基于过时画面运动，表现为：

- 远处看到球但转向不充分
- 已经接近球后仍继续前进
- 左右调整慢，容易错过最佳抓取姿态
- Linux 能抓到，但 Starry 使用同一用户程序效果明显变差

需要着重降低每轮循环的耗时，尤其是 NPU 推理耗时和关键阶段调度延迟。

## 一、NPU Clock Gate 与频率优化

### 1. Clock Gate

SoC 内部有很多硬件模块，例如 CPU、NPU、GPU、UART、USB、内存总线等。每个模块工作都需要时钟信号。

Clock gate 可以理解为某个硬件模块或子模块的“时钟开关”。

- 电源域打开：表示硬件模块有电。
- clock gate 打开：表示硬件模块真的获得时钟，可以正常、高效地工作。

只打开电源域，并不一定代表所有相关子模块的时钟都已经完整打开。对于 RK3588 的 NPU 来说，除了 NPU 计算核心本身，还涉及：

- NPU0/NPU1/NPU2 各个子核心的 ACLK/HCLK
- NPU root clock
- NPU DSU clock
- NPU timer
- NPU GRF/PVTM/CM0 等控制相关 clock
- NPU watchdog clock

如果某些 clock 没有打开或处于保守状态，NPU 仍然可能“能跑”，但运行效率会很差。表面上看 `rknn_run` 正常返回，实际每次推理可能需要等待较长时间。

### 2. 打开更多 NPU Clock Gate

RKNN runtime 调用 NPU 时，不只是让计算核心执行算子，还需要进行输入输出缓冲区访问、任务提交、中断或轮询等待、内部控制寄存器访问等操作。

这些路径可能依赖 NPU 子模块和总线 clock。例如：

- ACLK 影响高性能总线访问
- HCLK 影响寄存器或低速控制路径
- root clock 影响 NPU 子系统的公共路径
- timer/CM0/GRF 相关 clock 可能影响 NPU 内部控制逻辑

如果这些 clock 没有完整配置，可能出现：

- NPU 计算核心频率不高
- NPU 访问内存或寄存器路径慢
- runtime 提交任务后等待时间长
- 某些阶段偶发抖动

因此这次优化在 Starry 的 RKNPU 驱动初始化阶段，主动打开更多 NPU 相关 clock gate，让 NPU 子系统处在更完整的工作状态。

相关代码位置：

```text
tgoskits/platform/axplat-dyn/src/drivers/rknpu/mod.rs
```

### 3. NPU 频率

NPU 频率表示 NPU 执行计算时的时钟速度。频率越高，在其他条件相同的情况下，单位时间内可以完成更多计算。

这次优化中，Starry 的 RKNPU 初始化会设置 NPU DSU 目标频率：

```text
rknpu.freq_mhz=800
```

也就是目标 800 MHz。

如果之前 NPU 实际运行在更低频率，例如 600 MHz 或更保守的默认频率，那么同一个 YOLO 模型的推理耗时会明显变长。提高频率后，最直接影响的是 CSV 中的：

```text
rknn_run_us
```

这个字段下降，说明 NPU 真正执行推理的时间变短。

**本次：**

内核 RKNPU 驱动新增了可配置的 clock profile 和频率参数。

启动参数：

```text
rknpu.clock_profile=full|no-wdt|dts|dts-root|off
rknpu.freq_mhz=600|800|其他正整数
```

各 profile 含义：

| 配置 | 含义 |
| --- | --- |
| `full` | 当前快版本，启用较完整的 NPU 相关 clock gate |
| `no-wdt` | 在 `full` 基础上去掉 NPU watchdog clock |
| `dts` | 只启用 Linux DTS RKNPU 节点中声明的核心 clock |
| `dts-root` | `dts` 基础上额外启用 `HCLK_NPU_ROOT` |
| `off` | 不额外启用 NPU clock gate，仅保留原有路径 |

默认配置是：

```text
rknpu.clock_profile=full rknpu.freq_mhz=800
```

### 5. 多个 Profile

性能提升很明显时，不能只说“优化后变快了”，还要确认到底是哪一项起作用。

因此设计了多个 profile 用来拆分变量：

- `full800`：完整 clock gate + 800 MHz
- `full600`：完整 clock gate + 600 MHz
- `dts800`：接近 Linux DTS 的 clock gate + 800 MHz
- `dts-root800`：DTS clock gate + root clock + 800 MHz
- `no-wdt800`：完整 clock gate 但去掉 watchdog clock + 800 MHz

分析方法：

- 如果 `full800` 明显快于 `full600`，说明频率提升贡献大。
- 如果 `full800` 明显快于 `dts800`，说明额外打开的 clock gate 贡献大。
- 如果 `no-wdt800` 与 `full800` 性能接近，但系统更稳定，说明 watchdog clock 可能不适合打开。
- 如果 `dts-root800` 明显快于 `dts800`，说明 `HCLK_NPU_ROOT` 对 NPU 子系统路径比较关键。

这样可以把“性能提升很多”拆成可解释、可复现的结论。

### 6. 可能的风险

打开更多 clock gate 和提高频率会增加硬件工作强度，可能带来：

- 功耗增加
- 发热增加
- 对供电稳定性要求更高
- 某些不该由 Starry 控制的 clock 被打开后，引入硬复位风险

之前测试中出现过“跑着跑着系统自动重启”的现象。它不像普通 panic，更像硬件层面的复位。因此目前重点怀疑：

- NPU watchdog clock 是否不应被打开
- NPU 高频运行时供电或温度是否不足
- clock gate 配置是否和 RK3588 Linux DTS/驱动期望不一致

`no-wdt` profile 就是为排查这个问题加入的。

## 二、RR 调度优先级优化

### 1. 调度

操作系统同时运行多个任务。调度器负责决定哪个任务先运行、运行多久、什么时候切换到别的任务。

普通任务通常使用默认调度策略。默认策略比较公平，适合一般程序，但不一定适合实时控制。

抓球程序的关键路径包括：

- 图像采集
- 解码和预处理
- NPU 推理提交与等待
- 状态机决策
- 串口控制底盘和机械臂

这些阶段如果被其他任务频繁打断，就会导致同一轮循环耗时变长，或者不同轮之间耗时抖动很大。

### 2. RR 调度

RR 是 Round-Robin 的缩写，可以理解为一种实时调度策略。

在 Linux/Starry 的语义中，RR 调度通常配合优先级使用：

- 优先级高的任务更容易先运行
- 同一优先级的实时任务按时间片轮转
- 相比普通调度，RR 更适合对响应时间敏感的任务

这里的 RR 不是我们从零实现的新调度器。系统里已有相关调度能力，我们是在用户程序中主动调用调度接口，让关键阶段进入更高优先级的运行窗口。

### 3. RR 优化的目标

RR 优化不直接提升 NPU 算力。

它主要优化：

- 关键阶段不容易被打断
- 每轮循环耗时更稳定
- 高分位延迟降低
- 动作响应更及时

也就是说，RR 不一定让 `rknn_run_us` 平均值大幅下降，但可能改善：

```text
loop_total_us
actuation_us
capture_wait_us
整体 p90/p95/p99 延迟
```

对于抓球来说，高分位延迟很重要。平均一轮 300 ms 但偶尔 1500 ms，会让小车突然基于过时画面做动作，效果仍然很差。

### 4. RR 使用

应用程序新增了运行模式：

```text
TENNIS_PERF_MODE=baseline|npu0|rr|aggressive
```

其中和 RR 相关的是：

| 配置 | 含义 |
| --- | --- |
| `baseline` | 不主动启用 RR，不强制 NPU 核 |
| `npu0` | 只强制 NPU core0，不主动启用 RR |
| `rr` | 启用 RR 调度窗口，不强制 NPU 核 |
| `aggressive` | 强制 NPU core0，同时启用 RR 调度窗口 |

当前 RR 默认优先级为：

```text
perception_priority = 30
motor_priority = 50
```

其中：

- perception 表示感知路径，包括采集、解码、推理等关键阶段。
- motor 表示底盘动作发送路径。
- motor 优先级更高，是为了让已经做出的动作指令尽快发出去。

程序启动时会输出类似：

```text
LIVE_PERF_CONFIG mode=aggressive npu_cores=0 perception_priority=30 motor_priority=50 verified=1
```

这表示配置已经生效并完成读回验证。
