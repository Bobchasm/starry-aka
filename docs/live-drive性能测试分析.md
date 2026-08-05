# Live Drive 性能测试分析

## 数据来源

测试数据位于：

```text
data/
```

包含以下 CSV：

```text
bench-live-drive_linux.csv
bench-live-drive_starry_baseline.csv
bench-live-drive_starry_queue.csv
bench-live-drive_starry_memory.csv
bench-live-drive_starry_npu0.csv
bench-live-drive-npu01.csv
bench-live-drive-npu012.csv
bench-live-drive_starry_npu012-fp16.csv
```

所有文件均为 `bench-live --mode drive --repeat 100` 的整流程数据。

说明：这些测试并非严格同一现场条件，球的位置、电量、动作过程可能不同。以下分析主要用于识别性能瓶颈和优化趋势。

## 指标口径

主要关注以下指标：

| 指标 | 含义 |
|---|---|
| `decode_preprocess_us` | MJPEG 解码和 letterbox 预处理 |
| `inputs_set_us` | RKNN 输入设置 |
| `rknn_run_us` | RKNN 推理主体 |
| `outputs_get_us` | RKNN 输出获取 |
| `postprocess_us` | YOLO 输出解析和 NMS |
| `actuation_us` | 电机或机械臂动作 |
| `total_us` | 单轮闭环总耗时 |

为避免机械臂抓取动作的 7 秒级耗时拉偏结论，闭环对比重点参考“排除 `grab` 动作后的 `loop_total`”。

## 总体结论

Linux 和 Starry 的核心差距仍在 `rknn_run_us`。

Linux 的非抓取闭环 p50 约为 266 ms，而 Starry 当前最好结果仍约为 1346 ms。只要 Starry 单轮视觉闭环仍在 1 秒以上，小车就会表现为：

- 对球有反应，但修正慢。
- 走到球附近后朝向不够正。
- 近距离微调滞后，容易错过抓取窗口。

因此，后续优化重点仍应放在 Starry 底层 NPU、内存、DMA/cache 和等待路径，而不是优先修改抓球参数。

## 分阶段结果

| 测试 | `rknn_run` p50 | 非抓取 `loop_total` p50 | 结论 |
|---|---:|---:|---|
| Linux | 157 ms | 266 ms | 基准目标 |
| Starry baseline | 1759 ms | 2070 ms | Starry 初始可运行基线 |
| Starry queue | 1759 ms | 2073 ms | 队列相关修改未降低推理主体耗时 |
| Starry memory | 2123 ms | 2441 ms | 当前数据中反而变慢 |
| Starry npu0 | 1017 ms | 1346 ms | 当前 CSV 中 Starry 最优 |
| Starry npu01 | 2734 ms | 2984 ms | 当前数据中变慢 |
| Starry npu012 | 2848 ms | 3122 ms | 当前数据中变慢 |
| Starry npu012 + fp16 | 2722 ms | 2977 ms | FP16 未降低推理主体耗时 |

## Baseline

`bench-live-drive_starry_baseline.csv`

关键数据：

```text
rknn_run p50 ~= 1759 ms
非抓取 loop_total p50 ~= 2070 ms
decode p50 ~= 29 ms
inputs_set p50 ~= 82 ms
```

这说明 Starry 基线可以稳定跑整流程，但视觉闭环频率远低于 Linux。

在这个闭环频率下，控制逻辑每隔约 2 秒才能根据新画面修正一次动作。远距离追球时，小车会明显滞后；近距离时，横向对准也容易过慢。

## Queue 优化

`bench-live-drive_starry_queue.csv`

关键数据：

```text
rknn_run p50 ~= 1759 ms
非抓取 loop_total p50 ~= 2073 ms
```

与 baseline 基本一致。当前数据看不出队列修改降低了推理主体耗时。

该方向可能改善调度结构或动作时序，但不是当前 `rknn_run` 瓶颈的主要解法。

## Memory 优化

`bench-live-drive_starry_memory.csv`

关键数据：

```text
rknn_run p50 ~= 2123 ms
非抓取 loop_total p50 ~= 2441 ms
```

当前数据比 baseline 更慢。可能原因包括：

- 内存管理修改未命中 RKNN 关键路径。
- 增加了额外同步或清理开销。
- 测试环境和电量差异影响结果。

该分支优化不能仅凭思路保留，需要继续用纯 NPU benchmark 验证是否真的改善 buffer 生命周期。

## NPU Core 测试

### npu0

`bench-live-drive_starry_npu0.csv`

关键数据：

```text
rknn_run p50 ~= 1017 ms
非抓取 loop_total p50 ~= 1346 ms
```

这是当前 CSV 中 Starry 最好的结果。相比 baseline，`rknn_run` 下降明显。

当前数据支持优先继续验证 `--npu-cores 0`。

### npu01 / npu012

`bench-live-drive-npu01.csv`

```text
rknn_run p50 ~= 2734 ms
非抓取 loop_total p50 ~= 2984 ms
```

`bench-live-drive-npu012.csv`

```text
rknn_run p50 ~= 2848 ms
非抓取 loop_total p50 ~= 3122 ms
```

当前数据中，多核并没有降低 `rknn_run`，反而明显变慢。

可能原因：

- Starry 下 RKNN core mask 支持不完整。
- 多核调度带来额外同步开销。
- NPU 电源、频率或中断等待路径与 Linux 不一致。
- 测试时电量和现场条件不同。

因此，不能直接把三核作为默认优化。需要在充足电量、固定场景下重新做 A/B。

## FP16 测试

`bench-live-drive_starry_npu012-fp16.csv`

关键数据：

```text
inputs_set p50 ~= 74 ms
rknn_run p50 ~= 2722 ms
非抓取 loop_total p50 ~= 2977 ms
```

FP16/多核组合对 `inputs_set` 有一定改善，但 `rknn_run` 仍然很慢。

这说明 FP16 当前不是主要突破口。它可以减少输出转换和部分 CPU 后处理，但无法解决 NPU 推理主体耗时。

## 输入阶段改善

部分优化确实降低了 `inputs_set_us`：

| 测试 | `inputs_set` p50 |
|---|---:|
| Starry baseline | 82 ms |
| Starry queue | 82 ms |
| Starry memory | 91 ms |
| Starry npu0 | 89 ms |
| npu01 | 73 ms |
| npu012 | 76 ms |
| npu012 + fp16 | 74 ms |
| Linux | 12 ms |

但 `inputs_set` 不是当前最大瓶颈。即使节省 10 到 20 ms，只要 `rknn_run` 仍在 1 秒以上，整体闭环仍然会很慢。

## 行为层观察

Linux 数据中，`forward` 和 `near_forward` 占比较高，说明它能快速修正方向并持续接近球。

Starry 数据中，`turn_left`、`turn_right`、`aim_left`、`aim_right`、`near_align_*` 占比更高，说明小车经常处于对准修正状态。

这符合实际体感：

- Starry 能看到球。
- 能走到球前。
- 但方向修正慢。
- 近距离对准和抓取窗口不稳定。

其根本原因仍是视觉闭环频率低。

## 后续优化路线

### 1. 纯 NPU benchmark

先脱离摄像头、电机和状态机，只测 RKNN：

```text
test-npu
bench-image --mode inference
```

分别测试：

```text
auto
0
1
2
0_1
0_1_2
0_1_2 + fp16
```

目的：确认 `rknn_run` 慢是否来自 NPU driver 本身。

### 2. NPU driver 分段打点

需要区分 `rknn_run` 慢在哪里：

```text
userspace enter ioctl
submit job
wait irq
irq received
job complete
userspace return
```

如果硬件执行时间短、等待返回慢，重点查中断等待和调度唤醒。

如果硬件执行本身慢，重点查 NPU 时钟、电源域和 core mask。

### 3. DMA / cache / GEM buffer

排查方向：

- buffer 是否每轮重复分配。
- GEM buffer 是否反复 map/unmap。
- cache flush/invalidate 是否范围过大。
- 输入输出是否发生多余拷贝。
- DMA 映射属性是否与 Linux 一致。

### 4. NPU 电源和频率

日志中存在：

```text
PowerOn operation not yet implemented
SetProcNice operation not applicable
```

本轮已在 RKNPU probe 阶段补齐 NPU 相关 clock gate，并将 `CLK_NPU_DSU0` 目标频率从 600 MHz 提高到 800 MHz，当前 CRU 分频实现预期会配置到约 786 MHz。该修改需要重新构建并刷入 `starryos.bin` 后复测。

`PowerOn`、`SetFreq`、带宽/QoS 相关 action ioctl 仍需要继续核对。Linux RKNN runtime 可能会在这些 ioctl 中调整 NPU 电源、频率和 QoS；Starry 如果只返回成功但没有实际执行，NPU 仍可能处在非最优状态。

## 当前建议

短期内，继续用 `npu0` 和 `npu012` 做固定场景 A/B，不要只凭体感决定默认 core mask。

中期重点放在 Starry 的 RKNN/NPU driver：

```text
rknn_run_us
DMA/cache
GEM buffer
IRQ wait
power/frequency
```

在 `rknn_run` 降到接近 Linux 之前，不建议优先改抓球参数。参数可以补偿行为，但不能解决 1 秒以上闭环带来的根本滞后。
