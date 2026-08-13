# NPU 推理优化记录

> 后续调整（2026-08-12）：当前主线已取消 aggressive 默认 core0，恢复 NPU auto；板端复测还确认 full800 会触发 RKNPU 提交超时，因此当前验证基线改为 full600。下文“本轮修改”保留此前从三核改为单核的历史过程，当前运行语义以“复测命令”表格为准。

## 背景

`data/` 下的 live-drive 数据显示，Starry 与 Linux 的主要差距在 `rknn_run_us`：

| 配置 | `rknn_run` p50 | 非抓取闭环 p50 |
| --- | ---: | ---: |
| Linux | 约 157 ms | 约 266 ms |
| Starry baseline | 约 1759 ms | 约 2070 ms |
| Starry npu0 | 约 1017 ms | 约 1346 ms |
| Starry npu012 | 约 2848 ms | 约 3122 ms |

当前数据不支持把三核作为默认策略。`npu0` 是现有 CSV 中最有效的 Starry 推理配置。

## 本轮修改

### 1. 调整 aggressive 默认 core mask

`TENNIS_PERF_MODE=aggressive` 原来默认选择 `0_1_2`。根据现有数据，三核在 Starry 上反而显著变慢，因此改为默认选择 `0`。

三核测试入口仍保留：

```bash
TENNIS_PERF_MODE=aggressive TENNIS_NPU_CORES=0_1_2 ...
```

这样不会删除队友的多核 A/B 能力，也不会让默认性能模式继续使用当前最慢的一组数据。

### 2. 补齐 NPU probe 阶段的时钟初始化

Starry 的 RKNPU probe 原来只设置 `CLK_NPU_DSU0` 到 600 MHz，没有显式打开 NPU0/NPU1/NPU2 相关 ACLK/HCLK gate。

现在 probe 会：

- 打开 NPU0/NPU1/NPU2、NPU root、NPU timer、NPU PVTM 等相关 clock gate。
- 将 `CLK_NPU_DSU0` 目标频率设为 800 MHz。

当前 CRU 分频实现会选择不超过目标值的最接近频率，预期配置值约为 786.432 MHz。

## 预期效果

这次修改主要针对 Starry 系统层推理性能：

- `aggressive` 模式不再默认走当前数据中最慢的三核路径。
- NPU 硬件运行频率从约 600 MHz 档提高到约 786 MHz 档。
- 多核测试所需的 NPU1/NPU2 gate 在 probe 时显式打开，避免依赖 U-Boot 或历史状态。

这些修改不改变抓球状态机逻辑，不改变 `bench-live drive/observe` 的语义。

## 复测命令

主流程运行时模式：

| 命令环境变量 | 含义 |
| --- | --- |
| `TENNIS_PERF_MODE=baseline` | NPU `auto`，不启用 RR 调度窗口 |
| `TENNIS_PERF_MODE=npu0` | 只启用 NPU core0 |
| `TENNIS_PERF_MODE=rr` | 只在 RKNN 输入与 `rknn_run` 窗口启用 RR30，并在底盘动作窗口启用 RR50 |
| `TENNIS_PERF_MODE=aggressive` | NPU auto + RKNN 输入/运行窗口 RR30 + 底盘 RR50 |

Starry 内核 NPU clock/gate profile 通过 bootargs 控制：

| bootarg | 含义 |
| --- | --- |
| `rknpu.clock_profile=full` | 当前快版本，启用 22 路 NPU 相关 gate |
| `rknpu.clock_profile=no-wdt` | 移除 `PCLK_NPU_WDT` 和 `TCLK_NPU_WDT` |
| `rknpu.clock_profile=dts` | 只启用 Linux DTS RKNPU 节点声明的 8 路 clock |
| `rknpu.clock_profile=dts-root` | `dts` 加 `HCLK_NPU_ROOT` |
| `rknpu.clock_profile=off` | 不额外启用 clock gate |
| `rknpu.freq_mhz=600/800` | 设置 `CLK_NPU_DSU0` 目标频率 |

默认 aggressive：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive-aggressive_${TS}.csv"
```

显式三核 A/B：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=0_1_2 \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive-npu012_${TS}.csv"
```

复测时重点比较：

| 字段 | 判断内容 |
| --- | --- |
| `rknn_run_us` | NPU 主体推理是否下降 |
| `inputs_set_us` | 输入提交是否受时钟或 cache 路径影响 |
| `outputs_get_us` | 输出同步和格式转换是否稳定 |
| `total_us` | 整体闭环是否改善 |
| `success` / `has_ball` | 是否仍存在坏帧或检测不稳定 |

## 后续方向

如果 `rknn_run_us` 仍明显高于 Linux，下一步应继续查 RKNPU driver：

- `rknn_run` ioctl 内部分段打点：submit、每个 core 启动、IRQ 到达、wait 返回。
- 核对 `rknpu_submit.subcore_task[]` 在一核、两核、三核时的 ABI 是否与 Linux 驱动完全一致。
- 核对 `PowerOn`、`SetFreq`、带宽/QoS 相关 action ioctl 是否被 RKNN Runtime 调用但 Starry 未真正执行。
- 核对 GEM/DMA cache sync 范围和映射属性是否与 Linux 一致。
