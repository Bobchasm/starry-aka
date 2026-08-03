# 推理优化记录

本文记录从队友分支搬入 `feat-infer` 的推理优化内容，以及当前基线保持不变的边界。

## 来源

参考来源：

| 来源 | 内容 |
| --- | --- |
| `origin/baseline` 的 `2f1cd42e6a1fef8e2d78cd1906b6190cfcff901a` | 三核推理思路、Starry 可跑应用程序相关修改 |
| `model-inference-opt` 的 `bb47826` | RKNN FP16 输出后处理优化 |
| `model-inference-opt` 的 `6909004` | RKNN NPU core A/B 测试 |

未搬入构建中间产物、旧版大段状态机改动和已经由当前基线实现过的 Starry/RKNPU 适配。

## 当前策略

默认主流程保持不变：

| 路径 | 默认行为 |
| --- | --- |
| 抓球主流程 | RKNN Runtime 默认 NPU core 策略 |
| 抓球主流程 | RKNN 输出按原有 FP32 转换路径读取 |
| `test-yolo` | 保持单帧检测基线行为 |
| `bench-image` / `bench-dir` | 默认同样使用 FP32 和 `auto` core |

新增能力只通过 benchmark 参数启用：

| 参数 | 作用 |
| --- | --- |
| `--output-mode fp32` | 原基线路径，RKNN Runtime 返回 FP32 输出 |
| `--output-mode fp16` | 保留 RKNN 原生 FP16 输出，CPU 后处理按需转换读取值 |
| `--output-mode auto` | 当模型输出满足单个 FP16 tensor 条件时自动使用 FP16 |
| `--npu-cores auto` | RKNN Runtime 默认 core 策略 |
| `--npu-cores 0/1/2/0_1/0_1_2/all` | 指定 NPU core mask 做 A/B 测试 |

## 设计边界

1. 主抓球状态机不读取新增 benchmark 参数，避免 Linux 上已经调好的抓球效果退化。
2. FP16 后处理只改变 `rknn_outputs_get` 后的读取方式，不改变检测框筛选、NMS 和控制逻辑。
3. NPU core mask 只在 `detect_init` 被显式传入非 `auto` 时调用；默认 `auto` 不调用 `rknn_set_core_mask`，保留 RKNN Runtime 原始行为。
4. 测试入口集中在 `aka-rk3588/perf/bench_image.cpp`，避免继续把统计逻辑堆进主应用状态机。

## 代码布局

| 文件 | 职责 |
| --- | --- |
| `aka-rk3588/detect/detect.cpp` | RKNN 输入、执行、取输出和检测框解析 |
| `aka-rk3588/detect/options.hpp/.cpp` | 输出模式、NPU core 模式、字符串解析和 core mask 应用 |
| `aka-rk3588/detect/fp16.hpp/.cpp` | FP16 到 FP32 的数值转换 |
| `aka-rk3588/perf/bench_image.cpp` | benchmark 命令参数解析、循环执行、CSV 输出 |

新增优化相关能力优先放在独立模块中；`detect.cpp` 只保留调用这些策略所需的最小分支。

## 验证方式

固定同一批图片，分别运行：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images \
  --warmup 2 --repeat 10 --mode inference \
  --output-mode fp32 --npu-cores auto \
  --csv "result/bench-dir-fp32-auto_${TS}.csv"
```

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images \
  --warmup 2 --repeat 10 --mode inference \
  --output-mode fp16 --npu-cores auto \
  --csv "result/bench-dir-fp16-auto_${TS}.csv"
```

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images \
  --warmup 2 --repeat 10 --mode inference \
  --output-mode fp32 --npu-cores 0_1_2 \
  --csv "result/bench-dir-fp32-npu012_${TS}.csv"
```

优先比较：

| 字段 | 用途 |
| --- | --- |
| `rknn_run_us` | 判断 NPU 执行阶段是否改善 |
| `outputs_get_us` | 判断输出同步和格式转换是否改善 |
| `postprocess_us` | 判断 FP16 读取是否减少 CPU 后处理开销 |
| `total_us` | 判断应用可见总延迟 |
| `p95` / `p99` | 判断实时控制是否还有明显长尾抖动 |

## 后续判断

只有当 Linux 和 Starry 在同一批图片上都表现稳定，并且主流程实际抓球没有退化时，才考虑把某个 benchmark 选项提升为默认策略。当前改动只是为优化提供可重复的测试入口，不直接改变主流程行为。
