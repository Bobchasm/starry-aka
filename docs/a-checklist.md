# Live-drive 测试用例索引

本文记录 `data/` 目录中已有 CSV 的测试命令、版本锚点和复现口径。后续新增优化数据时，优先在本文追加一行，避免只留下文件名而无法复现。

## 通用口径

所有已有 CSV 都来自整流程状态机 benchmark：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/<name>.csv"
```

运行目录：

```text
/home/orangepi/starry/app
```

参数含义：

| 参数 | 含义 |
| --- | --- |
| `tennis.rknn` | RKNN YOLOv8 网球检测模型 |
| `/dev/ttyS6` | 底盘电机 UART |
| `0` | UVC 摄像头索引 |
| `/dev/ttyS3` | 机械臂 UART |
| `--warmup 5` | 前 5 轮不计入 CSV |
| `--repeat 100` | 记录 100 轮状态机闭环 |
| `--mode drive` | 按状态机真实驱动底盘和机械臂 |
| `--require-ball on` | 只有检测到有效球时该轮 `success=1` |
| `--csv` | 输出逐轮阶段耗时和状态机动作 |

已有 CSV 没有内嵌 git hash，因此下表中的 hash 是“main 分支中的能力/版本锚点”，不是严格的二进制证明。后续新测试应同时记录 `git rev-parse HEAD`、`starryos.bin` 构建 hash、应用程序构建 hash。

## 版本锚点

| Hash | main 中的含义 |
| --- | --- |
| `c5f3ef3` | 引入解耦后的测试入口和完整测试文档 |
| `8bf75c7` | 同步 base 基线到 main |
| `4c3c782` | 合入 `feat-queue` |
| `451f61b` | 支持优先级感知轮询调度 |
| `dd4c81d` | 支持 FP16 输出和 NPU core mask 测试参数 |
| `c3472f9` | RKNPU GEM buffer 生命周期修复 |
| `475e7e3` | UVC 坏帧过滤修复，并把当前 `data/` CSV 纳入仓库 |
| `902ce3d` | aggressive live performance mode |

相关历史来源：

| Hash | 来源含义 |
| --- | --- |
| `6909004` | `model-inference-opt` 中的 RKNN NPU core A/B 测试 |
| `bb47826` | `model-inference-opt` 中的 RKNN FP16 输出后处理 |
| `2f1cd42` | `origin/baseline` 中的三核推理尝试和 Starry 可跑通应用相关工作 |

## 已有数据

| CSV | 系统/配置 | 版本锚点 | 附加参数 | `rknn_run` p50 | `total` p50 | 备注 |
| --- | --- | --- | --- | ---: | ---: | --- |
| `data/bench-live-drive_linux.csv` | Linux 基线 | `c5f3ef3` / `8bf75c7` | 无 | 157.1 ms | 267.5 ms | Linux 目标性能 |
| `data/bench-live-drive_starry_baseline.csv` | Starry 基线 | `8bf75c7` | 无 | 1759.5 ms | 2070.0 ms | Starry 可稳定运行应用的基线 |
| `data/bench-live-drive_starry_queue.csv` | Starry queue | `4c3c782` / `451f61b` | 无 | 1758.7 ms | 2073.1 ms | 队列/调度相关修改后数据 |
| `data/bench-live-drive_starry_memory.csv` | Starry memory | `c3472f9` | 无 | 2122.7 ms | 2441.4 ms | GEM 生命周期修复后数据；当前性能变慢 |
| `data/bench-live-drive_starry_npu0.csv` | Starry NPU core0 | `dd4c81d` | `--npu-cores 0` | 1015.9 ms | 1340.7 ms | 当前 CSV 中 Starry 最优 |
| `data/bench-live-drive-npu01.csv` | Starry NPU core0+1 | `dd4c81d` | `--npu-cores 0_1` | 2734.0 ms | 2961.7 ms | 当前数据中多核变慢 |
| `data/bench-live-drive-npu012.csv` | Starry NPU core0+1+2 | `dd4c81d` | `--npu-cores 0_1_2` | 2846.5 ms | 3093.8 ms | 当前数据中三核变慢 |
| `data/bench-live-drive_starry_npu012-fp16.csv` | Starry 三核 + FP16 输出 | `dd4c81d` | `--npu-cores 0_1_2 --output-mode fp16` | 2719.2 ms | 2984.7 ms | `outputs_get` 降低，但 `rknn_run` 仍慢 |

## 复现命令

Linux 基线：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive_linux_${TS}.csv"
```

Starry 基线：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive_starry_baseline_${TS}.csv"
```

Starry 指定 NPU core0：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --npu-cores 0 \
  --csv "result/bench-live-drive_starry_npu0_${TS}.csv"
```

Starry 指定 NPU core0+1：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --npu-cores 0_1 \
  --csv "result/bench-live-drive_starry_npu01_${TS}.csv"
```

Starry 指定 NPU core0+1+2：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --npu-cores 0_1_2 \
  --csv "result/bench-live-drive_starry_npu012_${TS}.csv"
```

Starry 指定 NPU core0+1+2，并使用 FP16 输出后处理：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --npu-cores 0_1_2 \
  --output-mode fp16 \
  --csv "result/bench-live-drive_starry_npu012-fp16_${TS}.csv"
```

