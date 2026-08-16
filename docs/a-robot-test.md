# 机器人测试说明

本文档说明 `aka-rk3588/tennis` 应用的测试入口。测试目标是分别验证摄像头、RKNN/NPU、检测后处理、底盘串口、机械臂串口和完整抓球流程。

## 基本运行方式

进入板端应用目录：

```bash
cd /home/orangepi/starry/app
```

所有示例命令都显式设置动态库路径，并默认使用 `sudo`：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis <command>
```

`LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib` 用于让应用找到随包携带的 RKNN、UVC、USB、JPEG 等运行库。进行性能对比时，应使用同一个 `tennis` 可执行文件、同一个 `tennis.rknn`、同一批测试图片和同一份 `tennis.conf`。

## Linux 权限说明

Linux 上普通用户可能没有摄像头 USB 设备或 UART 设备的读写权限，因此本文测试命令默认使用 `sudo env ...`。未使用 `sudo` 时可能出现以下错误：

```text
[UvcCapture] uvc_open failed: Access denied
```

Starry shell 通常以 `root` 身份运行，可以根据实际环境省略 `sudo`。

## 命令总览

| 命令 | 验证范围 | 摄像头 | NPU | 底盘/机械臂 |
| --- | --- | --- | --- | --- |
| `test-uvc` | UVC 设备打开和单帧采集 | 需要 | 不需要 | 不需要 |
| `test-yolo` | 单帧采集、解码、推理、后处理、画框 | 需要 | 需要 | 不需要 |
| `test-npu` | RKNN/NPU 基础推理稳定性 | 不需要 | 需要 | 不需要 |
| `bench-image` | 单张离线图片的分阶段耗时 | 不需要 | 需要 | 不需要 |
| `bench-dir` | 多张离线图片的批量分阶段耗时 | 不需要 | 需要 | 不需要 |
| `bench-live` | 实时摄像头输入下的一次状态机循环分阶段耗时 | 需要 | 需要 | 可选 |
| `bench-uvc` | 摄像头取帧等待时间和帧间隔抖动 | 需要 | 不需要 | 不需要 |
| `bench-motor` | 底盘 UART 命令往返时间和控制周期 | 不需要 | 不需要 | 底盘 |
| `bench-arm` | 机械臂串口连接和动作序列耗时 | 不需要 | 不需要 | 机械臂 |
| `test-motor` | 底盘 UART 和电机控制响应 | 不需要 | 不需要 | 底盘 |
| `test-arm` | 机械臂 UART 和动作序列 | 不需要 | 不需要 | 机械臂 |
| 主流程 | 实时检测、追踪、靠近、抓取 | 需要 | 需要 | 底盘 + 机械臂 |

推荐验证顺序：

```text
test-uvc -> test-yolo -> test-npu -> bench-image/bench-dir -> bench-live -> bench-uvc/bench-motor/bench-arm -> test-motor -> test-arm -> 主流程
```

优化消融实验可参考 `docs/优化消融实验计划.md`。板端也可以使用 `aka-rk3588/tools/run_ablation_case.sh` 生成统一命名的 benchmark 命令；该脚本只封装现有环境变量和参数，不改变应用逻辑。

下面的示例命令默认在 `/home/orangepi/starry/app` 运行。目录约定：

| 目录 | 用途 |
| --- | --- |
| `test-images/` | 输入图片样本 |
| `result/` | 测试输出图片和 CSV |

命令中的 `TS=$(date +%Y%m%d_%H%M%S)` 用于生成当前时间戳。后续路径里的 `${TS}` 会自动替换成类似 `20260801_153045` 的字符串，用来避免覆盖已有测试结果。`test-images/` 和 `result/` 目录需要提前创建。

将板子上的测试结果拉到本地：

```bash
scp -r orangepi@192.168.137.250:/home/orangepi/starry/app/result .  
```

## 摄像头采集：`test-uvc`

目的：验证 UVC 摄像头能否打开，并保存一帧原始 MJPEG 图像。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0 "result/capture_${TS}.jpg"
```

参数：

| 参数 | 含义 |
| --- | --- |
| `test-uvc` | 进入摄像头单帧采集测试 |
| `0` | UVC 设备索引，通常第一路摄像头为 `0` |
| `result/capture_${TS}.jpg` | 输出 JPEG 图片路径；省略时默认为 `capture.jpg` |

输出：

| 输出 | 含义 |
| --- | --- |
| `result/capture_${TS}.jpg` | 指定位置保存的一帧摄像头原始图像 |
| `Failed to open UVC device` | 摄像头打开失败 |

辅助检查命令：

```bash
lsusb
ls -l /dev/video*
```

## 单帧检测：`test-yolo`

目的：验证摄像头采集、JPEG 解码、RKNN 推理、YOLO 后处理和结果画框是否能够完成一次闭环。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-yolo tennis.rknn 0 \
  "result/yolo-capture_${TS}.jpg" \
  "result/yolo-result_${TS}.jpg"
```

参数：

| 参数 | 含义 |
| --- | --- |
| `test-yolo` | 进入单帧检测测试 |
| `tennis.rknn` | RKNN 模型文件路径。示例中模型位于当前目录 |
| `0` | UVC 设备索引，通常第一路摄像头为 `0` |
| `result/yolo-capture_${TS}.jpg` | 原始采集图像输出路径；省略时默认为 `capture.jpg` |
| `result/yolo-result_${TS}.jpg` | 检测结果图输出路径；省略时默认为 `result.jpg` |

输出：

| 输出 | 含义 |
| --- | --- |
| `result/yolo-capture_${TS}.jpg` | 原始摄像头采集图像 |
| `result/yolo-result_${TS}.jpg` | 带检测框的结果图 |
| `cls` | 检测类别 |
| `score` | 检测置信度 |
| `bbox` | 检测框位置和尺寸 |

适用场景：确认模型能否在当前摄像头画面中检测到网球。该命令只执行单帧检测，不用于评估实时帧率。

## 纯 NPU 推理：`test-npu`

目的：在不使用摄像头和真实后处理的情况下，用合成输入循环调用 RKNN，验证 NPU 推理通路稳定性。

命令：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-npu tennis.rknn 100
```

参数：

| 参数 | 含义 |
| --- | --- |
| `test-npu` | 进入纯 NPU 循环测试 |
| `tennis.rknn` | RKNN 模型文件路径 |
| `100` | 推理迭代次数 |

核心指标：

| 字段 | 含义 |
| --- | --- |
| `test_success` | 成功推理次数 |
| `test_failed` | 失败次数 |
| `output_valid` | 输出 tensor 是否有效 |
| `inference_avg_us` | 平均推理耗时 |
| `inference_min_us` | 最小推理耗时 |
| `inference_max_us` | 最大推理耗时 |

适用场景：主流程在 Starry 上重启、无响应或推理异常时，先用该命令确认 RKNPU 基础调用是否稳定。

## 单图 Benchmark：`bench-image`

目的：对同一张 JPEG 图片重复执行检测，统计文件读取、解码预处理、RKNN 输入设置、RKNN 执行、输出获取和后处理耗时。

单图 benchmark 从 `test-images/` 读取输入图片，将 CSV 写入 `result/`。可以先用 `test-uvc` 生成一张实际图片：

```bash
IMAGE="test-images/sample.jpg"
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0 "$IMAGE"
```

推理模式命令。图片只读取和解码一次，主要统计 RKNN 与后处理：

```bash
TS=$(date +%Y%m%d_%H%M%S)
IMAGE=test-images/sample.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-image tennis.rknn "$IMAGE" \
  --warmup 5 \
  --repeat 100 \
  --mode inference \
  --csv "result/bench-image_${TS}.csv"
```

端到端模式命令。每轮重新读取和解码图片：

```bash
TS=$(date +%Y%m%d_%H%M%S)
IMAGE=test-images/sample.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-image tennis.rknn "$IMAGE" \
  --warmup 5 \
  --repeat 50 \
  --mode end-to-end \
  --csv "result/bench-image-e2e_${TS}.csv"
```

位置参数：

| 参数 | 含义 |
| --- | --- |
| `bench-image` | 进入单图 benchmark |
| `tennis.rknn` | RKNN 模型文件路径 |
| `test-images/sample.jpg` | 待测试 JPEG 图片路径，可替换为任意输入图片 |

选项参数：

| 参数 | 含义 |
| --- | --- |
| `--warmup N` | 预热轮数，不计入统计 |
| `--repeat N` | 正式统计轮数 |
| `--mode inference` | 只统计 RKNN 输入、执行、取输出和后处理 |
| `--mode end-to-end` | 每轮统计读图、解码、推理和后处理 |
| `--csv PATH` | 保存逐轮 CSV 数据 |
| `--infer-log on/off` | 是否打印 detect 内部日志，默认 `off` |
| `--output-mode fp32` | 使用 RKNN Runtime 转换后的 FP32 输出，默认值，保持主流程基线行为 |
| `--output-mode fp16` | 使用 RKNN 原生 FP16 输出，并在 CPU 后处理读取时转换为 FP32，用于评估输出转换开销 |
| `--output-mode auto` | 当模型输出为单个 FP16 tensor 时使用 FP16，否则使用 FP32 |
| `--npu-cores auto` | 使用 RKNN Runtime 默认 NPU core 策略，默认值，保持主流程基线行为 |
| `--npu-cores 0/1/2` | 固定使用单个 NPU core，用于 A/B 测试 |
| `--npu-cores 0_1/0_1_2/all` | 固定使用多个 NPU core；`all` 等价于 `0_1_2` |

输出模式和 NPU core 选择只影响 `bench-image` / `bench-dir`。主抓球流程不读取这些参数，仍使用默认 FP32 输出和 RKNN Runtime 默认 core 策略。

FP16 输出 benchmark 示例：

```bash
TS=$(date +%Y%m%d_%H%M%S)
IMAGE=test-images/sample.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-image tennis.rknn "$IMAGE" \
  --warmup 5 \
  --repeat 100 \
  --mode inference \
  --output-mode fp16 \
  --csv "result/bench-image-fp16_${TS}.csv"
```

NPU core mask benchmark 示例：

```bash
TS=$(date +%Y%m%d_%H%M%S)
IMAGE=test-images/sample.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-image tennis.rknn "$IMAGE" \
  --warmup 5 \
  --repeat 100 \
  --mode inference \
  --npu-cores 0_1_2 \
  --csv "result/bench-image-npu012_${TS}.csv"
```

## 实时状态机循环 Benchmark：`bench-live`

目的：使用真实 UVC 摄像头作为输入，重复执行“取帧 -> 解码/预处理 -> RKNN 推理 -> 后处理 -> 状态机决策 -> 可选动作执行”的完整单轮循环，并导出逐轮 CSV。这个命令适合直接比较 Linux 与 Starry 在实时控制回路上的差异。

推荐先把球放到视野内，再运行该命令。默认推荐 `observe` 模式，只测实时视觉闭环与状态机决策，不实际驱动底盘和机械臂；如果要额外统计真实动作执行耗时，再使用 `drive` 模式。

观察模式示例：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-live \
  tennis.rknn none 0 none \
  --warmup 5 \
  --repeat 100 \
  --mode observe \
  --require-ball on \
  --csv "result/bench-live_${TS}.csv"
```

执行模式示例：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-live \
  tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 100 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive_${TS}.csv"
```

位置参数：

| 参数 | 含义 |
| --- | --- |
| `bench-live` | 进入实时状态机循环 benchmark |
| `tennis.rknn` | RKNN 模型文件路径 |
| `none` / `/dev/ttyS6` | 底盘串口。`observe` 模式推荐填 `none`；`drive` 模式填实际底盘 UART |
| `0` | UVC 设备索引，通常第一路摄像头为 `0` |
| `none` / `/dev/ttyS3` | 机械臂串口。`observe` 模式推荐填 `none`；`drive` 模式填实际机械臂 UART |

选项参数：

| 参数 | 含义 |
| --- | --- |
| `--warmup N` | 预热轮数，不写入最终统计 |
| `--repeat N` | 正式统计轮数 |
| `--timeout-ms N` | 单轮取帧等待超时 |
| `--mode observe` | 仅执行摄像头、推理、后处理和状态机决策，不驱动底盘/机械臂 |
| `--mode drive` | 在实时循环中执行真实底盘/机械臂动作，并统计 `actuation_us` |
| `--require-ball on/off` | 是否要求当前轮存在有效球目标；设为 `on` 时，无球轮次会记为失败 |
| `--csv PATH` | 保存逐轮 CSV 数据 |
| `--infer-log on/off` | 是否打印 detect 内部日志，默认 `off` |
| `--output-mode fp32/fp16/auto` | 检测输出格式，与 `bench-image` 含义一致 |
| `--npu-cores auto/0/1/2/0_1/0_1_2/all` | NPU core 选择，与 `bench-image` 含义一致 |

`bench-live` 会读取 `TENNIS_PERF_MODE`、`TENNIS_NPU_CORES`、`TENNIS_PERCEPTION_PRIORITY` 和 `TENNIS_SCHED_PRIORITY`。其中 `--npu-cores` 的优先级高于环境变量，适合在同一个性能模式下临时覆盖 NPU core mask。

CSV 字段：

| 字段 | 含义 |
| --- | --- |
| `iteration` | 第几轮统计 |
| `success` | 当前轮是否成功 |
| `has_ball` | 当前轮是否存在满足追踪阈值的有效球目标 |
| `frame_bytes` | 当前帧 MJPEG 字节数 |
| `detection_count` | 当前轮检测框数量 |
| `max_confidence` | 当前轮最大检测置信度 |
| `area_ratio` | 当前目标框面积占整帧图像面积的比例 |
| `ball_cx` | 当前目标框中心横坐标 |
| `ball_bottom_y` | 当前目标框底边纵坐标 |
| `state_before` / `state_after` | 当前轮决策前后的状态机状态 |
| `action` | 当前轮状态机选择的动作 |
| `capture_wait_us` | 等待摄像头帧的耗时 |
| `decode_preprocess_us` | MJPEG 解码和 letterbox 预处理耗时 |
| `inputs_set_us` | RKNN 输入设置耗时 |
| `rknn_run_us` | RKNN 推理执行耗时 |
| `outputs_get_us` | RKNN 输出获取耗时 |
| `postprocess_us` | 检测后处理耗时 |
| `decision_us` | 状态机决策耗时，不包含睡眠或真实动作执行 |
| `actuation_us` | 真实动作执行耗时，仅 `drive` 模式有意义 |
| `total_us` | 当前轮总耗时 |

建议用法：

1. Linux / Starry 对比实时控制回路性能时，优先使用 `--mode observe`。
2. 需要确认真实动作执行对总周期的影响时，再补充一次 `--mode drive`。
3. 如果目标是比较“看到球时”的循环性能，建议加 `--require-ball on`。

## 批量图片 Benchmark：`bench-dir`

目的：对一个目录内的所有 `.jpg/.jpeg` 图片逐张执行 benchmark，用于比较不同距离、角度和光照条件下的 Linux 与 Starry 性能。

确认 `test-images/` 和 `result/` 目录已经存在。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images \
  --warmup 2 \
  --repeat 10 \
  --mode inference \
  --csv "result/bench-dir_${TS}.csv"
```

位置参数：

| 参数 | 含义 |
| --- | --- |
| `bench-dir` | 进入批量图片 benchmark |
| `tennis.rknn` | RKNN 模型文件路径 |
| `test-images` | 图片目录路径，只扫描 `.jpg` 和 `.jpeg` |

选项参数与 `bench-image` 相同。`bench-dir` 默认 `warmup=2`、`repeat=10`，适合图片数量较多的测试集。批量测试同样支持 `--output-mode` 和 `--npu-cores`，适合在同一批图片上比较 FP32、FP16、单核和多核策略的稳定性。

输出：

| 输出 | 含义 |
| --- | --- |
| 终端进度 | 当前处理到第几张图片 |
| 终端 summary | 所有成功样本的总体耗时统计 |
| `result/bench-dir_${TS}.csv` | 每张图片、每轮测试的详细数据 |

## 摄像头时序 Benchmark：`bench-uvc`

目的：测量 UVC 取帧等待时间和帧间隔抖动。该命令不做解码、不做推理，适合对比 Linux 与 Starry 在摄像头采集链路上的响应差异。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-uvc 0 \
  --warmup 10 \
  --repeat 200 \
  --timeout-ms 500 \
  --csv "result/bench-uvc_${TS}.csv"
```

参数：

| 参数 | 含义 |
| --- | --- |
| `bench-uvc` | 进入摄像头时序 benchmark |
| `0` | UVC 设备索引，通常第一路摄像头为 `0` |
| `--warmup N` | 预热轮数，不计入统计 |
| `--repeat N` | 正式统计轮数 |
| `--timeout-ms N` | 单帧等待超时时间 |
| `--csv PATH` | 保存逐轮 CSV 数据 |

CSV 字段：

| 字段 | 含义 |
| --- | --- |
| `frame_bytes` | 本轮收到的 MJPEG 字节数 |
| `wait_frame_us` | `getFrame()` 阻塞到拿到一帧所用时间 |
| `frame_interval_us` | 相邻两帧完成时间间隔 |

适用场景：如果 Starry 和 Linux 使用同一摄像头时，Starry 的控制回路明显更“钝”，先比较 `wait_frame_us` 和 `frame_interval_us` 的均值与 p95/p99。

## 底盘串口 Benchmark：`bench-motor`

目的：测量底盘控制串口上 `INIT`、`CONFIG`、`SET_SPEED`、`STOP` 的命令往返时间和单轮控制周期。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-motor /dev/ttyS6 \
  --left-rpm 200 \
  --right-rpm 200 \
  --dwell-ms 50 \
  --sched-priority 0 \
  --warmup 5 \
  --repeat 100 \
  --csv "result/bench-motor_${TS}.csv"
```

参数：

| 参数 | 含义 |
| --- | --- |
| `bench-motor` | 进入底盘串口 benchmark |
| `/dev/ttyS6` | 底盘 UART 设备路径 |
| `--left-rpm N` | 左轮目标 RPM，允许负值 |
| `--right-rpm N` | 右轮目标 RPM，允许负值 |
| `--dwell-ms N` | 发送速度命令后保持的毫秒数 |
| `--sched-priority 0` | 显式使用 `SCHED_OTHER 0`，作为调度 A/B 基线 |
| `--sched-priority 1..99` | 使用对应优先级的 `SCHED_RR`；数值越大优先级越高，需 root 或 `CAP_SYS_NICE` |
| `--warmup N` | 预热轮数，不计入统计 |
| `--repeat N` | 正式统计轮数 |
| `--csv PATH` | 保存逐轮 CSV 数据 |

CSV 字段：

| 字段 | 含义 |
| --- | --- |
| `init_us` | `INIT` 命令到 ACK 的往返时间 |
| `config_us` | `CONFIG` 命令到 ACK 的往返时间 |
| `set_m1_us` | 设置左轮转速命令到 ACK 的往返时间 |
| `set_m2_us` | 设置右轮转速命令到 ACK 的往返时间 |
| `stop_m1_us` | 停止左轮命令到 ACK 的往返时间 |
| `stop_m2_us` | 停止右轮命令到 ACK 的往返时间 |
| `cycle_us` | 一轮完整控制周期总时间 |
| `sched_policy` | 实际回读的调度策略；Linux/Starry 中 `0` 为 `SCHED_OTHER`，`2` 为 `SCHED_RR` |
| `sched_priority` | 实际回读的调度优先级 |

不指定 `--sched-priority` 时继承启动进程原有调度策略，保持旧版本行为。程序设置后会立即通过原始 syscall 回读校验；终端出现
`BENCH_MOTOR_SCHED ... verified=1` 才说明设置真正生效。对比 Linux 和 Starry 的底盘控制回路时，重点看 `cycle_us`、`set_m1_us`、`set_m2_us`。

## 机械臂时序 Benchmark：`bench-arm`

目的：测量机械臂串口连接和动作序列执行耗时。当前机械臂协议没有动作完成回读，因此该命令统计的是控制侧发起动作并等待脚本序列走完的时间，不是外部传感器观测到的物理到位时间。

命令：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-arm /dev/ttyS3 pick \
  --warmup 2 \
  --repeat 3 \
  --csv "result/bench-arm_${TS}.csv"
```

参数：

| 参数 | 含义 |
| --- | --- |
| `bench-arm` | 进入机械臂时序 benchmark |
| `/dev/ttyS3` | 机械臂 UART 设备路径 |
| `pick` | 动作名称，可选 `origin`、`pick`、`put`、`open_gripper`、`close_gripper` |
| `--warmup N` | 预热轮数，不计入统计 |
| `--repeat N` | 正式统计轮数 |
| `--csv PATH` | 保存逐轮 CSV 数据 |

CSV 字段：

| 字段 | 含义 |
| --- | --- |
| `connect_us` | 打开并配置机械臂串口耗时 |
| `action_us` | 动作序列执行耗时 |
| `total_us` | 单轮总耗时 |

适用场景：如果 Linux 和 Starry 在抓球末端动作上表现差异明显，可以先看 `connect_us` 和 `action_us` 是否有系统层面的放大。

## 测试图片准备

方式一：手动采集单张图片。

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0 "test-images/near-center_${TS}.jpg"
```

方式二：连续采样。脚本只调用 `test-uvc`，不使用 NPU，不控制底盘和机械臂。

```bash
cd /home/orangepi/starry/app
OUT_DIR=/home/orangepi/starry/app/test-images \
  /home/orangepi/starry/aka-rk3588/tools/collect_bench_images.sh 0 30
```

脚本参数：

| 参数 | 含义 |
| --- | --- |
| 第 1 个参数 | UVC 设备索引，通常为 `0` |
| 第 2 个参数 | 采集图片数量 |
| `OUT_DIR` | 输出目录，默认 `/home/orangepi/starry/app/test-images` |
| `SLEEP_SEC` | 两次采集之间的间隔，默认 `0.2` 秒 |

方式三：复制外部图片。建议按场景命名：

```text
far-left-01.jpg
far-center-01.jpg
near-center-01.jpg
low-light-01.jpg
```

当前离线 benchmark 按 640x480 摄像头场景映射检测框。使用其他分辨率图片时，需要后续补充原图宽高传递。

## Benchmark 指标

终端 summary 示例：

```text
BENCH_IMAGE_SUMMARY total=100 success=100 failed=0
  file_read              mean=...
  decode_preprocess      mean=...
  rknn_inputs_set        mean=...
  rknn_run               mean=...
  rknn_outputs_get       mean=...
  postprocess            mean=...
  total                  mean=...
```

统计字段：

| 字段 | 含义 |
| --- | --- |
| `mean` | 平均耗时 |
| `p50` | 中位数 |
| `p90` / `p95` / `p99` | 尾延迟 |
| `max` | 最大耗时 |

CSV 字段：

| 字段 | 含义 |
| --- | --- |
| `image` | 图片路径，仅 `bench-dir` 输出 |
| `iteration` | 正式测试轮次 |
| `success` | 本轮是否成功 |
| `file_read_us` | 文件读取耗时 |
| `decode_preprocess_us` | JPEG 解码和 letterbox 预处理耗时 |
| `inputs_set_us` | `rknn_inputs_set` 耗时 |
| `rknn_run_us` | `rknn_run` 耗时 |
| `outputs_get_us` | `rknn_outputs_get` 耗时 |
| `postprocess_us` | YOLO 输出解析和 NMS 耗时 |
| `total_us` | 本轮总耗时 |
| `detection_count` | 检测结果数量 |
| `max_confidence` | 本轮最高置信度 |

Linux 与 Starry 对比命令示例：

```bash
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images --warmup 2 --repeat 10 --mode inference --csv "result/linux_${TS}.csv"
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis bench-dir tennis.rknn test-images --warmup 2 --repeat 10 --mode inference --csv "result/starry_${TS}.csv"
```

优先分析字段：

| 字段 | 说明 |
| --- | --- |
| `rknn_run_us` | NPU 执行和等待耗时 |
| `outputs_get_us` | 输出同步和取回耗时 |
| `postprocess_us` | CPU 后处理耗时 |
| `total_us` | 应用可见总延迟 |
| `p95` / `p99` | 长尾抖动 |

优化对比建议：

| 对比项 | 命令差异 | 重点字段 |
| --- | --- | --- |
| FP32 与 FP16 输出 | `--output-mode fp32` 对比 `--output-mode fp16` | `outputs_get_us`、`postprocess_us`、`total_us` |
| RKNN 默认 core 与固定三核 | `--npu-cores auto` 对比 `--npu-cores 0_1_2` | `rknn_run_us`、`total_us`、`p95` |
| Linux 与 Starry | 两边使用相同图片、模型、参数和 CSV 字段 | `rknn_run_us`、`outputs_get_us`、`total_us` |

## 底盘测试：`test-motor`

目的：验证底盘 UART 设备和电机控制板响应。

自动测试命令：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6
```

指定速度命令：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=200 m2=200
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=-150 m2=150
```

参数：

| 参数 | 含义 |
| --- | --- |
| `test-motor` | 进入底盘测试 |
| `/dev/ttyS6` | 底盘控制板 UART 设备 |
| `m1=200` | 电机 1 目标速度；不指定时执行内置自动序列 |
| `m2=200` | 电机 2 目标速度；不指定时执行内置自动序列 |

输出判定：

| 输出 | 含义 |
| --- | --- |
| `ACK` | 控制板有响应 |
| `NO RESPONSE` | 串口号、接线、电源或控制板固件可能异常 |

## 机械臂测试：`test-arm`

目的：验证机械臂 UART 设备和动作序列。

命令：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 origin
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 pick
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 open_gripper
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 close_gripper
```

短别名：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 o
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 p
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 open
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 close
```

参数：

| 参数 | 含义 |
| --- | --- |
| `test-arm` | 进入机械臂测试 |
| `/dev/ttyS3` | 机械臂 UART 设备 |
| `origin` / `o` | 回到初始姿态 |
| `pick` / `p` | 执行抓取序列 |
| `open_gripper` / `open` | 打开夹爪 |
| `close_gripper` / `close` | 闭合夹爪 |

输出判定：

| 输出 | 含义 |
| --- | --- |
| `Arm initialized` | 机械臂串口已打开 |
| 动作无响应 | 检查串口接线、电源、动作名和机械臂控制板状态 |

## 完整抓球流程

目的：运行实时抓球主流程，包括摄像头采集、检测、底盘控制和机械臂抓取。

命令：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

只在底盘动作窗口使用固定 RR 50 运行同一个完整流程：

```bash
sudo env \
  LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_SCHED_PRIORITY=50 \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

启动时必须出现 `LIVE_MOTOR_SCHED requested_priority=50 action_policy=2 action_priority=50 idle_policy=0 idle_priority=0 scope=action-window verified=1`。
程序在创建 UVC/RKNN 工作线程前恢复为 `SCHED_OTHER 0`，只在底盘命令窗口把当前控制线程提升到 RR 50，动作结束后立即恢复普通优先级。远、中距离连续追踪的每次 `SET + ACK` 是一个短动作窗口，独立看门狗线程只在租约到期执行 STOP；近距离仍使用 `SET → pulse sleep → STOP` 窗口。
不设置 `TENNIS_SCHED_PRIORITY` 时完全保持原调度行为。首次测试应将轮子悬空，并准备随时按 `Ctrl-C`。

主流程默认开启混合追球：远、中距离连续前进/走弧线，近距离停车后切回短脉冲。启动日志必须出现：

```text
[motor-lease] watchdog started; clock=monotonic fail_closed=1
LIVE_CLOSED_LOOP_SAFETY ... hybrid=1 ... lease_us=500000 ... verified=1
```

`tennis.conf` 中与这条路线直接相关的开关是：

```conf
HYBRID_TRACK_ENABLE=1
TRACK_CONTINUOUS_LEASE_US=500000
TRACK_CONTINUOUS_MAX_SPEED=26
TRACK_CONTINUOUS_MIN_SPEED=14
TRACK_CONTINUOUS_SLOW_AREA=0.025
TRACK_CONTINUOUS_SLOW_BOTTOM_Y=220
TRACK_CONTINUOUS_DECEL_EXPONENT=0.55
TRACK_CONTINUOUS_MAX_OFFSET=120
TRACK_CONTINUOUS_STOP_AREA=0.16
TRACK_CONTINUOUS_STOP_BOTTOM_Y=350
TRACK_BRAKE_SETTLE_US=120000
TRACK_BRAKE_DISCARD_FRAMES=3
FAR_FORWARD_PULSE_US=150000
PULSE_STEER_KP=0.16
PULSE_STEER_MIN=7
PULSE_STEER_MAX=24
PULSE_TURN_SPEED=28
PULSE_APPROACH_SPEED=22
PULSE_APPROACH_US=56000
TARGET_ACQUIRE_FRAMES=2
TARGET_LOCK_LOST_FRAMES=4
TARGET_LOCK_RADIUS_PX=120
TARGET_NEAR_LOCK_RADIUS_PX=100
TARGET_AMBIGUITY_COST_MARGIN=2500
TARGET_FILTER_ALPHA=0.75
CLOSE_TARGET_LOST_FRAMES=12
CLOSE_RECOVERY_HOLD_FRAMES=2
CLOSE_RECOVERY_BACKOFF_SPEED=14
CLOSE_RECOVERY_BACKOFF_US=50000
ACTION_CONF_THRESH=0.70
GRAB_CENTER_MARGIN=120
GRAB_CONFIRM_THRESHOLD=2
```

首次落地测试应把车轮悬空，确认看到连续的 `continuous_forward` / `continuous_arc_*` 日志；遮住摄像头或让目标消失后，底盘必须立即停车。随后在地面上先放单球，再测多球目标锁定。出现 `[motor-lease] expired` 表示主循环在 500 ms 内没有刷新速度，看门狗已经主动停车，应结合 CSV 查看是 UVC、JPEG 还是 RKNN 长尾。

### Live 性能模式与 A/B 开关

主抓球程序和 `bench-live` 支持 `TENNIS_PERF_MODE`，用于快速开关几个性能优化点。该变量不改变状态机逻辑和抓球参数，只改变 NPU core mask 与关键阶段调度窗口。感知 RR 覆盖 RKNN 输入提交和 `rknn_run` 的 NPU 等待阶段；主循环的 UVC 取帧、JPEG 解码、输出获取和后处理均保持普通调度，避免实时线程在等待相机时阻塞 USB/UVC 组帧。libuvc 回调线程单独使用与感知窗口相同的优先级，使 USB 帧到达时能够及时完成组帧和单槽发布；该线程其余时间阻塞等待 USB 事件，不会持续占用 CPU。

| 模式 | NPU core mask | 感知窗口调度 | 底盘动作窗口调度 | 用途 |
| --- | --- | --- | --- | --- |
| `baseline` / `off` | `auto` | 默认调度 | 默认调度 | 原始对照 |
| `npu0` | `0` | 默认调度 | 默认调度 | 只测试单核 NPU mask |
| `rr` / `sched` | `auto` | RKNN 输入与 `rknn_run` 窗口 RR 30 | RR 50 | 只测试调度窗口 |
| `aggressive` | `auto` | RKNN 输入与 `rknn_run` 窗口 RR 30 | RR 50 | 当前组合性能模式 |

`TENNIS_NPU_CORES`、`TENNIS_PERCEPTION_PRIORITY` 和 `TENNIS_SCHED_PRIORITY` 会在模式之后解析，可用于覆盖其中某一项。

当前组合性能模式：

```bash
mkdir -p result
env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_TRACE_CSV=result/live-aggressive.csv \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

启动时必须同时出现：

```text
LIVE_MOTOR_SCHED requested_priority=50 ... scope=action-window verified=1
LIVE_PERCEPTION_SCHED requested_priority=30 ... scope=rknn-input-run-window verified=1
UVC_CALLBACK_SCHED requested_priority=30 policy=2 priority=30 scope=stream-thread verified=1
LIVE_PERF_CONFIG mode=aggressive npu_cores=auto perception_priority=30 motor_priority=50 verified=1
[detect] NPU cores=auto (runtime default)
```

`bench-live` 还会额外打印实际 benchmark 使用的配置：

```text
BENCH_LIVE_PERF mode=aggressive effective_npu_cores=auto perception_priority=30 motor_priority=50
```

`UVC_CALLBACK_SCHED` 由实际 libuvc stream 回调线程在首帧到达时打印，只有出现 `verified=1` 才表示优先级确实应用到了 USB/UVC 工作线程。baseline 下不设置回调优先级，也不会打印该行。

只测 NPU mask：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=npu0 \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

只测 RR 调度窗口：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=rr \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

三核 A/B：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=0_1_2 \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

低层覆盖变量：

| 环境变量 | 可选值 | 作用 |
| --- | --- | --- |
| `TENNIS_NPU_CORES` | `auto`、`0`、`1`、`2`、`0_1`、`0_1_2`、`all` | 覆盖 live 模型的 NPU core mask |
| `TENNIS_PERCEPTION_PRIORITY` | `0..99` | 覆盖 RKNN 输入与 `rknn_run` 窗口优先级；`0` 表示 `SCHED_OTHER` |
| `TENNIS_SCHED_PRIORITY` | `0..99` | 覆盖底盘动作窗口优先级 |

如果底盘和感知都使用 RR，感知优先级必须低于底盘优先级；不满足时程序会在启动车轮前直接报错退出。
三核是否真正提速取决于 RKNN 模型的多核切分和 Starry RKNPU 驱动路径，不能只凭启动成功判断，必须看 CSV 中的 `rknn_run_us`。如果要测试三核，在 `TENNIS_PERF_MODE=aggressive` 后额外加 `TENNIS_NPU_CORES=0_1_2` 覆盖默认值。

Starry NPU clock/gate 是内核启动阶段配置，不能通过 `./tennis` 命令改变；需要在 U-Boot bootargs 中设置：

```text
rknpu.clock_profile=full|no-wdt|dts|dts-root|off
rknpu.freq_mhz=600|800
```

默认值为 `rknpu.clock_profile=full rknpu.freq_mhz=800`，即当前快版本配置。`no-wdt` 只移除 NPU watchdog gate，适合验证硬复位；`dts` 只启用 Linux DTS 中 RKNPU 节点声明的 8 路 clock；`dts-root` 在 `dts` 基础上额外启用 `HCLK_NPU_ROOT`。

UART 底盘驱动会先连续发送两轮的 SET，再按请求顺序读取两个 ACK；停止时也先连续发送两轮的 STOP，再读取 ACK。这样 ACK 唤醒即使出现长尾，也不会继续扩大左右轮启动/停止时差。
启动日志中的 `MOTOR_UART_IO mode=paired` 用于确认该路径已启用。若板上控制器固件不接受连续帧并出现 ACK/动作错误，可在同一二进制上临时设置 `TENNIS_MOTOR_PAIRED_IO=0` 回退为旧的逐轮发送、逐轮等待方式。

每次 `STOP` 都必须收到两轮 ACK；失败时最多重试三次。仍然失败时程序会打印 `FATAL: STOP not acknowledged`，发送 `BRAKE+RESET`，禁止后续 drive 命令并退出实时运动循环。出现该日志后不得直接重启整车测试，应先悬空车轮检查底盘 UART、电源和 ESP32 控制板。

脉冲截止时间从开始发送 SET 时计算。SET/ACK 已消耗的时间会从后续 sleep 中扣除；如果 ACK 等待已经超过请求脉冲，程序不再额外睡满一次，而是立即发送 STOP。这样串口唤醒长尾不会被无条件叠加到请求动作时长上。

状态机不会直接复用底盘运动期间写入 UVC 单槽的画面。每个运动脉冲停止后，程序清空已有缓存，并接收 STOP 后到达的第一张新 MJPEG；不再额外丢弃下一张完整帧。抓取后机械臂保持抬高携球姿态并清理缓存。默认全局搜索速度为 `28`，脉冲按连续未发现次数从 `130ms` 扩大到 `156ms`、最高 `182ms`，每步仍然完全停车并用新帧识别。

全局搜索只处理“确实没有近距离锁定球”的情况。已进入近距离脉冲阶段的球若短暂消失，程序先停车复看两帧，仍看不到才以速度 `14` 后退 `50ms`，在最多 12 个 miss 的窗口内尝试把原球带回画面；这段恢复期间绝不执行单向大幅转动，也不允许远球接管锁。串口出现 `[CLOSE_RECOVER]` 表示正在走这条恢复分支。

### Live-drive 动作时序诊断

需要判断“单次动作持续过久”还是“慢视觉反馈连续发出多个动作”时，通过环境变量启用动作 CSV：

```bash
mkdir -p result
sudo env \
  LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_TRACE_CSV=result/trace-starry.csv \
  TENNIS_TRACE_MAX_ACTIONS=100 \
  TENNIS_TRACE_STOP_AFTER_MAX=1 \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

`TENNIS_TRACE_CSV` 未设置时不会打开 CSV 文件；连续驱动租约仍会读取单调时钟并保持安全看门狗有效。`TENNIS_TRACE_MAX_ACTIONS` 设置记录上限；同时设置 `TENNIS_TRACE_STOP_AFTER_MAX=1` 时，达到上限后底盘会再次执行 STOP，程序自动退出并刷新 CSV。不设置该变量时仍保持原行为：只停止记录，机器人继续运行。

诊断必须在正常的单进程主流程中进行，不要同时启动 `bench-uvc`、`bench-image`、`bench-motor` 或第二个 `tennis`。首次测试应将轮子悬空。

重点字段：

| 字段 | 含义 |
| --- | --- |
| `frame_id` / `action_id` | 区分同一帧内的逻辑动作和相邻帧重复动作 |
| `frame_bytes` | 本帧 MJPEG 数据量 |
| `uvc_sequence` | UVC 回调帧序号；相邻记录跳号表示中间帧被最新帧槽覆盖 |
| `uvc_overwritten_total` | 生产速度快于消费速度时累计被覆盖的旧帧数 |
| `uvc_callback_interval_us` | 相邻 UVC 回调的间隔 |
| `frame_age_at_read_us` | 主循环取到帧时，该帧已在单槽缓冲中等待的时间 |
| `vision_age_us` | UVC 回调收到本帧后，到状态机开始发出本行动作的总时间 |
| `control_period_us` | 相邻两次主循环开始取帧的周期 |
| `capture_wait_us` | 主循环等待/复制下一帧的耗时 |
| `decode_preprocess_us` | MJPEG 解码与 letterbox 的耗时 |
| `perception_sched_enter_us` / `perception_sched_leave_us` | 进入 RKNN 输入/运行 RR 窗口和恢复普通调度的切换开销 |
| `rknn_inputs_set_us` | 输入提交/拷贝耗时 |
| `rknn_run_us` | NPU 提交与等待推理完成耗时 |
| `rknn_outputs_get_us` | 输出获取/转换耗时 |
| `postprocess_us` | 候选框过滤、NMS 与输出释放耗时 |
| `detect_result` / `detection_count` | 推理返回值和最终检测框数量；负数表示推理失败 |
| `decision_us` | 推理结束、恢复普通调度后，到发出本行动作前的状态机耗时 |
| `requested_pulse_us` | 状态机请求的运动脉冲 |
| `actual_sleep_us` | 扣除 SET/ACK 开销后真正执行的剩余休眠时间；可能小于请求脉冲 |
| `pulse_overshoot_us` | 两轮主机侧活动时间的较大值减去请求脉冲；正数表示动作仍超时 |
| `set_m1_us` / `set_m2_us` | 两条启动命令各自的发送到响应时间 |
| `stop_m1_us` / `stop_m2_us` | 两条停止命令各自的发送到响应时间 |
| `m1_active_host_us` / `m2_active_host_us` | 对应电机从 SET 发送到 STOP 发送的主机侧活动时间 |
| `*_ack` / `*_nack` / `*_timeout` | 每条 UART 命令的响应结果 |
| `*_bytes_written` / `*_short_write` / `*_write_errno` | 非阻塞 UART 写入是否完整以及错误码 |
| `*_read_errno` | UART 响应等待期间的 `select/read` 错误码 |
| `actuation_total_us` | 从调用启动命令到两条停止命令返回的总时间，不含 CSV 写入 |
| `frame_total_us` | 本帧从开始取图到该动作结束的时间，使用单调时钟 |

如果相邻 `frame_id` 出现多个同方向 `action_id`，但 `m1_active_host_us/m2_active_host_us` 接近请求脉冲，说明主要是慢反馈下的重复决策。如果只有一个动作但活动时间或 `actual_sleep_us` 明显放大，则继续检查 StarryOS 的定时器唤醒、UART ACK 等待和单核调度。

Linux 与 Starry 对比前应确认输入文件相同：

```bash
sha256sum tennis tennis.rknn tennis.conf
```

参数：

| 参数 | 含义 |
| --- | --- |
| `tennis.rknn` | RKNN 模型文件路径 |
| `/dev/ttyS6` | 底盘 UART 设备 |
| `0` | UVC 设备索引 |
| `/dev/ttyS3` | 机械臂 UART 设备 |

完整流程异常时，应先使用前面的单项测试定位异常阶段，再决定是否调整底层驱动、NPU 性能或 `tennis.conf` 参数。

同一 `frame_id` 可能因抓取复合动作产生多行，这些行会重复本帧的感知阶段数据；按帧统计性能时应先按 `frame_id` 去重，动作时序分析则保留全部行。UVC 采集继续采用单槽 latest-frame 策略：消费者尚未取走时，新回调覆盖旧帧；`uvc_sequence` 和 `uvc_overwritten_total` 会把这种丢帧明确记录下来。

## 当前推荐运行流程

本节根据 2026-08-12 的板端复测更新。`full800` 已出现 RKNPU 提交超时，`full600` 在连续 20 次纯 NPU 测试中保持零错误；同时，感知 RR 已收窄到 `rknn_run` 窗口，部署新二进制后必须先通过 observe 验证，再进入 drive。

```text
Starry 启动：rknpu.clock_profile=full rknpu.freq_mhz=600
用户程序：TENNIS_PERF_MODE=aggressive
NPU core：auto（显式设置 TENNIS_NPU_CORES=auto）
```

`aggressive` 在当前代码中使用 NPU auto，并启用 `rknn_run` RR30 与底盘动作 RR50。命令仍显式设置 `TENNIS_NPU_CORES=auto`，避免板端误用旧二进制的 aggressive 默认值。

### U-Boot 启动 StarryOS

opi 输入：

```bash
mmc dev 1
fatload mmc 1:1 0x00400000 /starry/starryos.bin
fatload mmc 1:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=d5623266-ac45-fe4d-977a-2e84426ad40a rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=600"
fdt set /chosen stdout-path "serial2:1500000n8"
fdt print /chosen bootargs
booti 0x00400000 - 0x48000000
```

如果之后重新烧录 Linux，先在板端 Linux 用下面命令确认 `mmcblk0p2` 的 `PARTUUID`，再同步替换上面的 `root=PARTUUID=...`：

```bash
lsblk -o NAME,FSTYPE,SIZE,MOUNTPOINT,PARTUUID
```

### StarryOS 主抓球流程

板端 StarryOS 输入：

```bash
cd /home/orangepi/starry/app
env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=auto \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

启动后重点确认日志中出现：

```text
LIVE_PERCEPTION_SCHED requested_priority=30 ... scope=rknn-input-run-window verified=1
LIVE_PERF_CONFIG mode=aggressive npu_cores=auto perception_priority=30 motor_priority=50 verified=1
MOTOR_UART_IO mode=paired
[detect] NPU cores=auto (runtime default)
```

### SOTA 状态机 benchmark

用于复现实验数据、导出 CSV：

```bash
cd /home/orangepi/starry/app
TS=$(date +%Y%m%d_%H%M%S)
env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=auto \
  ./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 50 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-full600-aggressive_${TS}.csv"
```

只观察、不带动作的对照命令：

```bash
cd /home/orangepi/starry/app
TS=$(date +%Y%m%d_%H%M%S)
env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=auto \
  ./tennis bench-live tennis.rknn none 0 none \
  --warmup 5 \
  --repeat 50 \
  --mode observe \
  --require-ball on \
  --csv "result/bench-live-full600-aggressive-observe_${TS}.csv"
```

首次部署收窄调度窗口后的二进制时，先将 `--require-ball` 设为 `off` 运行 30 轮 observe。只有 `BENCH_LIVE_SUMMARY` 无取帧/解码失败且 `/proc/rknpu_stats` 中 `timeout=0`，才能悬空车轮继续 drive 测试。

### 结果拉取

Windows CMD/PowerShell：

```bat
scp -r orangepi@192.168.137.250:/home/orangepi/starry/app/result G:\OS\result
```

如果重烧 Linux 后提示 host key 变化：

```bat
ssh-keygen -R 192.168.137.250
```
