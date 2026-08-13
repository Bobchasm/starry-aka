# UVC 帧稳定性问题修复记录

## 问题现象

在 Starry 上运行 `bench-live` 或整车程序时，曾出现大量无效数据：

- `bench-live` CSV 中多行 `rknn_run_us=0`。
- 串口输出连续出现 `bench-live: decode failed`。
- 小车看起来不动或偶尔动几下后不再正常追球。
- `drive` 模式下问题更明显，`observe` 模式下也会出现。

关键日志包括：

```text
[decode] jpeg-boundary failed: len=22884 payload_len=0 head=ffd8 tail=d4fc
[decode] decompress failed: len=36702 payload_len=36702 head=ffd8 tail=ffd9 err=Corrupt JPEG data
[UvcCapture] drop invalid MJPEG frame: fmt=7 len=50792 head=ffd8 tail=f7a9
```

这些日志说明失败发生在 `capture.getFrame -> decode_mjpeg_letterbox` 阶段，还没有进入 RKNN 推理。

## 根因分析

问题不是 NPU 输出错误，也不是状态机逻辑直接导致。

主要原因是 UVC 采集层会偶发收到不完整或损坏的 MJPEG 帧，但旧逻辑会把这些帧直接发布给上层：

```text
UVC callback
  -> pending_data_
  -> bench-live/main loop
  -> decode_mjpeg_letterbox
  -> decode failed
  -> 本轮没有进入 rknn_run
```

坏帧主要有两类：

- 不完整帧：有 JPEG 起始 `FFD8`，但没有结束 `FFD9`。
- 内容损坏帧：头尾完整，但 JPEG 扫描段内部损坏，例如 bad Huffman code。

Starry 上这个问题更容易暴露，原因是视觉闭环很慢。一次 `rknn_run` 可能需要 1 秒以上，而摄像头仍以 30 FPS 回调。旧的单槽缓存会不断被新帧覆盖，一旦最后覆盖进去的是坏帧，上层下一轮就会读到坏数据。

`drive` 模式下更严重，是因为电机和机械臂动作会进一步增加 USB/UVC 或调度抖动；但 `observe` 模式也能复现，说明基础问题在采集链路。

## 修复方案

### 1. UVC 层拒绝发布不完整 MJPEG 帧

在 `UvcCapture::on_frame` 中增加完整性检查。只有满足以下条件的帧才会写入 `pending_data_`：

```text
frame_format == UVC_FRAME_FORMAT_MJPEG
data[0..1] == FF D8
data[end-2..end-1] == FF D9
```

不满足条件的帧直接丢弃，并统计 `dropped_invalid_total`。

这样可以避免半截帧污染上层推理流程。

### 2. 增加 JPEG 解码诊断

`decode_mjpeg_letterbox` 增加有限日志，记录：

- 失败阶段。
- 原始长度。
- JPEG payload 长度。
- 头尾字节。
- TurboJPEG 错误信息。

诊断日志只打印前几次，避免长期运行时刷屏。

### 3. 收窄 YOLO 配置的编译作用域

原先为了修正单类模型的 `OBJ_CLASS_NUM`，使用 target 级别的强制 include：

```cmake
target_compile_options(tennis PRIVATE -include detect/yolov8_model_config.hpp)
```

这会把 YOLO 头文件注入到 UVC、UART、电机和 benchmark 等所有源文件中，污染公共路径。

现在改为只对检测相关源文件生效：

- `postprocess.cc`
- `yolov8.cc`
- `detect/detect.cpp`
- `perf/bench_image.cpp`
- `perf/live_loop_bench.cpp`
- `tennis.cpp`

## 修复效果

修复前，`observe` 模式曾出现大量 decode failure，例如 100 轮中失败 39 轮。

修复后的一次 `observe` 测试结果：

```text
BENCH_LIVE_SUMMARY total=100 success=92 failed=8 has_ball=92 no_ball=8
```

其中真正没有进入 NPU 的 decode failure 只剩少数；多数 failed 是 `--require-ball on` 下没有检测到球，不再是摄像头帧损坏导致。

## 当前剩余问题

UVC 层已经能挡住不完整 MJPEG 帧，但仍可能出现头尾完整、内部损坏的 JPEG：

```text
head=ffd8 tail=ffd9 err=Corrupt JPEG data: bad Huffman code
```

这类问题说明底层 USB/UVC 链路仍然偶发产生损坏数据。后续可以继续做：

- 连续坏帧计数。
- 坏帧比例写入 benchmark CSV。
- 连续坏帧后重启 UVC stream。
- 在 Starry USB/UVC 驱动中排查包重组、DMA、缓存一致性问题。

后续 100 轮调度复测进一步发现，当 RKNN 输入提交与运行窗口使用 RR、而 libuvc 回调线程仍为普通优先级时，RKNN 长尾能够消除，但内部 JPEG 损坏率会上升。当前实现因此在 `rr/aggressive` 模式下让 libuvc stream 回调线程使用与感知窗口相同的 RR 优先级；主控制线程仍以普通优先级等待和解码帧。启动时通过 `UVC_CALLBACK_SCHED ... scope=stream-thread verified=1` 确认设置作用于真正的回调线程，而不是主线程。

## 结论

此次问题的直接原因是采集层把不完整 MJPEG 帧发布给上层，导致解码失败和 benchmark 大量无效数据。

修复后，UVC 层只发布完整 MJPEG 帧，`bench-live` 的 drive/observe 语义保持不变，视觉输入链路稳定性明显改善。
