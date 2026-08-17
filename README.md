# Project 4: 面向边缘智能的 AIOS 设计与优化

<p align="center">
2026 全国大学生计算机系统能力大赛 - OS功能挑战赛道
</p>

<p align="center">
  <strong>RK3588 / Orange Pi 5 Plus / StarryOS / Robot Ball Pickup</strong>
</p>

<p align="center">
  <a href="./README.md">中文</a> | <a href="./README_EN.md">English</a>
</p>

---

### 1 简介

本仓库为全国大学生操作系统比赛 `proj4：面向边缘智能的 AIOS 设计与优化` 的项目代码与材料归档。项目目标是在 `RK3588 / Orange Pi 5 Plus` 平台上，完成面向真实机器人抓球任务的系统适配、用户程序开发、基准测试与系统优化。

本项目主要由两部分构成：

- `aka-rk3588/`：目标机器人用户程序、状态机、摄像头采集、机械臂/底盘控制、benchmark 与运行时配置等
- `tgoskits/`：StarryOS / ArceOS 工程

### 2 赛题与队伍信息

| 项目 | 内容 |
| --- | --- |
| 赛题编号 | `proj4` |
| 赛题名称 | 面向边缘智能的 AIOS 设计与优化 |
| 队伍编号 | `T202610056999988` |
| 队伍名称 | 火锅宇泡面 |
| 队伍院校 | 天津大学 |
| 队伍成员 | 范文丽 卢思宇 戴茗静 |

### 3 提交材料索引

完整材料说明请参阅 [`submit/README.md`](./submit/README.md)。

#### 3.1 初赛材料

| 材料 | 路径 |
| --- | --- |
| 初赛 PPT | [submit/初赛ppt.pptx](./submit/初赛ppt.pptx) |
| 初赛技术文档 | [submit/初赛技术文档.pdf](./submit/初赛技术文档.pdf) |
| 初赛演示视频 | [百度网盘视频文件夹](./submit/README.md#视频文件) |

#### 3.2 决赛材料

| 材料 | 路径 |
| --- | --- |
| 决赛 PPT | [submit/决赛PPT.pdf](./submit/决赛PPT.pdf) |
| 决赛技术文档 | [submit/决赛技术文档.pdf](./submit/决赛技术文档.pdf) |
| 决赛演示视频 | [submit/决赛演示视频.mp4](./submit/决赛演示视频.mp4) |
| 答辩视频 | [百度网盘视频文件夹](./submit/README.md#视频文件) |

### 4. 仓库结构

```text
project3136859-381631/
├── aka-rk3588/   # 机器人用户程序
├── docs/         # 文档
├── report/       # 技术报告Latex工程
├── scripts/      # 辅助脚本
├── submit/       # 提交材料归档
└── tgoskits/     # StarryOS / ArceOS 工程
```

### 5. 环境与硬件

#### 5.1 开发环境

| 项目 | 说明 |
| --- | --- |
| 主机系统 | WSL / Linux (Ubuntu) 开发环境 |
| 系统构建 | Rust toolchain + Cargo xtask |
| 用户程序构建 | CMake + GCC / G++ |
| 板端运行环境 | Orange Pi Linux / StarryOS |
| 通信方式 | 串口、SCP/SSH、U-Boot 手动启动 |

主机侧常用构建依赖可按如下方式安装：

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  pkg-config \
  curl \
  python3 \
  python3-pip \
  gcc-aarch64-linux-gnu \
  g++-aarch64-linux-gnu \
  device-tree-compiler \
  u-boot-tools \
  qemu-system-aarch64
```

Rust 工具链可通过 `rustup` 准备：

```bash
curl https://sh.rustup.rs -sSf | sh
rustup default stable
rustup target add aarch64-unknown-none-softfloat
```

此外，`aka-rk3588/` 的构建与运行还依赖以下组件：

- RKNN Runtime 相关头文件与动态库
- `libuvc` / `libusb-1.0` / `libturbojpeg`
- 板端运行时库目录 `runtime_lib`

具体路径约定和部署方式请参考：

- [`aka-rk3588/CMakeLists.txt`](./aka-rk3588/CMakeLists.txt)
- [`docs/a-工作流.md`](./docs/a-工作流.md)

Linux 与 Starry 重启调转见 [`docs/a-后阶段系统进入流程.md`](./docs/a-后阶段系统进入流程.md)。

#### 5.2 板端目录结构

板端运行时通常约定如下目录布局：

```text
/home/orangepi/starry/
├── app/                    # 板端可执行程序目录
│   ├── tennis              # 主程序 / benchmark 入口
│   ├── tennis.conf         # 运行参数配置
│   ├── tennis.rknn         # RKNN 模型
│   ├── runtime_lib/        # RKNN / UVC / JPEG 等运行时动态库
│   └── result/             # benchmark CSV、trace、实验输出
├── starryos/               # 待部署的 StarryOS 产物暂存目录
│   ├── starryos.bin
│   └── orangepi-5-plus.dtb
├── yolov8/  
└── scripts/                # 板端辅助脚本

/boot/
└── starry/                 # U-Boot 启动 StarryOS 时读取的镜像与 dtb
    ├── starryos.bin
    └── orangepi-5-plus.dtb
```

#### 5.3 硬件环境

| 项目 | 说明 |
| --- | --- |
| 开发板 | Orange Pi 5 Plus |
| SoC | RK3588 |
| NPU | RKNN Runtime / RKNPU |
| 输入设备 | UVC 摄像头 |
| 执行机构 | 串口底盘电机、机械臂 |
| Rootfs 介质 | eMMC 或 SD（调试阶段可切换） |

### 6. 优化工作概览

| 类别 | 关键点 | 简述 |
| --- | --- | --- |
| 用户程序 | 状态机闭环 | 将搜索、跟踪、靠近、抓取组织为统一状态机，并补齐 benchmark 与 trace 导出 |
| 调度优化 | 多级队列 | 为 StarryOS 增加优先级感知的 ready queue 结构 |
| 调度优化 | RR 优先级 | 支持用户程序通过标准调度接口进入实时调度窗口 |
| 调度优化 | I/O 唤醒抢占 | 修复高优先级任务从 UART/I/O 等待唤醒后的抢占路径 |
| 内存修复 | GEM 生命周期 | 修复 RKNPU GEM 缓冲在映射/释放过程中的生命周期问题 |
| 推理优化 | NPU core / 输出格式 | 对 NPU core mask、FP16 输出路径、后处理链路进行消融和调整 |
| 硬件初始化 | NPU 时钟/频率 | 为 RKNPU 增加 clock profile 与频率配置入口 |
| 稳定性修复 | UVC 帧稳定性 | 修复单槽覆盖与坏帧传播问题，减少无效采样 |

更详细的记录可见 [`docs/`](./docs/) 下的文档记录。

### 7. Benchmark

围绕真实抓球闭环构建了多层 benchmark：

- `bench-image`：单图推理链路测试
- `bench-live --mode observe`：实时摄像头输入下的纯感知链路测试
- `bench-live --mode drive`：包含底盘/机械臂动作的完整状态机循环测试
- `bench-uvc / bench-motor / bench-arm`：硬件子阶段测试

核心指标包括：

| 指标 | 含义 |
| --- | --- |
| `decode_preprocess_us` | 单帧 MJPEG 解码、缩放、letterbox 与输入预处理耗时 |
| `inputs_set_us` | 将输入张量提交给 RKNN Runtime 的耗时 |
| `rknn_run_us` | NPU 执行推理与等待返回的主体耗时 |
| `outputs_get_us` | 从 RKNN Runtime 取回输出张量的耗时 |
| `postprocess_us` | 检测框解析、筛选、NMS 与结果整理耗时 |
| `actuation_us` | 底盘和机械臂执行本轮动作指令的耗时 |
| `loop_total_us` | 一轮状态机循环从取帧到动作完成的总耗时 |

### 8. 部分验证结果

以下结果为仓库中已有实验与报告的概括性结论：

- StarryOS 相比初始秒级 `rknn_run` 路径，在调度快路径与 NPU 初始化优化后可显著下降到百毫秒级区间
- `TENNIS_PERF_MODE=rr` 与 `aggressive` 是整轮性能跃迁的关键运行模式
- `600` 时钟 profile 与较高 NPU 频率配置在状态机测试中表现出更好的稳定性

### 9. 常用命令

#### 9.1 构建 StarryOS

在 `tgoskits/` 中执行：

```bash
cd tgoskits
cargo xtask starry quick-start orangepi-5-plus build
```

产物包括：

- `tgoskits/target/aarch64-unknown-none-softfloat/release/starryos.bin`
- `tgoskits/os/StarryOS/configs/board/orangepi-5-plus.dtb`

#### 9.2 构建用户程序

在 `aka-rk3588/` 中执行：

```bash
cd aka-rk3588
./build_rk3588.sh
```

常见构建产物包括：

- `aka-rk3588/build/tennis`
- `aka-rk3588/build/lib/` 下的相关中间产物（视构建方式而定）

板端部署时通常会将以下文件同步到 `/home/orangepi/starry/app/`：

- `tennis`
- `tennis.conf`
- `tennis.rknn`
- `runtime_lib/`

#### 9.3 QEMU 启动（功能验证）

StarryOS 的 QEMU 快速验证入口：

```bash
cd tgoskits
cargo xtask starry rootfs --arch aarch64
cargo xtask starry qemu --arch aarch64
```

#### 9.4 板端启动

板端实际环境通常采用：

1. Linux 启动到板端 rootfs
2. 将 `starryos.bin` 与 `dtb` 放入 `/boot/starry/`
3. 通过 U-Boot 使用 `fatload + booti` 启动 StarryOS

详细操作参考以下文档：

- [`docs/a-工作流.md`](./docs/a-工作流.md)
- [`docs/a-robot-test.md`](./docs/a-robot-test.md)

#### 9.5 常用 benchmark 命令

```bash
cd /home/orangepi/starry/app

./tennis bench-live tennis.rknn none 0 none \
  --warmup 5 \
  --repeat 50 \
  --mode observe \
  --require-ball on \
  --csv "result/bench-live-observe.csv"

./tennis bench-live tennis.rknn /dev/ttyS6 0 /dev/ttyS3 \
  --warmup 5 \
  --repeat 50 \
  --mode drive \
  --require-ball on \
  --csv "result/bench-live-drive.csv"
```

#### 9.6 当前 SOTA

StarryOS 启动时，U-Boot 中推荐的 `bootargs` 为：

```bash
fatload mmc 0:1 0x00400000 /starry/starryos.bin
fatload mmc 0:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=ca3a6742-73b5-0e47-88fc-957069dd5ead rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=600"
fdt set /chosen stdout-path "serial2:1500000n8"
fdt print /chosen bootargs
booti 0x00400000 - 0x48000000
```

其中：

- `rknpu.clock_profile=full`：启用当前稳定的完整时钟配置
- `rknpu.freq_mhz=600`：使用当前板端验证较稳定的 NPU 频率
- `root=PARTUUID=...`：需要替换为实际 rootfs 所在分区的 `PARTUUID`

用户程序侧，当前推荐使用持续运行命令：

```bash
cd /home/orangepi/starry/app
export LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib
unset TENNIS_PERCEPTION_PRIORITY
unset TENNIS_SCHED_PRIORITY
export TENNIS_PERF_MODE=aggressive
export TENNIS_NPU_CORES=auto
./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

### 10. 开源协议与说明

本仓库采用 `Apache License 2.0` 开源，详见 [LICENSE](LICENSE)。

本项目在开发过程中参考、复用或对照了如下公开代码与文档资源：

| 来源 | 链接 | 使用目的 | 授权或协议 | 说明 |
| --- | --- | --- | --- | --- |
| Starry 基线仓库 | `https://github.com/pengzechen/tgoskits.git` | 作为 StarryOS / ArceOS 工作区基础，参考系统结构、构建方式、驱动与板级适配实现 | 以原仓库实际许可证为准 | 本仓库中的 `tgoskits/` 目录基于其上游工作区继续开发 |
| 网球拾取基线程序 | `https://github.com/pengzechen/aka-rk3588.git` | 作为 RK3588 用户程序基线，参考摄像头采集、RKNN 推理、底盘控制与基础状态机实现 | 以原仓库实际许可证为准 | 本仓库中的 `aka-rk3588/` 在其基础上进行了功能扩展和优化 |
| 机器人控制示例程序 | `https://github.com/chenlongos/robot-controller.git` | 参考底层机器人控制接口、串口交互与执行机构控制思路 | 以原仓库实际许可证为准 | 用于对照实现与排查控制链路问题 |
| 开源网球拾取机器人项目 Desktop-Wanderer | `https://github.com/my-robot-army/Desktop-Wanderer` | 参考抓球到找桶的任务流程、机械臂控制逻辑与部分状态机设计思路 | 以原仓库实际许可证为准 | 主要用于对照行为逻辑与实验流程设计 |
| LeRobot 机器人框架 | `https://github.com/huggingface/lerobot` | 参考机器人观测、执行器抽象与上层控制框架设计 | Apache License 2.0 等以上游仓库说明为准 | 主要作为控制框架与接口设计参考 |
