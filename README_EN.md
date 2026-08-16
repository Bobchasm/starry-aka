# Project 4: AIOS Design and Optimization for Edge Intelligence

<p align="center">
2026 National College Computer System Capability Competition - OS Challenge Track
</p>

<p align="center">
  <strong>RK3588 / Orange Pi 5 Plus / StarryOS / Robot Ball Pickup</strong>
</p>

<p align="center">
  <a href="./README.md">中文</a> | <a href="./README_EN.md">English</a>
</p>

---

### 1. Overview

This repository archives our code, documents, reports, and experiment artifacts for `proj4: AIOS Design and Optimization for Edge Intelligence` in the 2026 National College Computer System Capability Competition OS challenge track. The project targets robotic ball pickup on `RK3588 / Orange Pi 5 Plus`, focusing on system adaptation, user-space robot logic, benchmark design, and system optimization for a real closed-loop workload.

The repository mainly consists of two parts:

- `aka-rk3588/`: robot user-space application, state machine, camera capture, motor and arm control, benchmarks, and runtime configuration
- `tgoskits/`: StarryOS / ArceOS workspace used by this project

### 2. Problem and Team Information

| Item | Value |
| --- | --- |
| Problem ID | `proj4` |
| Problem Title | AIOS Design and Optimization for Edge Intelligence |
| Team ID | `T202610056999988` |
| Team Name | 火锅宇泡面 |
| University | Tianjin University |
| Team Members | Wenli Fan, Siyu Lu, Mingjing Dai |

### 3. Submission Materials

#### 3.1 Preliminary Round

| Material | Path |
| --- | --- |
| Slides | `submit/初赛ppt.pptx` |
| Technical Report | `submit/初赛技术文档.pdf` |
| Demo Video | `submit/初赛演示视频.mp4` |

#### 3.2 Final Round

| Material | Path |
| --- | --- |
| Slides | `TODO` |
| Technical Report | `report/final/` |
| Demo Video | `TODO` |
| AI Usage Report | `TODO` |

### 4. Repository Layout

```text
project3136859-381631/
├── aka-rk3588/   # Robot user-space application
├── data/         # Experiment data and CSV outputs
├── docs/         # Workflow notes, guides, and optimization records
├── report/       # LaTeX sources and generated reports
├── scripts/      # Helper scripts
├── submit/       # Submission artifacts
└── tgoskits/     # StarryOS / ArceOS workspace
```

### 5. Environment and Hardware

#### 5.1 Development Environment

| Item | Description |
| --- | --- |
| Host System | WSL / Linux (Ubuntu) development environment |
| System Build | Rust toolchain + Cargo xtask |
| User Program Build | CMake + GCC / G++ |
| Board-side Runtime | Orange Pi Linux / StarryOS |
| Communication | Serial console, SCP/SSH, manual U-Boot boot |

Common host-side build dependencies can be installed with:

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

The Rust toolchain can be prepared with:

```bash
curl https://sh.rustup.rs -sSf | sh
rustup default stable
rustup target add aarch64-unknown-none-softfloat
```

In addition, building and running `aka-rk3588/` requires:

- RKNN Runtime headers and shared libraries
- `libuvc` / `libusb-1.0` / `libturbojpeg`
- the board-side `runtime_lib` directory

For concrete path conventions and deployment details, see:

- `aka-rk3588/CMakeLists.txt`
- `docs/a-工作流.md`

#### 5.2 Board-side Directory Layout

The board-side runtime usually follows the layout below:

```text
/home/orangepi/starry/
├── app/                    # Board-side executable directory
│   ├── tennis              # Main program / benchmark entry
│   ├── tennis.conf         # Runtime configuration
│   ├── tennis.rknn         # RKNN model
│   ├── runtime_lib/        # RKNN / UVC / JPEG runtime libraries
│   └── result/             # Benchmark CSVs, traces, experiment outputs
├── starryos/               # Temporary deployment directory for StarryOS
│   ├── starryos.bin
│   └── orangepi-5-plus.dtb
└── scripts/                # Board-side helper scripts

/boot/
└── starry/                 # Files loaded by U-Boot when booting StarryOS
    ├── starryos.bin
    └── orangepi-5-plus.dtb
```

#### 5.3 Hardware

| Item | Description |
| --- | --- |
| Development Board | Orange Pi 5 Plus |
| SoC | RK3588 |
| NPU | RKNN Runtime / RKNPU |
| Input Device | UVC camera |
| Actuators | UART-controlled drive motors and robotic arm |
| Rootfs Medium | eMMC or SD card, depending on the debugging stage |

### 6. Optimization Summary

| Category | Key Point | Summary |
| --- | --- | --- |
| User Program | Closed-loop state machine | Organized search, tracking, approach, and grab into one unified state machine, with benchmark and trace export support |
| Scheduling | Multi-level queue | Added priority-aware ready queue behavior to StarryOS |
| Scheduling | RR priority | Enabled real-time scheduling windows through standard scheduling interfaces |
| Scheduling | I/O wakeup preemption | Fixed preemption for high-priority tasks waking from UART and I/O waits |
| Memory | GEM lifetime | Fixed the lifecycle of RKNPU GEM buffers across mapping and release paths |
| Inference | NPU core / output format | Evaluated and tuned NPU core masks, FP16 output path, and post-processing behavior |
| Hardware Init | NPU clock / frequency | Added clock profile and target frequency control for RKNPU |
| Stability | UVC frame stability | Reduced bad-frame propagation and invalid samples in the capture path |

Detailed records are available in the `/docs` directory.

### 7. Benchmarks

The repository includes several benchmark layers around the real robot closed loop:

- `bench-image`: single-image inference path
- `bench-live --mode observe`: live camera input with perception-only shadow control
- `bench-live --mode drive`: full state-machine loop with real motor and arm actions
- `bench-uvc / bench-motor / bench-arm`: subsystem-level hardware tests

Key metrics include:

| Metric | Meaning |
| --- | --- |
| `decode_preprocess_us` | MJPEG decode, resize, letterbox, and input preprocessing time for one frame |
| `inputs_set_us` | Time to submit input tensors to RKNN Runtime |
| `rknn_run_us` | Main NPU inference and wait-for-completion time |
| `outputs_get_us` | Time to fetch output tensors from RKNN Runtime |
| `postprocess_us` | Detection parsing, filtering, NMS, and result assembly time |
| `actuation_us` | Motor and robotic-arm action time for one loop |
| `loop_total_us` | End-to-end state-machine loop time from frame acquisition to action completion |

### 8. Selected Results

The existing reports and experiment data support the following high-level conclusions:

- StarryOS improved from an initial second-level `rknn_run` path to a sub-second, then roughly hundred-millisecond range after scheduling fast-path and NPU initialization work
- `TENNIS_PERF_MODE=rr` and `aggressive` are the most important runtime modes for overall loop improvement
- The `600` clock profile setup and a stable NPU frequency configuration gave better end-to-end stability in the state-machine tests

### 9. Common Commands

#### 9.1 Build StarryOS

Run in `tgoskits/`:

```bash
cd tgoskits
cargo xtask starry quick-start orangepi-5-plus build
```

Artifacts include:

- `tgoskits/target/aarch64-unknown-none-softfloat/release/starryos.bin`
- `tgoskits/os/StarryOS/configs/board/orangepi-5-plus.dtb`

#### 9.2 Build the User Program

Run in `aka-rk3588/`:

```bash
cd aka-rk3588
./build_rk3588.sh
```

Common build artifacts include:

- `aka-rk3588/build/tennis`
- intermediate outputs under `aka-rk3588/build/lib/`, depending on the build mode

The following files are typically deployed to `/home/orangepi/starry/app/` on the board:

- `tennis`
- `tennis.conf`
- `tennis.rknn`
- `runtime_lib/`

#### 9.3 QEMU Boot

StarryOS quick verification in QEMU:

```bash
cd tgoskits
cargo xtask starry rootfs --arch aarch64
cargo xtask starry qemu --arch aarch64
```

#### 9.4 Board-side Boot

The board-side workflow usually looks like this:

1. Boot Linux into the board rootfs.
2. Place `starryos.bin` and `dtb` under `/boot/starry/`.
3. Use `fatload + booti` in U-Boot to start StarryOS.

For detailed steps, see:

- `docs/a-工作流.md`
- `docs/a-robot-test.md`

#### 9.5 Common Benchmark Commands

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

#### 9.6 Current SOTA

The currently recommended StarryOS boot sequence in U-Boot is:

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

Here:

- `rknpu.clock_profile=full` enables the currently stable full clock configuration
- `rknpu.freq_mhz=600` uses the stable NPU frequency validated on the board
- `root=PARTUUID=...` should be replaced with the actual rootfs partition identifier when needed

The recommended continuous runtime command on the board is:

```bash
cd /home/orangepi/starry/app
export LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib
unset TENNIS_PERCEPTION_PRIORITY
unset TENNIS_SCHED_PRIORITY
export TENNIS_PERF_MODE=aggressive
export TENNIS_NPU_CORES=auto
./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

### 10. License and Notes

This repository is licensed under the Apache License 2.0. See [LICENSE](LICENSE).

The project references, reuses, or compares against the following public code and documentation resources during development:

| Source | Link | Purpose of Use | License / Authorization | Notes |
| --- | --- | --- | --- | --- |
| Starry baseline repository | `https://github.com/pengzechen/tgoskits.git` | Base workspace for StarryOS / ArceOS, including system structure, build flow, drivers, and board support references | Subject to the upstream repository license | The `tgoskits/` directory in this repository is developed on top of that upstream workspace |
| Tennis pickup baseline program | `https://github.com/pengzechen/aka-rk3588.git` | Baseline RK3588 user-space application for camera capture, RKNN inference, chassis control, and basic state-machine logic | Subject to the upstream repository license | The `aka-rk3588/` directory extends and optimizes that baseline |
| Robot controller example program | `https://github.com/chenlongos/robot-controller.git` | Reference for low-level robot control interfaces, serial interaction, and actuator control ideas | Subject to the upstream repository license | Used mainly for implementation comparison and control-path debugging |
| Desktop-Wanderer open-source tennis pickup robot project | `https://github.com/my-robot-army/Desktop-Wanderer` | Reference for task flow from pickup to bucket delivery, arm-control logic, and parts of the state-machine design | Subject to the upstream repository license | Used mainly for behavior comparison and experiment design |
| LeRobot robotics framework | `https://github.com/huggingface/lerobot` | Reference for robot observation abstractions, actuator interfaces, and high-level control framework design | Apache License 2.0 or as specified by the upstream repository | Used mainly as a framework and interface-design reference |