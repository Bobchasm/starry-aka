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


# 开发工作流

---

板子上固定目录结构 (板端linux/starry端相同)：

```
/home/orangepi/starry
├── starryos/                    # starry 构建产物
│   ├── orangepi-5-plus.dtb
│   └── starryos.bin
├── aka-rk3588/          # 应用程序源码，对标仓库/project3136859-381631/aka-rk3588
│   ├── CMakeLists.txt
│   ├── build_rk3588.sh          # 板端/交叉编译脚本
│   ├── tools/
│   │   └── photo_infer_pick.sh  # 拍照+推理+抓取+记录辅助脚本
│   └── build/                   # 板端编译输出目录
│       ├── tennis               # 编译出的可执行文件
│       └── ...
├── app/                         # 实际运行目录
│   ├── tennis                   # 当前运行的主程序
│   ├── tennis.conf              # 当前运行使用的配置文件
│   ├── tennis.rknn              # 模型文件
│   ├── runtime_lib/             # 运行时动态库
│   ├── test-images/             # benchmark 输入图片样本
│   ├── result/                  # 单步测试输出图片和 benchmark CSV
│   └── uvc-fps-c/               # 相机相关测试/依赖目录
└── yolov8/
```

现状概括:

- eMMC 保留一套可正常启动的 Linux 系统和 ext4 根文件系统
- 在板端 Linux 里编译、安装和准备 StarryOS 要运行的用户程序，如 tennis、模型文件和相关动态库
- StarryOS 本身作为单独的内核镜像 starryos.bin 启动，但启动后通过 bootargs 指向同一个 eMMC ext4 分区作为 rootfs
- Linux 和 StarryOS 共用 eMMC 上同一个根文件系统：Linux 负责日常开发、编译、拷贝文件和修复环境、基线，StarryOS 启动后直接看到这些文件并执行其中的程序
- 当前启动链路不依赖 TFTP，starry 启动用的 starryos.bin 和 orangepi-5-plus.dtb 放在 eMMC 的 /boot/starry/ 目录下，由 U-Boot 从 eMMC 读取后用 booti 启动
- 用户态程序也放在同一个 eMMC rootfs 中，所以在 Linux 下更新文件后，重启进 StarryOS 就能直接测试
- 由于 Linux 和 StarryOS 共用同一个 eMMC rootfs，Linux 专用配置命令（如网卡 IP、`/etc/resolv.conf`、NetworkManager、netplan、systemd 配置）只能在 Linux 下执行，不要在 Starry shell 中运行

## Linux 重烧后的重新适配

1. 重烧后进入 linux 查找现在根文件系统分区的 UUID：

```bash
blkid
lsblk -o NAME,FSTYPE,SIZE,MOUNTPOINT,PARTUUID
```

找到 `/dev/mmcblk0p2` 对应的最新 `PARTUUID`，然后在本文档中查找旧id全文替换成新的UUID，即修改后面uboot中输入的uuid

2. UART overlay
   - 重烧后通常会丢失底盘和机械臂串口的设备树 overlay
   - 当前 Orange Pi 5 Plus 板测工作流使用：
     - 底盘：`/dev/ttyS6`
     - 机械臂：`/dev/ttyS3`

运行修改：

```bash
```bash
sudo sed -i '/^overlay_prefix=/c\overlay_prefix=rk3588' /boot/orangepiEnv.txt && \
sudo sed -i '/^overlays=/c\overlays=uart3-m1 uart6-m1' /boot/orangepiEnv.txt && \
grep -q '^overlay_prefix=' /boot/orangepiEnv.txt || echo 'overlay_prefix=rk3588' | sudo tee -a /boot/orangepiEnv.txt >/dev/null && \
grep -q '^overlays=' /boot/orangepiEnv.txt || echo 'overlays=uart3-m1 uart6-m1' | sudo tee -a /boot/orangepiEnv.txt >/dev/null && \
cat /boot/orangepiEnv.txt
```

修改后重启 reboot，并确认：

```bash
ls -l /dev/ttyS*
for n in /proc/device-tree/*serial* /proc/device-tree/*/*serial*; do
  [ -e "$n/status" ] && echo "$n: $(tr -d '\0' < "$n/status")"
done
```

- 期望至少看到：
  - `/dev/ttyS3`
  - `/dev/ttyS6`
  - 对应 `serial@...: okay`

3. 目录准备

```bash
mkdir starry
cd starry
mkdir starryos scripts
```

3. Linux 配网脚本上传

仓库中存了一份脚本在 `/scripts/setup-board-net.sh`

```bash
# 板端linux
sudo ip link set enP3p49s0 up
sudo ip addr flush dev enP3p49s0
sudo ip addr add 192.168.137.250/24 dev enP3p49s0
sudo ip route flush default
sudo ip route add default via 192.168.137.1 dev enP3p49s0
printf "nameserver 223.5.5.5\nnameserver 8.8.8.8\n" | sudo tee /etc/resolv.conf
ping -c 3 192.168.137.1
ping -c 3 8.8.8.8
```

```bash
# 本机电脑
ssh-keygen -R 192.168.137.250  # 清理旧密钥

scp G:\OS\scripts\setup-board-net.sh orangepi@192.168.137.250:/home/orangepi/starry/scripts
```

4. starry 和 用户程序部署

板端Linux：

```bash
# 安装工具
sudo apt update
sudo apt install -y build-essential cmake pkg-config git
sudo apt install -y libusb-1.0-0-dev libuvc-dev libturbojpeg-dev libsndfile1-dev
# yolo依赖，github访问不了就本地yolo scp上去
git clone https://github.com/airockchip/rknn_model_zoo.git yolov8
```

本机电脑：

```bash
# 用户程序相关
scp -r app orangepi@192.168.137.250:/home/orangepi/starry
scp -r aka-rk3588 orangepi@192.168.137.250:/home/orangepi/starry

# starry 系统相关
scp G:\OS\tftpboot\orangepi-5-plus.dtb orangepi@192.168.137.250:/home/orangepi/starry/starryos/orangepi-5-plus.dtb
scp G:\OS\tftpboot\starryos.bin orangepi@192.168.137.250:/home/orangepi/starry/starryos/starryos.bin
```

5. app 下的测试结果目录

```bash
cd /home/orangepi/starry/app
mkdir result test-images
```

## 原生 Linux

```Shell
picocom -b 1500000 /dev/ttyUSB0
```

### 1 Starry 构建启动

1. 本地构建：

```bash
# pc
cd ~/contest/project3136859-381631/tgoskits
cargo xtask starry quick-start orangepi-5-plus build
cp target/aarch64-unknown-none-softfloat/release/starryos.bin /home/hhhhh/contest/tftpboot
cp os/StarryOS/configs/board/orangepi-5-plus.dtb /home/hhhhh/contest/tftpboot
```

2. 上传系统产物

电脑每次重启需要运行：

```powershell
sudo nmcli connection up starry-board-137 ifname enp0s31f6
```

板端 emmc linux (每次要上传东西前都跑一遍，ping通就ok**)：

```bash
sudo ip link set enP3p49s0 up
sudo ip addr flush dev enP3p49s0
sudo ip addr add 192.168.137.250/24 dev enP3p49s0
sudo ip route flush default
sudo ip route add default via 192.168.137.1 dev enP3p49s0
printf "nameserver 223.5.5.5\nnameserver 8.8.8.8\n" | sudo tee /etc/resolv.conf
ping -c 3 192.168.137.1
ping -c 3 8.8.8.8
```

本机上传：

```bash
scp /home/hhhhh/contest/tftpboot/orangepi-5-plus.dtb orangepi@192.168.137.250:/home/orangepi/starry/starryos/orangepi-5-plus.dtb

scp /home/hhhhh/contest/tftpboot/starryos.bin orangepi@192.168.137.250:/home/orangepi/starry/starryos/starryos.bin
```

板端 linux 安装：

```bash
sudo install -d -m 0755 /boot/starry
sudo install -m 0644 /home/orangepi/starry/starryos/starryos.bin \
  /boot/starry/starryos.bin
sudo install -m 0644 /home/orangepi/starry/starryos/orangepi-5-plus.dtb \
  /boot/starry/orangepi-5-plus.dtb
sync

sha256sum \
  /boot/starry/starryos.bin \
  /boot/starry/orangepi-5-plus.dtb
```

板子开电源马上 `ctrl+c` 进入 opi 后：

```bash
mmc dev 1
fatload mmc 1:1 0x00400000 /starry/starryos.bin
fatload mmc 1:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=d5623266-ac45-fe4d-977a-2e84426ad40a rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=800"
fdt set /chosen stdout-path "serial2:1500000n8"
fdt print /chosen bootargs
booti 0x00400000 - 0x48000000//fwl
//下面是解决aggresive以后的
mmc dev 1
fatload mmc 1:1 0x00400000 /starry/starryos.bin
fatload mmc 1:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=d5623266-ac45-fe4d-977a-2e84426ad40a rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=600"
fdt set /chosen stdout-path "serial2:1500000n8"
fdt print /chosen bootargs
booti 0x00400000 - 0x48000000/
//进入starry以后修改参数
cd /home/orangepi/starry/app
export LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib
unset TENNIS_PERCEPTION_PRIORITY
unset TENNIS_SCHED_PRIORITY
export TENNIS_PERF_MODE=aggressive
export TENNIS_NPU_CORES=auto
sed -i 's/^SEARCH_SPEED=.*/SEARCH_SPEED=28/; s/^SEARCH_PULSE_US=.*/SEARCH_PULSE_US=90000/' tennis.conf /
//启动下面这个命令抓球
./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

这里写死的是 **2026-08-03** 这次 Linux 重烧后的实际值 `ca1756ae-fb89-419b-86d9-f138892010b4`。后续如果再次重烧 Linux，不要继续沿用这个值，先在 Linux 中用 `blkid` 或 `lsblk -o ... PARTUUID` 查到新的 rootfs 分区 `PARTUUID`，再替换这条命令。

### 2 测试

#### 2.1 修改配置参数 (板端 linux)

关于参数配置如速度、角度等等可直接修改 `/project3136859-381631/aka-rk3588/tennis.conf` 配置文件 (本地修改上传覆盖或板端linux vim直接改都行)

```bash
# 本地 /project3136859-381631/aka-rk3588
scp -r tennis.conf orangepi@192.168.137.250:/home/orangepi/starry/app
```

#### 2.2 修改应用程序源码 (板端 linux)

`/project3136859-381631/aka-rk3588` 代码修改则可以直接重传整个目录然后在板子上重新编译

```bash
# 本地 /project3136859-381631
scp -r aka-rk3588 orangepi@192.168.137.250:/home/orangepi/starry/
```

```bash
# 板端 /home/orangepi/starry/aka-rk3588
# 编译并安装到 /home/orangepi/starry/app
./build_rk3588.sh DEBUG
```

日志级别参数：

| 参数      | 含义                                     |
| --------- | ---------------------------------------- |
| `DEBUG` | 输出详细帧处理和检测日志，适合定位问题   |
| `INFO`  | 输出常规启动和测试进度日志，适合普通验证 |
| `WARN`  | 只输出警告和错误，适合减少串口输出       |
| `ERROR` | 只输出错误，适合性能测试或长期运行       |

不传参数时默认使用 `INFO`。

#### 2.3 运行 (板端 linux 或 starry)

`/home/orangepi/starry/app` 下

全流程测试：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

单步测试：

`TS=$(date +%Y%m%d_%H%M%S)` 用于生成当前时间戳，后续 `${TS}` 会自动替换成实际时间，避免覆盖 `result/` 里的旧测试结果。

```Shell
# 单测摄像头，生成 result/capture_<timestamp>.jpg
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0 "result/capture_${TS}.jpg"
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/result/capture_YYYYMMDD_HHMMSS.jpg .

# 单测 YOLO，生成 result/yolo-capture_<timestamp>.jpg 和 result/yolo-result_<timestamp>.jpg
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-yolo tennis.rknn 0 "result/yolo-capture_${TS}.jpg" "result/yolo-result_${TS}.jpg"
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/result/yolo-result_YYYYMMDD_HHMMSS.jpg .

# 单测底盘前进 5 秒
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=120 m2=120

# 单测底盘后退 5 秒
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=-120 m2=-120

# 单测左转
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=-100 m2=100

# 单测右转
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=100 m2=-100

# 机械臂回原点
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 origin

# 机械臂抓取动作
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 pick
```

## win + wsl

### 1 Starry 构建启动

1. 本地 wsl 构建：

```bash
# wsl
cd /home/bobchasm/os/project3136859-381631/tgoskits
cargo xtask starry quick-start orangepi-5-plus build
cp target/aarch64-unknown-none-softfloat/release/starryos.bin /mnt/g/OS/tftpboot/
cp os/StarryOS/configs/board/orangepi-5-plus.dtb /mnt/g/OS/tftpboot/
```

2. 上传系统产物

win 如重启需重新配置 ip：

```powershell
netsh interface ipv4 set address name="以太网" static 192.168.137.1 255.255.255.0
```

板端 emmc linux (每次要上传东西前都跑一遍**)：

```bash
sudo ip link set enP3p49s0 up
sudo ip addr flush dev enP3p49s0
sudo ip addr add 192.168.137.250/24 dev enP3p49s0
sudo ip route flush default
sudo ip route add default via 192.168.137.1 dev enP3p49s0
printf "nameserver 223.5.5.5\nnameserver 8.8.8.8\n" | sudo tee /etc/resolv.conf
ping -c 3 192.168.137.1
ping -c 3 8.8.8.8
```

win 上传：

```bash
scp G:\OS\tftpboot\orangepi-5-plus.dtb orangepi@192.168.137.250:/home/orangepi/starry/starryos/orangepi-5-plus.dtb

scp G:\OS\tftpboot\starryos.bin orangepi@192.168.137.250:/home/orangepi/starry/starryos/starryos.bin
```

板端 linux 安装：

```bash
sudo install -d -m 0755 /boot/starry
sudo install -m 0644 /home/orangepi/starry/starryos/starryos.bin \
  /boot/starry/starryos.bin
sudo install -m 0644 /home/orangepi/starry/starryos/orangepi-5-plus.dtb \
  /boot/starry/orangepi-5-plus.dtb
sync

sha256sum \
  /boot/starry/starryos.bin \
  /boot/starry/orangepi-5-plus.dtb
```

板子开电源马上 `ctrl+c` 进入 opi 后：

```bash
mmc dev 1
fatload mmc 1:1 0x00400000 /starry/starryos.bin
fatload mmc 1:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=ca1756ae-fb89-419b-86d9-f138892010b4 rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=800"
fdt set /chosen stdout-path "serial2:1500000n8"
fdt print /chosen bootargs
booti 0x00400000 - 0x48000000
```

同样，这里写死的是 **2026-08-03** 这次 Linux 重烧后的实际值 `ca1756ae-fb89-419b-86d9-f138892010b4`。后续如果再次重烧 Linux，需要重新确认，不要长期假定它固定不变。

### 2 测试

#### 2.1 修改配置参数 (板端 linux)

关于参数配置如速度、角度等等可直接修改 `/project3136859-381631/aka-rk3588/tennis.conf` 配置文件 (本地修改上传覆盖或板端linux vim直接改都行)

```bash
# 本地 /project3136859-381631/aka-rk3588
scp -r tennis.conf orangepi@192.168.137.250:/home/orangepi/starry/app
```

#### 2.2 修改应用程序源码 (板端 linux)

`/project3136859-381631/aka-rk3588` 代码修改则可以直接重传整个目录然后在板子上重新编译

```bash
# 本地 /project3136859-381631
scp -r aka-rk3588 orangepi@192.168.137.250:/home/orangepi/starry/
```

```bash
# 板端 /home/orangepi/starry/aka-rk3588
# 编译并安装到 /home/orangepi/starry/app
./build_rk3588.sh DEBUG
```

日志级别参数：

| 参数      | 含义                                     |
| --------- | ---------------------------------------- |
| `DEBUG` | 输出详细帧处理和检测日志，适合定位问题   |
| `INFO`  | 输出常规启动和测试进度日志，适合普通验证 |
| `WARN`  | 只输出警告和错误，适合减少串口输出       |
| `ERROR` | 只输出错误，适合性能测试或长期运行       |

不传参数时默认使用 `INFO`。

#### 2.3 运行 (板端 linux 或 starry)

`/home/orangepi/starry/app` 下

全流程测试 (starry测试时不需要加 `sudo`)：

```bash
sudo env \
  LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  TENNIS_PERF_MODE=aggressive \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

单步测试：

`TS=$(date +%Y%m%d_%H%M%S)` 用于生成当前时间戳，后续 `${TS}` 会自动替换成实际时间，避免覆盖 `result/` 里的旧测试结果。

```bash
# 单测摄像头，生成 result/capture_<timestamp>.jpg
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0 "result/capture_${TS}.jpg"
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/result/capture_YYYYMMDD_HHMMSS.jpg .

# 单测 YOLO，生成 result/yolo-capture_<timestamp>.jpg 和 result/yolo-result_<timestamp>.jpg
TS=$(date +%Y%m%d_%H%M%S)
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-yolo tennis.rknn 0 "result/yolo-capture_${TS}.jpg" "result/yolo-result_${TS}.jpg"
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/result/yolo-result_YYYYMMDD_HHMMSS.jpg .

# 单测底盘前进 5 秒
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=120 m2=120

# 单测底盘后退 5 秒
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=-120 m2=-120

# 单测左转
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=-100 m2=100

# 单测右转
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-motor /dev/ttyS6 m1=100 m2=-100

# 机械臂回原点
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 origin

# 机械臂抓取动作
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-arm /dev/ttyS3 pick
```

## starry 与 linux 切换问题

1. 如下

```
[  5.214584 0 axplat_dyn::drivers::blk::rockchip_sd:58] rockchip-sd at 0xfe2c0000 init attempt 2 failed: command 8 failed with status 0x104, response [0, 0, 0, 0]
[  5.248624 0 axplat_dyn::drivers::blk::rockchip_sd:58] rockchip-sd at 0xfe2c0000 init attempt 3 failed: command 8 failed with status 0x104, response [0, 0, 0, 0]
[  5.269966 0 axplat_dyn::drivers::blk::rockchip_sd:72] rockchip-sd at 0xfe2c0000 is not usable by simple-sdmmc: command 8 failed with status 0x104, response [0, 0, 0, 0]
[  5.326490 0 rsext4::ext4::mount:417] Mount failed: EUCLEAN: Structure needs cleaning
panicked at os/arceos/modules/axfs-ng/src/lib.rs:119:9:
failed to initialize filesystem on disk0 partition 2 (<unnamed>, fs=ext4, lba 2158592..60456960): AxErrorKind::Io
<backtrace disabled>
```

```bash
# 板端 linux
sudo touch /forcefsck
sudo reboot
```
