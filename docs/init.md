```yaml
**队伍仓库**

[https://gitlab.eduxiji.net/T202610056999988/project3136859-381631](https://gitlab.eduxiji.net/T202610056999988/project3136859-381631)

**github备份**

基线仓库

[https://github.com/Bobchasm/tgoskits.git](https://github.com/Bobchasm/tgoskits.git)机器人程序

[https://github.com/Bobchasm/aka-rk3588.git](https://github.com/Bobchasm/aka-rk3588.git)
```

# 1 PC 必要工具

1.Rust 环境

```bash
# 安装C编译器/链接器
sudo apt install -y build-essential
# 安装Rust
curl --proto '=https' --tlsv1.2 https://sh.rustup.rs -sSf | sh
source ~/.cargo/env
```

2.必要工具

安装 `rkdeveloptool`

```bash
# --------- 方式1 ------------
sudo apt install rkdeveloptool
```

# 2 板端 Linux 调试环境准备

镜像下载 (Orange Pi 5 Plus Ubuntu 22.04 (Jammy) Gnome Desktop)

[http://www.orangepi.cn/html/hardWare/computerAndMicrocontrollers/service-and-support/Orange-Pi-5-plus.html](http://www.orangepi.cn/html/hardWare/computerAndMicrocontrollers/service-and-support/Orange-Pi-5-plus.html)

## 2.1 本机

---

系统默认用户名/密码：orangepi/orangepi

---

### 2.1.1 环境准备

**一些USB工具：(原生linux跳过)**

```bash
# wsl
sudo apt install -y usbutils

# win powershell admin
# WSL2 访问 USB 工具
winget install --interactive --exact dorssel.usbipd-win
# 重启电脑
usbipd --version
# 查看设备
usbipd list
```

<!-- 这是一张图片，ocr 内容为：(BASE) PS C:\USERS\26302> USBIPD LIST CONNECTED: STATE DEVICE BUSID VID:PID USB-SERIAL CH340 (COM4) 1A86:7523 1-1 NOT SHARED 2207:350B 1-2 ROCKUSB DEVICE NOT SHARED USB2. HD UVC WEBCAM 1-7 2B7E:B685 NOT SHARED 英特尔(R) 无线  BLUETOOTH(R) 8087:0029 1-10 NOT SHARED PERSISTED: GUID DEVICE (BASE) PS C:\USERS\26302> USBIPD BIND --BUSID 1-2 (BASE) PS C:\USERS\26302> USBIPD ATTACH --WSL --BASE --BUSID 1-2 USBIPD:INFO:LOADING VHCI_HCD MODULE. USBIPD:INFO: DETECTED NETWORKING MODE 'NAT' USBIPD: INFO: USING IP ADDRESS 172.26.0.1 TO REACH THE HOST. (BASE) PS C:\USERS\26302> -->

![](https://cdn.nlark.com/yuque/0/2026/png/44997561/1777089659259-8380e01c-50db-4797-8746-f1d743a3d675.png)

**网络工具**

```bash
# wsl：wifi连接板子上的linux
sudo snap install network-manager
sudo apt  install network-manager
```

### 2.1.2 烧录板子Linux

**方式一：MASKROM**

1. 开发板断电
  
2. 按住 MASKROM 键
  
3. 上电
  
4. 等待 2 秒
  
5. 松开 MASKROM 键
  

```bash
# win powershell admin
usbipd list
# 为设备绑定：让 Windows “共享”此设备以供 WSL 使用
usbipd bind --busid 1-1 # 这个可以不用每次
# 设备的 STATE 应该变成 Shared
# 将设备附加到 WSL
usbipd attach --busid 1-1 --wsl Ubuntu-24.04 --auto-attach
```

```bash
# ubuntu
# 查看wsl是否找到设备
sudo rkdeveloptool ld
lsusb | grep -i rockchip # 这个也行

cd /tgoskits
sudo rkdeveloptool db docs/rk3588/MiniLoaderAll.bin
sudo rkdeveloptool cs 1
```

**方式二 SD卡 (win+wsl)**

同以前

用<font style="color:rgb(15, 17, 21);">MobaXterm直接连</font>串口

## 2.2 板子环境

### 2.2.1 网络

#### 推荐：一次配置，开机自动生效

完整的首次配置、日常开机顺序、脚本功能和故障排查见 [`board-startup-guide.md`](board-startup-guide.md)。

仓库根目录提供了两个脚本。它们通过 NetworkManager 保存持久连接配置，避免每次重启后重复执行 `ip addr flush/add`。默认网络固定为：

- PC 有线口：`192.168.1.100/24`
- 板端 Linux：`192.168.1.101/24`
- 板端网关：`192.168.1.100`（PC 通过 NetworkManager `shared` 模式共享外网）

第一次在 PC Linux 上执行：

```bash
cd /path/to/project3136859-381631
chmod +x scripts/board-net-*.sh

# 只有一个有线网卡时会自动识别
./scripts/board-net-host.sh install

# 有多个有线网卡时明确指定连接板子的网口
HOST_IFACE=enp4s0 ./scripts/board-net-host.sh install
```

第一次在板端 Linux 本地或串口终端执行（若板子当前已经能 SSH，也可以先传过去）：

```bash
# PC 端（可选）
scp scripts/board-net-device.sh orangepi@192.168.1.101:/home/orangepi/

# 板端
chmod +x board-net-device.sh
./board-net-device.sh install

# 板端存在多个有线网卡时：
BOARD_IFACE=enP3p49s0 ./board-net-device.sh install
```

两边的连接配置都会设置为 `autoconnect`，正常情况下以后开机无需再输入配置 IP 的命令。PC 端日常需要启动/检查 TFTP 时，只需：

```bash
./scripts/board-net-host.sh start
```

其他常用命令：

```bash
./scripts/board-net-host.sh status  # 查看 PC 网卡、TFTP 和板子连通性
./scripts/board-net-host.sh ssh     # 自动拉起网络后 SSH 到板子
```

脚本不会猜测多个有线网卡中的哪一个连接板子；检测到歧义时会列出网卡名，按提示设置 `HOST_IFACE` 或 `BOARD_IFACE` 即可。若之前已经按下文的临时方式配置过 IP，不需要手工清理，NetworkManager 激活新连接时会接管配置。

#### U-Boot 参数也只配置一次

进入 U-Boot 后执行一次以下命令，将 TFTP 启动流程保存为 `starry_boot`：

```bash
pci enum
setenv ethact eth1
setenv ipaddr 192.168.1.101
setenv serverip 192.168.1.100
setenv netmask 255.255.255.0
setenv starry_boot 'pci enum; setenv ethact eth1; tftp 0x40000000 uImage; tftp 0x48000000 orangepi-5-plus.dtb; bootm 0x40000000 - 0x48000000'
saveenv
```

以后进入 U-Boot 后只需要：

```bash
run starry_boot
```

先保留这一条手动选择，避免覆盖板子原有的 Linux 默认启动项。确认每次都要直接进入 StarryOS 后，才可执行 `setenv bootcmd 'run starry_boot'; saveenv` 实现完全自动启动；恢复原系统前需要还原原来的 `bootcmd`。

#### 临时配置（仅用于排障）

**Windows 操作**

win上操作：

1.打开 控制面板 -> 网络和 Internet -> 网络连接

2.右键 WLAN 3 -> 属性

3.进入 共享 标签页

4.勾选：

允许其他网络用户通过此计算机的 Internet 连接来连接

“家庭网络连接”选择你连板子的那个网口：以太网

5.确定

板子上：

```bash
ip -br addr

# 板子配置静态ip
sudo ip addr flush dev enP4p65s0  # 替换成上一个命令出现的网口名
sudo dhclient enP4p65s0
ip -br addr
ip route
cat /etc/resolv.conf

# 电脑ping板子
ping 192.168.137.250

# 板子测试ping外网
ping -c 3 repo.huaweicloud.com
```

**Linux操作 (本机)**

```bash
ip -br link

sudo ip link set enp4s0 up   # 替换成网口名
sudo ip addr flush dev enp4s0
sudo ip addr add 192.168.1.100/24 dev enp4s0
```

### 2.2.2 程序代码拉取 (板子上linux)

安装依赖工具

```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config git
sudo apt install -y libusb-1.0-0-dev libuvc-dev libturbojpeg-dev libsndfile1-dev
```

```bash
mkdir -p ~/tgoskits-apps
cd ~/tgoskits-apps

git clone https://github.com/Bobchasm/aka-rk3588.git
git clone https://github.com/airockchip/rknn_model_zoo.git yolov8
```

程序编译!!!

```bash
cd ~/tgoskits-apps/aka-rk3588
./build_rk3588.sh
# 产物 ~/tgoskits-apps/aka-rk3588/build/tennis
```

## 2.3 StarryOS启动

### 2.3.1 本机TFTP搭建

**linux/wsl方式 (docker)**

wsl需要 Docker Desktop 集成 wsl

```bash
docker version
```

```bash
mkdir -p ~/tftpboot
chmod -R 777 ~/tftpboot

sudo docker rm -f tftp 2>/dev/null || true

sudo docker run -d --name tftp --restart unless-stopped \
  -p 69:69/udp \
  -v ~/tftpboot:/tftpboot \
  3x3cut0r/tftpd-hpa:latest
```

**win方式**

下载 [https://tftpd64.apponic.com/download/](https://tftpd64.apponic.com/download/)

```bash
# wsl
mkdir -p /mnt/g/OS/tftpboot  # win本地目录
cp ~/tftpboot/uImage /mnt/g/os/tftpboot/
cp ~/tftpboot/orangepi-5-plus.dtb /mnt/g/os/tftpboot/
```

<!-- 这是一张图片，ocr 内容为：TFTPD64 BY PH. JOUNIN G:AOSTFTPBOOD CURRENT DIRECTORY BROWSE SERVER INTERFACES SHOW DIR 10.153.43.62 INODE VPN TFTP CLIENT DHCP SERVER SYSLOG SERVER TFTP SERVER LOG VIEWER PORT HOST LOCAL FILE REMOTE FILE BLOCK SIZE DEFAULT PUT GET BREAK SETTINGS ABOUT HELP -->

![](https://cdn.nlark.com/yuque/0/2026/png/44997561/1779505286717-5911e226-13ef-45dd-bed4-76365bc868b1.png)

### 2.3.2 StarryOS板子上启动

本机生成uImage

```bash
cd /tgoskits

cargo xtask starry quick-start orangepi-5-plus build

mkimage -A arm64 -O linux -T kernel -C none \
  -a 0x40000000 -e 0x40000000 \
  -n "StarryOS" \
  -d target/aarch64-unknown-none-softfloat/release/starryos.bin \
  ~/tftpboot/uImage

cp target/aarch64-unknown-none-softfloat/release/starryos.bin ~/tftpboot/
cp os/StarryOS/configs/board/orangepi-5-plus.dtb ~/tftpboot/
```

打开电源，当板子上出现 `Hit any key to stop autoboot` 时按任意键进入uboot (出现`=>`提示符)

然后设置：(关本机代理，在板子上输)

```bash
pci enum
net list

# SD卡用这个
setenv bootargs root=/dev/mmcblk1p2 rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000
# emmc用这个
setenv bootargs root=/dev/mmcblk0p2 rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000

setenv ethact eth1
setenv ipaddr 192.168.1.101
setenv serverip 192.168.1.100
setenv netmask 255.255.255.0

ping 192.168.1.100

# ping通后
tftp 0x40000000 uImage
tftp 0x48000000 orangepi-5-plus.dtb
bootm 0x40000000 - 0x48000000
```

然后进入StarryOS

```bash
cd ~/tgoskits-apps
```

# 3 开发构建流程

1.本机tftp服务启动 (linux上的docker服务/win上的tftpd64)

我的win镜像放在本机的 `G:\OS\tftpboot`

2.linux/wsl 编译/构建

构建 Orange Pi 5 Plus 目标

```markdown
cd /tgoskits
cargo xtask starry quick-start orangepi-5-plus build
```

生成 U-Boot 可识别的 uImage

```bash
# win wsl
mkimage \
  -A arm64 \
  -O linux \
  -T kernel \
  -C none \
  -a 0x40000000 \
  -e 0x40000000 \
  -n "StarryOS" \
  -d target/aarch64-unknown-none-softfloat/release/starryos.bin \
  /mnt/g/OS/tftpboot/uImage

  # linux
  mkimage \
  -A arm64 \
  -O linux \
  -T kernel \
  -C none \
  -a 0x40000000 \
  -e 0x40000000 \
  -n "StarryOS" \
  -d target/aarch64-unknown-none-softfloat/release/starryos.bin \
  ~/tftpboot/uImage
```

```markdown
// 复制进tftp挂载的目录下
cp ~/tftpboot/uImage /mnt/g/os/tftpboot/
cp ~/tftpboot/orangepi-5-plus.dtb /mnt/g/os/tftpboot/
```

3.把构建产物通过tftp弄到板子（接网线）

打开电源，当板子上出现 `Hit any key to stop autoboot` 时按任意键进入uboot (反正摁下电源键马上回车)

如果已经按 2.2.1 节执行过一次 `saveenv`，直接运行保存的启动命令：

```bash
run starry_boot
```

尚未保存时，临时配置统一使用 PC 有线口和板子的固定地址：

```bash
setenv ethact eth1
setenv ipaddr 192.168.1.101
setenv serverip 192.168.1.100
setenv netmask 255.255.255.0
ping 192.168.1.100
```

加载内核，等待，最后会出现bash，可以输入命令进入StarryOS

```markdown
tftp 0x40000000 uImage
tftp 0x48000000 orangepi-5-plus.dtb
bootm 0x40000000 - 0x48000000
```

4.板子linux程序部署到StarryOS
