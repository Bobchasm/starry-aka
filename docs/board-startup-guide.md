# Orange Pi 5 Plus 与开发电脑启动操作手册

本文整理开发电脑、Orange Pi 5 Plus 板端 Linux、U-Boot 和 StarryOS 的启动顺序，并说明仓库中两个网络脚本具体完成的工作。

## 1. 使用范围

本文默认环境为：

- 开发电脑运行原生 Linux，并使用 NetworkManager 管理网络；
- 开发电脑通过 Wi-Fi 或其他网口连接外网；
- 开发电脑通过一根网线直连 Orange Pi 5 Plus；
- StarryOS 内核和设备树由开发电脑上的 TFTP 服务提供。

固定地址如下：

| 设备/环境      | 地址                 | 用途                           |
| -------------- | -------------------- | ------------------------------ |
| 开发电脑有线口 | `192.168.1.100/24` | SSH、SCP、TFTP、为板子共享外网 |
| 板端 Linux     | `192.168.1.101/24` | SSH、SCP 和板端联网            |
| U-Boot         | `192.168.1.101/24` | 从开发电脑下载 StarryOS 镜像   |
| TFTP 服务器    | `192.168.1.100`    | 提供`uImage` 和设备树文件    |

板端 Linux 与 U-Boot 使用相同地址没有冲突，因为二者不会同时运行。

> 注意：PC 端脚本面向原生 Linux。若实际使用 WSL，WSL 不能直接持久接管 Windows 物理有线网卡，需要另外编写 PowerShell/Windows 网络配置。

## 2. 脚本位置

仓库中提供以下脚本：

```text
scripts/board-net-host.sh    # 在开发电脑 Linux 上执行
scripts/board-net-device.sh  # 在 Orange Pi 板端 Linux 上执行
```

查看脚本帮助：

```bash
./scripts/board-net-host.sh --help
./scripts/board-net-device.sh --help
```

## 3. 第一次使用时的配置

以下操作只需要完成一次。配置成功后，NetworkManager 会在以后开机时自动恢复 IP。

### 3.1 连接设备

1. 开发电脑连接可访问外网的 Wi-Fi。
2. 使用网线连接开发电脑和 Orange Pi 5 Plus。
3. 启动开发电脑。
4. 暂时让板子进入 Linux；第一次配置板端网络时不要进入 StarryOS。

### 3.2 确认开发电脑的有线网卡名

在开发电脑执行：

```bash
ip -br link
```

常见有线网卡名为 `enp4s0`、`eno1` 或 `enx...`。不要选择 `lo`、无线网卡、`docker0` 或 `veth...`。

如果电脑只有一个物理有线网卡，脚本会自动识别；存在多个有线网卡时，需要通过 `HOST_IFACE` 指定连接板子的网卡。

### 3.3 在开发电脑安装持久网络配置

进入仓库根目录：

```bash
cd /path/to/project3136859-381631
chmod +x scripts/board-net-host.sh scripts/board-net-device.sh
```

只有一个有线网卡时：

```bash
./scripts/board-net-host.sh install
```

存在多个有线网卡时：

```bash
HOST_IFACE=enp4s0 ./scripts/board-net-host.sh install
```

该命令会创建名为 `competition-board` 的 NetworkManager 连接，配置 `192.168.1.100/24`，设置开机自动连接，并默认启用 NetworkManager 的网络共享模式。

### 3.4 第一次配置板端 Linux

先查看板端网卡名：

```bash
ip -br link
```

如果板子当前还没有 `192.168.1.101`，可以通过串口临时执行：

```bash
sudo ip link set enP3p49s0 up
sudo ip addr add 192.168.1.101/24 dev enP3p49s0
```

其中 `enP3p49s0` 必须替换为实际板端有线网卡名。

回到开发电脑，将板端脚本复制过去：

```bash
scp scripts/board-net-device.sh orangepi@192.168.1.101:/home/orangepi/
```

登录板子并安装持久配置：

```bash
ssh orangepi@192.168.1.101
chmod +x board-net-device.sh
./board-net-device.sh install
```

如果板子存在多个物理有线网卡，明确指定网卡：

```bash
BOARD_IFACE=enP3p49s0 ./board-net-device.sh install
```

安装完成后检查：

```bash
./board-net-device.sh status
ping -c 3 192.168.1.100
```

### 3.5 第一次保存 U-Boot 启动命令

板子上电后，在出现 `Hit any key to stop autoboot` 时按键进入 U-Boot，然后执行：

```bash
pci enum
setenv ethact eth1
setenv ipaddr 192.168.1.101
setenv serverip 192.168.1.100
setenv netmask 255.255.255.0
setenv starry_boot 'pci enum; setenv ethact eth1; tftp 0x40000000 uImage; tftp 0x48000000 orangepi-5-plus.dtb; bootm 0x40000000 - 0x48000000'
saveenv
```

`saveenv` 成功后，上述配置会保存在 U-Boot 环境中。以后不再需要逐条输入，只需执行：

```bash
run starry_boot
```

建议先保留 `run starry_boot` 这一步，不要立即覆盖原有 `bootcmd`，这样仍可选择进入板端 Linux。只有确定板子每次都默认进入 StarryOS 时，才执行：

```bash
setenv bootcmd 'run starry_boot'
saveenv
```

修改 `bootcmd` 前应先记录原值：

```bash
printenv bootcmd
```

## 4. 以后每次开机的标准顺序

### 4.1 开发电脑启动

1. 连接板子网线。
2. 启动开发电脑并确认 Wi-Fi 已连接。
3. 进入仓库根目录。
4. 执行 PC 端一键启动命令。

```bash
cd /path/to/project3136859-381631
./scripts/board-net-host.sh start
```

该命令会：

1. 激活 `competition-board` 网络连接；
2. 恢复开发电脑有线口的 `192.168.1.100/24`；
3. 如果已经存在名为 `tftp` 的 Docker 容器，则启动该容器；
4. 显示网卡地址和 NetworkManager 状态；
5. 显示 TFTP 容器状态；
6. Ping `192.168.1.101`，检查板子是否可达。

如果脚本提示检测到多个有线网卡，执行：

```bash
HOST_IFACE=enp4s0 ./scripts/board-net-host.sh start
```

### 4.2 选择进入板端 Linux

1. 正常给板子上电，不中断默认 Linux 启动。
2. 等待板端 Linux 启动完成。
3. 在开发电脑执行：

```bash
./scripts/board-net-host.sh ssh
```

也可以直接执行：

```bash
ssh orangepi@192.168.1.101
```

板端的 `competition-board` 连接会自动激活，一般不再需要执行任何 IP 配置命令。异常时可在板端执行：

```bash
./board-net-device.sh start
./board-net-device.sh status
```

### 4.3 选择进入 StarryOS

先确保 PC 端网络和 TFTP 已经启动：

```bash
./scripts/board-net-host.sh start
```

然后：

1. 给板子上电。
2. 出现 `Hit any key to stop autoboot` 时按键进入 U-Boot。
3. 可先检查 PC 是否可达。
4. 执行保存好的 StarryOS 启动命令。

```bash
ping 192.168.1.100
run starry_boot
```

如果 `ping` 不通，不要继续 TFTP，先检查网线、PC 脚本输出、网卡选择和防火墙。

## 5. 更新 StarryOS 镜像时的命令

只有代码或内核发生变化时才需要重新构建；普通开机不需要重复构建。

在开发电脑执行：

```bash
cd /path/to/project3136859-381631/tgoskits
cargo xtask starry quick-start orangepi-5-plus build

mkimage -A arm64 -O linux -T kernel -C none \
  -a 0x40000000 -e 0x40000000 \
  -n "StarryOS" \
  -d target/aarch64-unknown-none-softfloat/release/starryos.bin \
  ~/tftpboot/uImage

cp os/StarryOS/configs/board/orangepi-5-plus.dtb ~/tftpboot/
```

确认 TFTP 目录：

```bash
ls -lh ~/tftpboot/uImage ~/tftpboot/orangepi-5-plus.dtb
```

然后执行：

```bash
cd ..
./scripts/board-net-host.sh start
```

板子进入 U-Boot 后执行：

```bash
run starry_boot
```

## 6. 两个脚本具体完成的内容

### 6.1 `board-net-host.sh`

该脚本只在开发电脑执行。

| 子命令      | 完成的工作                                                                                                                        |
| ----------- | --------------------------------------------------------------------------------------------------------------------------------- |
| `install` | 自动识别或接收指定的有线网卡；创建/更新`competition-board`；设置 `192.168.1.100/24`；设置自动连接；启用共享网络；立即激活连接 |
| `start`   | 激活已经保存的连接；启动已有的`tftp` Docker 容器；显示网络、TFTP 和板子连通状态                                                 |
| `status`  | 显示 PC 网卡地址、NetworkManager 状态、TFTP 容器状态并 Ping 板子                                                                  |
| `ssh`     | 激活 PC 网络连接，然后 SSH 到`orangepi@192.168.1.101`                                                                           |

可覆盖的主要参数：

```bash
HOST_IFACE=enp4s0
HOST_CIDR=192.168.1.100/24
BOARD_IP=192.168.1.101
BOARD_USER=orangepi
SHARE_INTERNET=yes
TFTP_CONTAINER=tftp
```

示例：

```bash
HOST_IFACE=enp4s0 TFTP_CONTAINER=tftp ./scripts/board-net-host.sh start
```

### 6.2 `board-net-device.sh`

该脚本只在 Orange Pi 板端 Linux 执行。

| 子命令      | 完成的工作                                                                                                                                                    |
| ----------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `install` | 自动识别或接收指定的板端有线网卡；创建/更新`competition-board`；设置 `192.168.1.101/24`；设置网关 `192.168.1.100`；设置 DNS；设置自动连接；立即激活连接 |
| `start`   | 手动重新激活已经保存的板端连接并显示状态                                                                                                                      |
| `status`  | 显示板端 IP、路由，并 Ping PC 的`192.168.1.100`                                                                                                             |

可覆盖的主要参数：

```bash
BOARD_IFACE=enP3p49s0
BOARD_CIDR=192.168.1.101/24
HOST_IP=192.168.1.100
DNS_SERVERS=223.5.5.5,1.1.1.1
```

## 7. 脚本没有完成的工作

为了避免误操作或覆盖板子原有启动配置，脚本不会自动完成以下事项：

- 不会替用户判断多个物理有线网卡中的哪一个连接板子；
- 不会自动安装 NetworkManager、Docker、TFTP 镜像或编译工具；
- 不会自动创建不存在的 TFTP Docker 容器；
- 不会自动编译 StarryOS 或生成 `uImage`；
- 不会通过串口自动操作 U-Boot；
- 不会自动覆盖 U-Boot 原来的 `bootcmd`；
- 不会自动修改 Windows 或 WSL 外部的物理网卡配置。

## 8. 常见问题

### 8.1 提示存在多个有线网卡

PC 端：

```bash
HOST_IFACE=enp4s0 ./scripts/board-net-host.sh start
```

板端：

```bash
BOARD_IFACE=enP3p49s0 ./board-net-device.sh start
```

### 8.2 提示没有 `nmcli`

```bash
sudo apt update
sudo apt install -y network-manager
```

### 8.3 TFTP 容器不存在

脚本只会启动已经创建的容器。首次创建方式：

```bash
mkdir -p ~/tftpboot
chmod 777 ~/tftpboot

sudo docker run -d --name tftp --restart unless-stopped \
  -p 69:69/udp \
  -v ~/tftpboot:/tftpboot \
  3x3cut0r/tftpd-hpa:latest
```

### 8.4 PC 能看到 IP，但 Ping 不通板子

按顺序检查：

```bash
./scripts/board-net-host.sh status
ip -br link
ip -br addr
```

然后确认：

1. 板子已经上电并完成启动；
2. 网线和接口指示灯正常；
3. `HOST_IFACE` 选择的是连接板子的网口；
4. 板端 Linux 使用 `192.168.1.101/24`；
5. U-Boot 中 `ethact` 对应实际可用网卡；
6. PC 防火墙没有拦截 ICMP 或 UDP 69 端口。

## 9. 最简命令清单

首次配置：

```bash
# PC
HOST_IFACE=enp4s0 ./scripts/board-net-host.sh install

# 板端 Linux
BOARD_IFACE=enP3p49s0 ./board-net-device.sh install
```

以后启动板端 Linux：

```bash
# PC
./scripts/board-net-host.sh start
./scripts/board-net-host.sh ssh
```

以后启动 StarryOS：

```bash
# PC
./scripts/board-net-host.sh start

# U-Boot
ping 192.168.1.100
run starry_boot
```
