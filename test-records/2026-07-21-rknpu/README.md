# RKNPU IRQ 睡眠/唤醒板测记录

测试日期：2026-07-21

## 截图清单

- `01-usb-serial-detected.png`：`lsusb`、串口设备节点和权限。
- `02-uboot-banner.png`：上电后的 U-Boot 版本与 Orange Pi 板型信息。
- `03-uboot-prompt.png`：`Hit any key to stop autoboot` 和 `=>` 提示符。
- `04-board-linux-env.png`：板端 Linux 的 `uname -a`、`ip -br addr`。
- `05-host-network-tftp.png`：PC 的 `board-net-host.sh start` 完整结果。
- `06-board-assets.png`：`/usr/bin/tennis`、模型、测试脚本和运行库检查。
- `07-uboot-tftp.png`：U-Boot `ping` 以及两个 TFTP 下载成功信息。
- `08-starryos-started.png`：StarryOS 架构、rootfs 和 shell 提示符。
- `09-rknpu-stats-before.png`：测试前 `/proc/rknpu_stats`。
- `10-rknpu-app-stats.png`：`RKNPU_APP_STATS` 用户态推理结果。
- `11-rknpu-verify-pass.png`：计数增量和最终 `PASS`。

## 文本日志

- `serial-full.log`：从上电、U-Boot、StarryOS 启动到测试结束的完整串口日志。
- `host-network.log`：PC 网络与 TFTP 状态。
- `runtime-test.log`：无摄像头 NPU 测试完整输出。

截图应保留终端提示符、所执行命令和完整结果，不要只截取单独一行 `PASS`。
