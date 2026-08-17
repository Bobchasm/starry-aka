# 自恢复重启启动说明

目标：

- Starry 启动后自动后台拉起一次 `tennis`
- `tennis` 在运行中累计故障达到阈值后执行 `reboot -f`
- 板子重启后默认再次进入 Starry，并再次自动拉起 `tennis`

## 1. 更新 Starry 镜像

本地构建：

```bash
cd ~/contest/project3136859-381631/tgoskits
cargo xtask starry build --config os/StarryOS/configs/board/orangepi-5-plus.toml
cp target/aarch64-unknown-none-softfloat/release/starryos.bin /home/hhhhh/contest/tftpboot
cp os/StarryOS/configs/board/orangepi-5-plus.dtb /home/hhhhh/contest/tftpboot
```

上传到板端 Linux：

```bash
scp /home/hhhhh/contest/tftpboot/orangepi-5-plus.dtb orangepi@192.168.137.250:/home/orangepi/starry/starryos/orangepi-5-plus.dtb
scp /home/hhhhh/contest/tftpboot/starryos.bin orangepi@192.168.137.250:/home/orangepi/starry/starryos/starryos.bin
```

安装到实际启动位置：

```bash
sudo install -d -m 0755 /boot/starry
sudo install -m 0644 /home/orangepi/starry/starryos/starryos.bin /boot/starry/starryos.bin
sudo install -m 0644 /home/orangepi/starry/starryos/orangepi-5-plus.dtb /boot/starry/orangepi-5-plus.dtb
sync
sha256sum /home/orangepi/starry/starryos/starryos.bin /boot/starry/starryos.bin
```

## 2. Starry 设为默认启动

先备份 Linux 当前启动脚本：

```bash
sudo cp /boot/boot.cmd /boot/boot.cmd.bak
sudo cp /boot/boot.scr /boot/boot.scr.bak
```

将 `/boot/boot.cmd` 改为 Starry 默认启动。当前 rootfs `PARTUUID` 使用：

```text
ce3f4950-21a7-594c-8461-d0062737d089
```

写入：

```bash
sudo tee /boot/boot.cmd >/dev/null <<'EOF'
mmc dev 0
fatload mmc 0:1 0x00400000 /starry/starryos.bin
fatload mmc 0:1 0x48000000 /starry/orangepi-5-plus.dtb
fdt addr 0x48000000
fdt resize 0x10000
fdt rm /chosen bootargs
fdt set /chosen bootargs "root=PARTUUID=ce3f4950-21a7-594c-8461-d0062737d089 rootwait rootfstype=ext4 earlycon=uart8250,mmio32,0xfeb50000 console=ttyS2,1500000 rknpu.clock_profile=full rknpu.freq_mhz=600"
fdt set /chosen stdout-path "serial2:1500000n8"
booti 0x00400000 - 0x48000000
EOF
```

重新生成 `boot.scr`：

```bash
sudo apt install -y u-boot-tools
sudo mkimage -A arm64 -O linux -T script -C none -a 0 -e 0 -n "Boot script" -d /boot/boot.cmd /boot/boot.scr
sync
```

重启后，板子默认进入 Starry。

## 3. 恢复默认 Linux 启动

```bash
sudo cp /boot/boot.cmd.bak /boot/boot.cmd
sudo cp /boot/boot.scr.bak /boot/boot.scr
sync
sudo reboot
```

## 4. 临时进入 Linux

如果当前默认启动已经切到 Starry，但你这一次想先进 Linux，不需要重烧，也不需要改回默认启动。

上电后在 U-Boot 倒计时阶段按任意键打断自动启动，在 `opi#` 下执行：

```bash
fatload mmc 0:1 0x00500000 boot.scr.bak
source 0x00500000
```

这一次会按原来的 Linux 启动链进入系统；下次重新上电时，若 `/boot/boot.cmd` 仍是 Starry 版本，则默认项依然是 Starry。

## 5. 当前自动重启链路

当前 Starry 镜像内置以下行为：

- 启动后自动后台拉起一次：

```bash
cd /home/orangepi/starry/app
env LD_LIBRARY_PATH="$PWD/runtime_lib" \
  TENNIS_PERF_MODE=aggressive \
  TENNIS_NPU_CORES=auto \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

- 自动启动日志：

```bash
/tmp/tennis-autostart.log
```

- 若程序累计故障达到阈值，会写入：

```bash
/tmp/tennis-autoreboot.reason
```

随后执行：

```bash
/sbin/reboot -f
```


