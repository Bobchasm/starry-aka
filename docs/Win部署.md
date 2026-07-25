# Windows 直连板子 Linux 网络与部署

固定配置：

```text
Windows 以太网：192.168.137.1
板子网口：enP3p49s0
板子 IP：192.168.137.250
```

## 1. Windows 开共享

管理员 PowerShell：

```powershell
ncpa.cpl
```

操作：

```text
WLAN 3 -> 属性 -> 共享
勾选“允许其他网络用户通过此计算机的 Internet 连接来连接”
家庭网络连接选择“以太网”
确定
```

确认：

```powershell
ipconfig
```

`以太网` 应该是：

```text
192.168.137.1
```

如果不是：

```powershell
netsh interface ipv4 set address name="以太网" static 192.168.137.1 255.255.255.0
```

## 2. 板子配 IP

板子串口：

```bash
sudo ip link set enP3p49s0 up
sudo ip addr flush dev enP3p49s0
sudo ip addr add 192.168.137.250/24 dev enP3p49s0
sudo ip route flush default
sudo ip route add default via 192.168.137.1 dev enP3p49s0
printf "nameserver 223.5.5.5\nnameserver 8.8.8.8\n" | sudo tee /etc/resolv.conf
```

## 3. 检查网络

板子：

```bash
ip -br addr
ip route
ping -c 3 192.168.137.1
ping -c 3 8.8.8.8
ping -c 3 repo.huaweicloud.com
```

Windows：

```powershell
ping 192.168.137.250
```

## 4. 用户态程序

PC/WSL：

```bash
cd /project3136859-381631
scp -r aka-rk3588 orangepi@192.168.137.250:/home/orangepi/starry/
```

板端编译：

```bash
sed -i 's#set(LIBRGA              "")#set(LIBRGA              ${YOLOV8_ROOT}/3rdparty/librga/Linux/aarch64/librga.so)#' CMakeLists.txt
rm -rf build
YOLOV8_ROOT=../yolov8 ./build_rk3588.sh -b Debug -l DEBUG

cp build/tennis /home/orangepi/starry/app/tennis
```

## 5. 运行测试

机械臂：

```bash
cd /root/starry-app
sudo LD_LIBRARY_PATH=/root/starry-app/runtime_lib ./tennis test-arm /dev/ttyS3 origin
sudo LD_LIBRARY_PATH=/root/starry-app/runtime_lib ./tennis test-arm /dev/ttyS3 pick
```

完整程序：

```bash
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

## 6. 只更新新版 tennis

PC/WSL：

```bash
scp aka-rk3588/build/tennis orangepi@192.168.137.250:/home/orangepi/app/tennis
```

板子：

```bash
sudo chmod +x /home/orangepi/app/tennis
sync
```

## 7. 启用板子 Linux UART3/UART6

如果 `/dev/ttyS3`、`/dev/ttyS6` 不存在：

```bash
cd /boot
sudo cp orangepiEnv.txt orangepiEnv.txt.bak
sudo awk '
BEGIN { done=0 }
/^overlays=/ {
  print "overlays=uart3-m1 uart6-m1"
  done=1
  next
}
{ print }
END {
  if (!done) print "overlays=uart3-m1 uart6-m1"
}
' /boot/orangepiEnv.txt | sudo tee /boot/orangepiEnv.txt.new >/dev/null
sudo mv /boot/orangepiEnv.txt.new /boot/orangepiEnv.txt
sync
sudo reboot
```

重启后检查：

```bash
ls -lah /dev/ttyS3 /dev/ttyS6
```

## 8. robot-controller 测机械臂

进入参考仓库：

```bash
cd /home/orangepi/starry/robot-controller
```

确认用 rk3588 配置：

```bash
sed -i 's/load_config(robot_name="aka00v4-rk3576")/load_config(robot_name="aka00v4-rk3588")/' src/main.py
grep -n "load_config" src/main.py
grep -n "PORT" config/robots/aka00v4-rk3588.yaml
```

安装依赖：

```bash
sudo apt update
sudo apt install -y python3-pip python3-serial
python3 -m pip install pyserial
```

如果普通用户能 `import serial`，但 `sudo python3` 不能：

```bash
sudo python3 -m pip install pyserial
```

推荐不用 sudo 跑 Python：

```bash
sudo usermod -aG dialout orangepi
newgrp dialout
sudo chmod 666 /dev/ttyS3 /dev/ttyS6
```

运行机械臂交互测试：

```bash
python3 tests/test_arm.py --robot aka00v4-rk3588
```

交互输入格式：

```text
1 140
2 80
3 150
exit
```

编号含义：

```text
1 = servo0
2 = servo1
3 = servo2 / gripper
```

## 9. 排查

确认串口：

```bash
ls -lah /dev/ttyS3
```

确认接线：

```text
OrangePi Pin 16 UART3_TX -> 机械臂 RX
OrangePi Pin 18 UART3_RX -> 机械臂 TX
OrangePi GND             -> 机械臂 GND
机械臂/舵机板单独供电
```

直接发原始 ZP10S 指令：

```bash
python3 - <<'PY'
import serial, time

ser = serial.Serial('/dev/ttyS3', 115200, timeout=1)

cmds = [
    b'#000P1981T1000!',
    b'#000P1240T1000!',
    b'#001P1092T1000!',
    b'#002P1611T1000!',
    b'#002P1166T1000!',
]

for cmd in cmds:
    print("send:", cmd)
    ser.write(cmd)
    ser.flush()
    time.sleep(1.5)

ser.close()
PY
```

如果 Python 显示移动完成但机械臂不动，优先查：

```text
1. 机械臂是否单独供电
2. GND 是否共地
3. TX/RX 是否交叉
4. 是否真的使用 /dev/ttyS3
```

## 最简流程

板子串口：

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

板子检查网络：

```bash
ip -br addr
ip route
ping -c 3 192.168.137.1
ping -c 3 8.8.8.8
ping -c 3 repo.huaweicloud.com
```

win 传：

```bash
scp -r aka-rk3588 orangepi@192.168.137.250:/home/orangepi/starry/
```

板子编译：

```bash
# /home/orangepi/starry/aka-rk3588
sed -i 's#set(LIBRGA              "")#set(LIBRGA              ${YOLOV8_ROOT}/3rdparty/librga/Linux/aarch64/librga.so)#' CMakeLists.txt
rm -rf build
YOLOV8_ROOT=../yolov8 ./build_rk3588.sh -b Debug -l DEBUG

cp build/tennis /home/orangepi/starry/app/tennis
cp tennis.conf /home/orangepi/starry/app/tennis.conf
```

板子测试全流程:

```bash
# /home/orangepi/starry/app
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib \
  ./tennis tennis.rknn /dev/ttyS6 0 /dev/ttyS3
```

板子分步测：

```bash
#单测摄像头，生成 capture.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-uvc 0
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/capture.jpg .

# 单测 YOLO，生成 result.jpg
sudo env LD_LIBRARY_PATH=/home/orangepi/starry/app/runtime_lib ./tennis test-yolo tennis.rknn 0
# pc
scp orangepi@192.168.137.250:/home/orangepi/starry/app/result.jpg .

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