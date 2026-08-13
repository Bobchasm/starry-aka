# 机器人抓球状态机说明

本文档说明 `aka-rk3588/tennis.cpp` 中主循环的抓球逻辑。当前原则是：Linux 侧已经能用这套应用程序稳定抓球，因此 StarryOS 侧调试时不优先重写状态机，而是尽量保持同一套用户态逻辑，用它反推和优化 StarryOS 的底层性能、驱动和调度能力。

## 总体流程

主循环每一帧执行一次闭环决策：

1. 从 UVC 摄像头读取一帧 MJPEG。
2. 解码成 RGB，并 letterbox 到 RKNN 模型输入尺寸。
3. 调用 YOLOv8/RKNN 推理，得到网球候选框。
4. 根据检测框选择目标、过滤误检。
5. 根据目标的横向位置、框面积、框底边位置和置信度决定底盘或机械臂动作。
6. 每一帧动作都尽量短促，执行后停车，下一帧重新看视觉结果。

这种设计不是让车一次执行很长动作，而是按帧重新闭环。这样 Linux 上可以及时修正球的位置变化；StarryOS 上如果表现迟钝，优先怀疑采集、推理、调度、NPU ioctl、线程唤醒等底层延迟，而不是先改状态机。

## 状态定义

状态枚举在 `tennis.cpp` 中：

- `STATUS_SEARCH`：没有可靠目标，原地慢速搜索。
- `STATUS_TRACK`：看到可靠目标但还没到抓取距离，底盘追球。
- `STATUS_PRE_GRAB`：球已经接近抓取距离，停止前冲，做近距离对准或抓取确认。
- `STATUS_GRAB`：确认可以抓，执行机械臂 pick。
- `STATUS_RECOVER`：抓取后恢复。当前实现主要是停车等待，后续可扩展为放球或撤退。

`RobotState` 保存运行时状态：

- `status`：上一帧留下的状态。
- `area_ratio`：当前目标框面积占整张图面积的比例，用作距离估计。
- `ball_cx`：当前目标中心横坐标。
- `grab_confirm_count`：连续满足抓取条件的帧数。
- `no_ball_count`：连续没有可靠目标的帧数。

## 启动 Warmup

启动后前 `STARTUP_WARMUP_FRAMES` 帧只推理、不动底盘：

```conf
STARTUP_WARMUP_FRAMES=5
```

它的作用是等待摄像头曝光、UVC buffer 和 RKNN 输入输出稳定。原来是 30 帧，在 StarryOS 上因为推理和调度更慢，实际等待时间过长，所以当前缩短到 5 帧。

## 目标选择

如果当前帧有多个检测框，程序选择面积最大的框作为目标：

```text
best = bbox_area 最大的 detection
```

原因是面积最大的球通常离车最近，也最应该优先抓。如果后续场景需要从多个球里选择指定目标，才需要改这里。

程序会计算：

- `area_ratio = bbox_area / image_area`
- `ball_cx = bbox_center_x`
- `ball_bottom_y = bbox_center_y + bbox_h / 2`
- `track_offset = ball_cx - track_aim_center`
- `grab_offset = ball_cx - grab_aim_center`

其中 `track_aim_center` 是图像中心，追球阶段使用；`grab_aim_center` 是夹爪中心，抓取阶段使用，并通过 `CAMERA_TO_GRIPPER_OFFSET_PX` 补偿摄像头和夹爪不共线。

## 过滤条件

检测框必须先过两道过滤：

1. 置信度过滤：`score >= TRACK_CONF_THRESH`
2. 最小面积过滤：`area_ratio >= TRACK_MIN_AREA`

过滤失败时，不进入追球或抓取，而是走搜索逻辑。这样可以避免背景小假框驱动底盘乱动。

## SEARCH：没看到球

进入条件：

- 当前帧没有检测框。
- 或只有低置信度框。
- 或只有面积太小的框。

处理逻辑：

1. 设置状态为 `STATUS_SEARCH`。
2. 清零 `grab_confirm_count`。
3. 增加 `no_ball_count`。
4. 如果 `no_ball_count <= LOST_HOLD_FRAMES`，先停车等待短暂重捕获。
5. 超过 hold 帧后，低速左转一个短脉冲，然后停车。
6. 清除动作期间已经写入单槽的缓存画面；下一轮接收停车后到达的第一张新画面做推理，不额外丢弃完整帧。

最终搜索基线使用 `SEARCH_SPEED=28`、`SEARCH_PULSE_US=90000`，新帧等待上限为 `CAPTURE_TIMEOUT_MS=500`。按速度与脉冲时间的乘积估算，单步旋转量约为此前 24/60 ms 基线的 1.75 倍，但每步结束后仍会完全停车，并通过清除运动期缓存避免复用模糊帧。500 ms 只是坏帧或低帧率时的等待上限，帧正常到达时不会额外固定休眠。检测到有效球后会立即清零搜索计数并进入 TRACK/PRE_GRAB 的短脉冲微调；抓取并回到 origin 后，下一张无球画面会直接启动分步搜索，不再重新等待三轮 hold。

## TRACK：远距离追球

进入条件：

- 目标可靠。
- 但还没有同时满足抓取距离和底边条件。

距离是否足够近由两个条件共同决定：

```text
area_ready   = area_ratio >= GRAB_AREA
bottom_ready = ball_bottom_y >= GRAB_BOTTOM_Y
distance_ready = area_ready && bottom_ready
```

这样可以避免单独依赖面积导致误抓，也能利用球靠近画面底部这一几何信号。

TRACK 里又分三类动作。

### 近区微动

如果球已经接近：

```text
near_zone = bottom_ready || area_ratio >= GRAB_AREA * 0.88
```

但还没满足抓取条件，就进入保守动作：

- 如果横向已对准夹爪中心：给一个短前进 nudge。
- 如果横向没对准：低速短促原地微调。

目的：避免球快到夹爪前时继续大步前冲，把球撞走或冲出视野。

### 居中前进

如果球横向接近图像中心：

```text
abs(track_offset) <= TRACK_CENTER_MARGIN
```

程序根据球远近动态计算前进速度和脉冲时间：

- 球远：速度接近 `CHASE_SPEED`，脉冲接近 `FORWARD_PULSE_US`。
- 球近：速度和脉冲逐渐靠近 `CLOSE_ALIGN_SPEED` / `CLOSE_ALIGN_PULSE_US`。

这个逻辑是为了做到“远处快一点，近处收一点”。

### 未居中转向

如果球没正对：

- 偏差在 `TRACK_SOFT_MARGIN` 内：原地短促瞄准，等下一帧居中后再前进。
- 偏差更大：用更明显的短脉冲原地转向。

当前版本刻意避免“边转边走”，因为之前出现过转一下又走一下，导致还没正对就向前冲，越走越偏。

## PRE_GRAB：近距离对准和确认

进入条件：

- 球已经达到距离条件，但抓取条件还没完全满足。
- 或已经完全满足抓取条件，正在连续确认。

抓取条件为：

```text
distance_ready    = area_ratio >= GRAB_AREA && ball_bottom_y >= GRAB_BOTTOM_Y
grab_centered     = abs(grab_offset) <= GRAB_CENTER_MARGIN
action_confident  = score >= ACTION_CONF_THRESH
grab_ready        = distance_ready && grab_centered && action_confident
```

如果距离够但置信度不够，停车等待下一帧，不继续前冲。

如果距离够但横向没对准，底盘低速短促原地微调。

如果 `grab_ready`，停车并累加 `grab_confirm_count`。只有连续满足：

```text
grab_confirm_count >= GRAB_CONFIRM_THRESHOLD
```

才进入正式抓取。

## GRAB：机械臂抓取

进入条件：

- 距离足够。
- 夹爪中心对准。
- 检测置信度足够。
- 连续确认帧数达到阈值。

动作流程：

1. 底盘停车。
2. 可选执行 `GRAB_LEFT_TURN_COUNT` 次固定补偿转向，默认关闭。
3. 如果机械臂串口连接正常，调用 `arm.pick()`。
4. 抓取后调用 `arm.move_origin()`，让机械臂离开摄像头视野并保留夹爪闭合状态。
5. 清理机械臂运动期间缓存的画面，进入 `STATUS_RECOVER`。
6. 停车等待 `POST_GRAB_PAUSE_US`。

机械臂具体角度、夹爪开合位置在 `arm/arm_controller.cpp` 中，不属于主状态机决策。

## RECOVER：抓取后恢复

当前 RECOVER 会把机械臂移回待机原位、清理运动期间的缓存帧并停车一段时间，然后使用新的静止画面继续决策。因此人工取下上一颗球后，程序能够重新进入多球搜索。后续如果要加入“抓完放入球筐”，应扩展这里，而不是混进 TRACK/PRE_GRAB。

底盘每次停止都检查两路 `STOP` ACK。单次失败会自动重试，连续三次失败则发送 `BRAKE+RESET`，把电机驱动标记为不可用并退出实时运动循环，防止控制板保留上一条速度命令而持续旋转。

## 为什么 StarryOS 上显得慢

当前应用逻辑在 Linux 上能抓球，说明状态机的基本策略是成立的。StarryOS 上反应慢，主要应该从底层查：

- 当前稳定基线使用 `SMP=1`，采集、推理、后处理、串口控制都挤在单核上。
- RKNPU ioctl/submit/IRQ wait 路径还没有达到 Linux 驱动的成熟度。
- UVC 采集和用户态 wakeup 可能有额外延迟。
- 文件系统、syscall、poll/select、线程调度仍可能比 Linux 慢。
- 内核日志已降为 warn，但用户态日志和推理输出仍会消耗串口时间。

因此后续方向应是保持用户态状态机稳定，以 Linux 表现为参照，优化 StarryOS 的底层实时性和吞吐。只有当 Linux 和 StarryOS 的底层性能接近后仍抓不到球，才应重新调整状态机。
