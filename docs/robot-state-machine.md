# 机器人抓球状态机说明

本文档说明 `aka-rk3588/tennis.cpp` 中主循环的抓球逻辑。当前原则是：Linux 侧已经能用这套应用程序稳定抓球，因此 StarryOS 侧调试时不优先重写状态机，而是尽量保持同一套用户态逻辑，用它反推和优化 StarryOS 的底层性能、驱动和调度能力。

## 总体流程

主循环每一帧执行一次闭环决策：

1. 从 UVC 摄像头读取一帧 MJPEG。
2. 解码成 RGB，并 letterbox 到 RKNN 模型输入尺寸。
3. 调用 YOLOv8/RKNN 推理，得到网球候选框。
4. 根据检测框选择目标、过滤误检。
5. 根据目标的横向位置、框面积、框底边位置和置信度决定底盘或机械臂动作。
6. 远、中距离采用按帧续租的连续差速控制；进入近区后先停车，再恢复短脉冲微调与抓取。

这仍然是逐帧视觉闭环，但不再让电机在约 200 ms 的 RKNN 推理期间无意义地停车。每次连续速度命令只获得一个 500 ms 的“租约”，下一帧正常到达就刷新；应用卡住、NPU 超时或没有及时刷新时，独立看门狗线程自动发送 STOP。因此性能路线是“远处连续跑、近处停稳看”，而不是无期限开环前进。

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
- `ball_target_locked` 及其滤波框：跨帧保持同一个球，避免多球场景下目标跳变。

## 启动 Warmup

启动后前 `STARTUP_WARMUP_FRAMES` 帧只推理、不动底盘：

```conf
STARTUP_WARMUP_FRAMES=5
```

它的作用是等待摄像头曝光、UVC buffer 和 RKNN 输入输出稳定。原来是 30 帧，在 StarryOS 上因为推理和调度更慢，实际等待时间过长，所以当前缩短到 5 帧。

## 目标选择

没有锁定目标时，程序先选择面积最大的有效球，并要求连续
`TARGET_ACQUIRE_FRAMES` 帧位置一致才允许底盘开始运动。锁定后，后续框必须同时满足位置半径和尺寸变化门限才会被认为是同一个球；近距离使用 `TARGET_NEAR_LOCK_RADIUS_PX=100`，并允许同一个框在一次脉冲后有更大的尺寸变化。如果两个候选的匹配代价过于接近，程序把该帧标记为歧义并停车，不允许其中任意一颗静默接管锁。

远距离短暂丢失时立即停车并保留身份，超过 `TARGET_LOCK_LOST_FRAMES` 后释放锁，再从后续静止画面重新 acquisition。近距离丢失不进入全局单向转动搜索：程序在 `CLOSE_TARGET_LOST_FRAMES` 的有界窗口内先停车复看两帧，仍看不到才以 `CLOSE_RECOVERY_BACKOFF_SPEED` 做一次很短的直线后退，让落到摄像头下沿之外的原球重新回到画面。歧义帧始终只停车；窗口耗尽后也先停车，下一帧才允许回到普通搜索。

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
4. 如果刚刚还在追踪目标，先停车等待一张完整的新画面复核。
5. 随后向左原地转一个短脉冲并停车；连续未发现时，脉冲按 100%、120%、140% 逐步扩大。
6. 清除动作期间已经写入单槽的缓存画面；下一轮接收停车后到达的第一张新画面做推理，不额外丢弃完整帧。

当前搜索基线使用 `SEARCH_SPEED=28`、`SEARCH_PULSE_US=130000`，连续未发现时脉冲扩大为 156ms、最高 182ms；脉冲后不再附加固定 sleep。新帧等待上限为 `CAPTURE_TIMEOUT_MS=500`。每步结束后都会完全停车，并通过清除运动期缓存避免复用模糊帧。检测到有效球后立即清零搜索计数并进入 TRACK/PRE_GRAB 的闭环微调。

## TRACK：远距离追球

进入条件：

- 目标可靠。
- 但还没有同时满足抓取距离和底边条件。

距离是否足够近由两个条件共同决定：

```text
area_ready   = area_ratio >= GRAB_AREA
bottom_ready = ball_bottom_y >= GRAB_BOTTOM_Y
distance_ready = raw_area >= GRAB_AREA &&
                 raw_bottom >= GRAB_BOTTOM_Y
```

滤波框只负责远距离连续转向和减速。连续控制刹停后，近距离脉冲、横向微调和抓取门槛全部使用当前目标对应的原始检测框，与已验证的 `aggresiveplus` 脉冲版本一致；目标身份仍由本版本的多球锁定机制约束。

一旦滤波框或原始框跨过连续模式的距离边界，状态机会锁存为脉冲模式。同一目标在完成抓取或锁定彻底释放前不能重新进入连续驱动，避免检测框在边界附近抖动时出现“刹车后第二次冲刺”。锁存后先使用 `aggresiveplus` 的距离自适应脉冲曲线；进入最终近区后使用 `PULSE_APPROACH_SPEED=22`、`PULSE_APPROACH_US=56000`，横向微调保持 `14/38ms`，每一步都停车后重新识别。

这样可以避免单独依赖面积导致误抓，也能利用球靠近画面底部这一几何信号。

TRACK 先按距离分成连续区和近距离脉冲区。

### 远、中距离连续区

同时满足下面条件时才使用连续差速控制：

```text
area_ratio < TRACK_CONTINUOUS_STOP_AREA
ball_bottom_y < TRACK_CONTINUOUS_STOP_BOTTOM_Y
raw_area_ratio < TRACK_CONTINUOUS_STOP_AREA
raw_ball_bottom_y < TRACK_CONTINUOUS_STOP_BOTTOM_Y
abs(track_offset) <= TRACK_CONTINUOUS_MAX_OFFSET
```

- 横向已居中：两轮同速前进，并随目标接近从 `TRACK_CONTINUOUS_MAX_SPEED` 逐步降到 `TRACK_CONTINUOUS_MIN_SPEED`。
- 中等偏差：两轮仍向前，但内侧轮减速、外侧轮加速，走弧线接近目标。
- 偏差超过 `TRACK_CONTINUOUS_MAX_OFFSET`：禁止连续命令，先主动刹车，再通过一次一停的短脉冲对正。

连续速度同时参考滤波框和原始框的面积、底边位置，四项中谁显示目标更近就采用谁。面积从 `TRACK_CONTINUOUS_SLOW_AREA`、底边从 `TRACK_CONTINUOUS_SLOW_BOTTOM_Y` 开始参与减速，并以 `progress^TRACK_CONTINUOUS_DECEL_EXPONENT` 塑形；默认指数 `0.55 < 1`，因此前半段减速量大于线性曲线。接近停止边界时弧线左右轮差也同步缩小，避免平均速度虽低但外侧轮仍然过快。
- 每帧用 `TRACK_CONTINUOUS_LEASE_US` 刷新一次租约；刷新失败则看门狗自动停车。

原始框或滤波框只要有一个越过近距离阈值，程序就取消租约，主动 BRAKE `TRACK_BRAKE_SETTLE_US`，再回到 standby，并丢弃 `TRACK_BRAKE_DISCARD_FRAMES` 个运动/稳定期画面。下一次决策必须来自车体停稳后的新画面。

### 近区微动

如果球已经接近：

```text
near_zone = bottom_ready || area_ratio >= GRAB_AREA * 0.88
```

但还没满足抓取条件，就进入保守动作：

- 如果横向已对准夹爪中心：给一个短前进 nudge。
- 如果横向没对准：低速短促原地微调。

目的：避免球快到夹爪前时继续大步前冲，把球撞走或冲出视野。

### 近区居中前进

如果球横向接近图像中心：

```text
abs(track_offset) <= TRACK_CENTER_MARGIN
```

程序根据球远近动态计算前进速度和脉冲时间：

- 球远：速度接近 `CHASE_SPEED`，脉冲接近 `FORWARD_PULSE_US`。
- 球近：速度和脉冲逐渐靠近 `CLOSE_ALIGN_SPEED` / `CLOSE_ALIGN_PULSE_US`。

这个逻辑是为了做到“远处快一点，近处收一点”。

### 近区未居中转向

如果球没正对：

- 偏差在 `TRACK_SOFT_MARGIN` 内：原地短促瞄准，等下一帧居中后再前进。
- 偏差更大：用更明显的短脉冲原地转向。

近区刻意避免“边转边走”；远、中距离才使用有速度上限的弧线控制。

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

如果 `grab_ready`，停车并累加 `grab_confirm_count`。确认期间原始框的位置和面积还必须保持稳定；明显跳变会将计数重新置零。只有连续满足：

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
4. 抓取动作结束在抬高的 carry 姿态，不再降回 origin，保证能越过高桶桶沿。
5. 清理机械臂运动期间缓存的画面；成功则进入找桶流程，失败进入恢复流程。
6. 停车等待 `POST_GRAB_PAUSE_US`。

机械臂具体角度、夹爪开合位置在 `arm/arm_controller.cpp` 中，不属于主状态机决策。

## RECOVER：抓取后恢复

当前 RECOVER 用于抓取命令失败后的安全恢复。抓取命令成功后会进入已有的找桶、靠近、放球、后退流程；本轮连续控制改造没有改变放球侧的动作策略。

底盘每次 SET 都检查两路 ACK，每次停止也检查两路 `STOP` ACK。SET 未确认会立即 `BRAKE+RESET`；STOP 单次失败会自动重试，连续三次失败同样 `BRAKE+RESET`，把电机驱动标记为不可用并退出实时运动循环，防止控制板保留上一条速度命令而持续旋转。

## 为什么 StarryOS 上显得慢

当前应用逻辑在 Linux 上能抓球，说明状态机的基本策略是成立的。StarryOS 上反应慢，主要应该从底层查：

- 当前稳定基线使用 `SMP=1`，采集、推理、后处理、串口控制都挤在单核上。
- RKNPU ioctl/submit/IRQ wait 路径还没有达到 Linux 驱动的成熟度。
- UVC 采集和用户态 wakeup 可能有额外延迟。
- 文件系统、syscall、poll/select、线程调度仍可能比 Linux 慢。
- 内核日志已降为 warn，但用户态日志和推理输出仍会消耗串口时间。

因此后续方向应是保持用户态状态机稳定，以 Linux 表现为参照，优化 StarryOS 的底层实时性和吞吐。只有当 Linux 和 StarryOS 的底层性能接近后仍抓不到球，才应重新调整状态机。
