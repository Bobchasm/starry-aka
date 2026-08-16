// Author: Zhihang Shao <dio_ro@outlook.com>
// Source: aka-sg2002/tennis.cpp - ported to rk3588 / RKNN YOLOv8
// Description: 追球抓取状态机
//   - UVC camera (MJPEG) → libjpeg-turbo decode → RKNN YOLOv8 inference
//   - Motor driver abstraction: UART (ESP32-C3) or PWM
//   - Search → Track → Pre-grab → Grab
//   - Ctrl-C 安全退出

#include <stdio.h>
#include <math.h>
#include <time.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <stdint.h>
#include <stdbool.h>
#include <limits.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <termios.h>
#include <sys/select.h>
#include <algorithm>
#include <cerrno>
#include <cctype>
#include <fstream>
#include <string>
#include <vector>

// JPEG decode
#include <turbojpeg.h>

#include "logger.hpp"
#include "motor/motor.hpp"
#include "arm/arm_controller.hpp"
#include "arm/zp10s_arm_driver.hpp"
#include "capture/image_decode.hpp"
#include "capture/uvc_capture.hpp"
#include "control/pulse_policy.hpp"
#include "control/target_policy.hpp"
#include "detect/detect.hpp"
#include "perf/bench_image.hpp"
#include "perf/hardware_bench.hpp"
#include "perf/live_drive_trace.hpp"
#include "perf/live_perf_config.hpp"
#include "perf/live_loop_bench.hpp"

// ── Build-time tunables ───────────────────────────────────────────────────────
#define ENABLE_DRAW_BBOX  0
#define ENABLE_SAVE_IMAGE 0

// ── Camera / model parameters ─────────────────────────────────────────────────
// Camera capture resolution: use a standard MJPEG mode most UVC cameras support.
// The JPEG is then decoded and nearest-neighbour scaled to MODEL_W × MODEL_H.
static const int FRAME_WIDTH  = 640;
static const int FRAME_HEIGHT = 480;
static const int MODEL_W      = 640;
static const int MODEL_H      = 640;

// ── Runtime I/O and detection parameters ─────────────────────────────────────
// DETECT_CONF_THRESH / DETECT_IOU_THRESH are passed into YOLO post-processing.
//   False detections printed by detect_run: increase DETECT_CONF_THRESH.
//   Duplicate boxes for one ball: decrease DETECT_IOU_THRESH slightly.
//   Missing real ball: decrease DETECT_CONF_THRESH.
static float DETECT_CONF_THRESH = 0.50f;
static float DETECT_IOU_THRESH  = 0.45f;

// Main-loop camera frame timeout. If UVC occasionally times out, increase it.
static int   CAPTURE_TIMEOUT_MS = 500;

// ── 控制参数：现场调车优先改这一块 ─────────────────────────────────────────────
// 视觉中心补偿：
//   检测框中心 cx 会和 FRAME_WIDTH/2 + CAMERA_TO_GRIPPER_OFFSET_PX 比较。
//   这个参数用于补偿“摄像头中心”和“夹爪实际抓取中心”不重合的问题。
//   如果车总是抓到球的左边：调大这个值，例如 0 -> 20 -> 40。
//   如果车总是抓到球的右边：调小这个值，例如 0 -> -20 -> -40。
static int   CAMERA_TO_GRIPPER_OFFSET_PX = 0;

// 距离判断：用检测框面积 / 整张图面积估算球远近。
//   area 越大，说明球越近。
//   抓取在 area >= GRAB_AREA 后触发；TOO_CLOSE_AREA 当前只作为配置保留。
//   球还很远就抓空气：提高 GRAB_AREA，让它更靠近再抓。
//   到点还不抓：降低 GRAB_AREA。
static float GRAB_AREA            = 0.50f;
static float TOO_CLOSE_AREA       = 0.40f;

// 抓取距离的第二个条件：检测框底边必须足够靠近画面下方。
//   ball_bottom_y = bbox_center_y + bbox_h/2。
//   球离车越近，框底边通常越靠近画面底部。
//   如果“球还很远就抓”，调大 GRAB_BOTTOM_Y，例如 360 -> 390。
//   如果“已经很近还不抓”，调小 GRAB_BOTTOM_Y，例如 360 -> 330。
static int   GRAB_BOTTOM_Y        = 445;

// 抓取动作置信度阈值。
//   detect_run 里的 0.5 只是“允许模型输出候选框”的阈值。
//   TRACK_CONF_THRESH 是“允许底盘追踪”的阈值，低于它的框直接忽略。
//   ACTION_CONF_THRESH 是“允许进入 PRE_GRAB/GRAB”的更高阈值。
//   前面没球但 0.7 假框乱动：提高 TRACK_CONF_THRESH。
//   0.7 左右误触发抓取：提高 ACTION_CONF_THRESH，例如 0.85 -> 0.90。
//   真球靠近后仍然不抓：降低 ACTION_CONF_THRESH，例如 0.85 -> 0.80。
static float TRACK_CONF_THRESH    = 0.75f;
static float ACTION_CONF_THRESH   = 0.70f;

// 允许进入追踪的最小框面积。
//   日志里 area=0.002 这类通常是远处/背景小假框，不应该驱动车追踪。
//   真球在视野里但稍远就不追：降低 TRACK_MIN_AREA。
//   小假框还会带着车跑：提高 TRACK_MIN_AREA。
static float TRACK_MIN_AREA       = 0.01f;

// 横向对准阈值，单位是像素。
//   TRACK_CENTER_MARGIN：追球时认为“已经够正，可以直接往前走”的范围。
//   TRACK_SOFT_MARGIN：中距离柔和转向范围。落在这个范围内时，不原地拧头，
//     而是边向前边走弧线，尽量避免把球甩出视野。
//   GRAB_CENTER_MARGIN：抓取前允许的横向误差，越大越容易触发抓取，但可能抓偏。
//   车追球时左右抖动：调大 TRACK_CENTER_MARGIN 或调低中距离弧线修正强度。
//   车不太会朝球修正：调小 TRACK_CENTER_MARGIN 或增大 TRACK_SOFT_MARGIN。
//   抓取前一直微调不抓：调大 GRAB_CENTER_MARGIN。
//   抓取容易偏：调小 GRAB_CENTER_MARGIN，并优先调 CAMERA_TO_GRIPPER_OFFSET_PX。
static int   TRACK_CENTER_MARGIN  = 65;
static int   TRACK_SOFT_MARGIN    = 170;
static int   GRAB_CENTER_MARGIN   = 120;

// 底盘速度，单位是 Motor [-100,100]，底层会按 speed_scale=250 转成 RPM。
//   车整体太快/撞球：降低 CHASE_SPEED。
//   车追不上球或地面摩擦大不动：提高 CHASE_SPEED。
static int   CHASE_SPEED          = 44;
static int   FORWARD_PULSE_US     = 95 * 1000;
static int   FAR_FORWARD_PULSE_US = 150 * 1000;

// Keep the aggressiveplus pulse steering gains separate from the gentler
// gains used by our far-range continuous controller. This is the hand-off
// boundary between the two implementations.
static float PULSE_STEER_KP       = 0.16f;
static int   PULSE_STEER_MIN      = 7;
static int   PULSE_STEER_MAX      = 24;

// 中距离弧线追踪。
//   当球没有正好在中心、但也没偏得离谱时，不原地转，而是走一小段弧线。
//   TRACK_STEER_KP：offset 换算成左右轮速度差的比例。
//   TRACK_STEER_MIN：一旦进入弧线追踪，至少给多少左右轮速度差，避免“看起来在转其实没动”。
//   TRACK_STEER_MAX：上限，防止弧线转向又变成猛甩。
//   调整太慢：提高 TRACK_STEER_KP 或 TRACK_STEER_MAX。
//   调整太猛/还是容易把球甩丢：降低 TRACK_STEER_KP 或 TRACK_STEER_MAX。
static float TRACK_STEER_KP       = 0.06f;
static int   TRACK_STEER_MIN      = 4;
static int   TRACK_STEER_MAX      = 8;

// Hybrid far/mid-range drive. A continuous command is a renewable lease, not
// an unbounded motor command: failure to refresh it stops the chassis from an
// independent watchdog thread. Once either distance threshold is crossed the
// state machine performs a synchronous STOP and returns to the proven pulse
// controller for the final approach.
static int   HYBRID_TRACK_ENABLE             = 1;
static int   TRACK_CONTINUOUS_LEASE_US        = 500 * 1000;
static int   TRACK_CONTINUOUS_MAX_SPEED       = 26;
static int   TRACK_CONTINUOUS_MIN_SPEED       = 14;
static float TRACK_CONTINUOUS_SLOW_AREA       = 0.025f;
static int   TRACK_CONTINUOUS_SLOW_BOTTOM_Y   = 220;
static float TRACK_CONTINUOUS_DECEL_EXPONENT  = 0.55f;
static int   TRACK_CONTINUOUS_MAX_OFFSET      = 120;
static float TRACK_CONTINUOUS_STOP_AREA       = 0.16f;
static int   TRACK_CONTINUOUS_STOP_BOTTOM_Y   = 350;
static int   TRACK_BRAKE_SETTLE_US            = 120 * 1000;
static int   TRACK_BRAKE_DISCARD_FRAMES       = 3;

// Minimal target identity and filtering. The current target is associated by
// image-space position and approximate size, then filtered before steering.
// This prevents a multi-ball frame from redirecting a continuous command to a
// different ball merely because its box became one pixel larger.
static int   TARGET_ACQUIRE_FRAMES   = 2;
static int   TARGET_LOCK_LOST_FRAMES = 4;
static int   TARGET_LOCK_RADIUS_PX   = 120;
static int   TARGET_NEAR_LOCK_RADIUS_PX = 100;
static int   TARGET_AMBIGUITY_COST_MARGIN = 2500;
static float TARGET_FILTER_ALPHA     = 0.75f;
static int   CLOSE_TARGET_LOST_FRAMES = 12;
static int   CLOSE_RECOVERY_HOLD_FRAMES = 2;
static int   CLOSE_RECOVERY_BACKOFF_SPEED = 14;
static int   CLOSE_RECOVERY_BACKOFF_US = 50 * 1000;

// Old-style pulse turning used by the simpler chase/grab state machine.
//   TURN_SPEED: in-place turn speed.
//   K_TURN_PULSE: area_ratio -> turn pulse scale.
//   TURN_PULSE_MIN/MAX: clamp each turn pulse.
static int   TURN_SPEED           = 22;
static int   PULSE_TURN_SPEED     = 28;
static float K_TURN_PULSE         = 260.0f;
static int   TURN_PULSE_MIN       = 35 * 1000;
static int   TURN_PULSE_MAX       = 85 * 1000;

// 没看到球时的搜索动作。
//   SEARCH_SPEED：搜索旋转速度。
//   SEARCH_PULSE_US：每次搜索转多久，单位微秒。
//   没球时转太大：降低 SEARCH_SPEED 或 SEARCH_PULSE_US。
//   找球太慢：确认静止画面识别稳定后，再小幅提高 SEARCH_SPEED 或 SEARCH_PULSE_US。
//   每个搜索脉冲结束后都会停车并取新帧；检测到球后立即回到闭环微调。
static int   SEARCH_SPEED         = 28;
static int   SEARCH_PULSE_US      = 130 * 1000;

// 近距离抓取前的微调。
//   球已经接近抓取距离，但 cx 还没落入 GRAB_CENTER_MARGIN 时，会短促原地微调。
//   抓取前左右扭太厉害：降低 CLOSE_ALIGN_SPEED 或 CLOSE_ALIGN_PULSE_US。
//   抓取前对不准：适当提高 CLOSE_ALIGN_PULSE_US，或调 CAMERA_TO_GRIPPER_OFFSET_PX。
static int   CLOSE_ALIGN_SPEED    = 14;
static int   CLOSE_ALIGN_PULSE_US = 38 * 1000;
static int   PULSE_APPROACH_SPEED = 22;
static int   PULSE_APPROACH_US    = 56 * 1000;

// 抓取确认帧数。
//   太容易误抓：提高这个值。
//   反应太慢：降低这个值。
static int   GRAB_CONFIRM_THRESHOLD = 2;

// 后退保护参数。
//   当前主流程不会在抓取前主动后退，避免前进/后退振荡。
//   这两个参数保留给后续恢复动作或手动扩展。
//   后退太多：降低 BACKWARD_PULSE_US。
//   后退不够：提高 BACKWARD_PULSE_US。
static int   BACKWARD_SPEED       = 40;
static int   BACKWARD_PULSE_US    = 120 * 1000;

// ── Bucket delivery (HSV vision, no second YOLO model required) ─────────────
// The competition reference program finds the delivery bucket by colour and
// shape, while keeping its YOLO model dedicated to tennis balls.  Keep the
// same separation here: all sizes below are in the original 640x480 camera
// coordinate system, not the 640x640 letterbox coordinates.
// Red is the default delivery marker: it is much less likely than black to be
// confused with shadows, tyres, or a dark floor.  Black support remains a
// deliberate opt-in fallback for venues that provide a black bucket instead.
static int   BUCKET_ENABLE_BLACK       = 0;
static int   BUCKET_ENABLE_RED         = 1;
static int   BUCKET_MIN_AREA           = 1000;
static int   BUCKET_TARGET_SIZE        = 330;
static int   BUCKET_SIZE_TOLERANCE     = 45;
static int   BUCKET_CENTER_MARGIN      = 85;
static int   BUCKET_CONFIRM_THRESHOLD  = 4;
static int   BUCKET_SEARCH_SPEED       = 24;
static int   BUCKET_SEARCH_PULSE_US    = 80 * 1000;
static int   BUCKET_ALIGN_SPEED        = 20;
static int   BUCKET_ALIGN_PULSE_US     = 50 * 1000;
static int   BUCKET_APPROACH_SPEED     = 30;
static int   BUCKET_APPROACH_PULSE_US  = 90 * 1000;
static int   BUCKET_NEAR_APPROACH_SPEED    = 20;
static int   BUCKET_NEAR_APPROACH_PULSE_US = 50 * 1000;
// Once a red bucket has passed the normal centred, size-stable delivery
// confirmation, its bounding-box size no longer provides a reliable final
// distance estimate. Use one bounded, calibrated nudge before opening the
// gripper. This is deliberately red-only: a dark frame is not a valid reason
// to drive blind.
static int   BUCKET_FINAL_SPEED        = 18;
static int   BUCKET_FINAL_PULSE_US     = 120 * 1000;
static int   BUCKET_BACK_OFF_SPEED     = 32;
static int   BUCKET_BACK_OFF_PULSE_US  = 180 * 1000;

// 抓取前固定补偿转向，默认关闭。
//   只有当每次都稳定偏同一侧，而且 CAMERA_TO_GRIPPER_OFFSET_PX 调不回来时再打开。
//   例如设置 GRAB_LEFT_TURN_COUNT=1，会在机械臂动作前左转一次。
static int   GRAB_LEFT_TURN_SPEED = 40;
static int   GRAB_LEFT_TURN_US    = 80 * 1000;
static int   GRAB_LEFT_TURN_COUNT = 0;

// 启动和抓取后的节奏控制。
//   STARTUP_WARMUP_FRAMES：启动前多少帧只推理不动，等曝光和缓冲稳定。
//   NO_BALL_SLEEP_US：搜索动作之间的停顿。
//   POST_GRAB_PAUSE_US：抓取完成后的停顿。
static int   STARTUP_WARMUP_FRAMES = 5;
static int   LOST_HOLD_FRAMES = 8;
static int   NO_BALL_SLEEP_US     = 40 * 1000;
static int   POST_GRAB_PAUSE_US   = 500 * 1000;

static const char* DEFAULT_CONFIG_PATH = "/home/orangepi/starry/app/tennis.conf";

static std::string trim_copy(const std::string& s)
{
    size_t begin = 0;
    while (begin < s.size() && std::isspace(static_cast<unsigned char>(s[begin]))) begin++;

    size_t end = s.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1]))) end--;

    return s.substr(begin, end - begin);
}

static bool parse_config_int(const std::string& text, int* out)
{
    errno = 0;
    char* end = nullptr;
    long v = std::strtol(text.c_str(), &end, 0);
    if (errno != 0 || end == text.c_str()) return false;
    while (*end) {
        if (!std::isspace(static_cast<unsigned char>(*end))) return false;
        end++;
    }
    if (v < INT_MIN || v > INT_MAX) return false;
    *out = static_cast<int>(v);
    return true;
}

static bool parse_config_float(const std::string& text, float* out)
{
    errno = 0;
    char* end = nullptr;
    float v = std::strtof(text.c_str(), &end);
    if (errno != 0 || end == text.c_str()) return false;
    while (*end) {
        if (!std::isspace(static_cast<unsigned char>(*end))) return false;
        end++;
    }
    *out = v;
    return true;
}

static bool set_config_value(const std::string& key, const std::string& value, int line_no)
{
#define SET_INT_PARAM(name) \
    if (key == #name) { \
        int parsed = 0; \
        if (!parse_config_int(value, &parsed)) { \
            LOGW("[config] line %d: invalid int for %s: %s", line_no, #name, value.c_str()); \
            return false; \
        } \
        name = parsed; \
        return true; \
    }

#define SET_FLOAT_PARAM(name) \
    if (key == #name) { \
        float parsed = 0.0f; \
        if (!parse_config_float(value, &parsed)) { \
            LOGW("[config] line %d: invalid float for %s: %s", line_no, #name, value.c_str()); \
            return false; \
        } \
        name = parsed; \
        return true; \
    }

    SET_FLOAT_PARAM(DETECT_CONF_THRESH)
    SET_FLOAT_PARAM(DETECT_IOU_THRESH)
    SET_INT_PARAM(CAPTURE_TIMEOUT_MS)
    SET_INT_PARAM(CAMERA_TO_GRIPPER_OFFSET_PX)
    SET_FLOAT_PARAM(GRAB_AREA)
    SET_FLOAT_PARAM(TOO_CLOSE_AREA)
    SET_INT_PARAM(GRAB_BOTTOM_Y)
    SET_FLOAT_PARAM(TRACK_CONF_THRESH)
    SET_FLOAT_PARAM(ACTION_CONF_THRESH)
    SET_FLOAT_PARAM(TRACK_MIN_AREA)
    SET_INT_PARAM(TRACK_CENTER_MARGIN)
    SET_INT_PARAM(TRACK_SOFT_MARGIN)
    SET_INT_PARAM(GRAB_CENTER_MARGIN)
    SET_INT_PARAM(CHASE_SPEED)
    SET_INT_PARAM(FORWARD_PULSE_US)
    SET_INT_PARAM(FAR_FORWARD_PULSE_US)
    SET_FLOAT_PARAM(TRACK_STEER_KP)
    SET_INT_PARAM(TRACK_STEER_MIN)
    SET_INT_PARAM(TRACK_STEER_MAX)
    SET_FLOAT_PARAM(PULSE_STEER_KP)
    SET_INT_PARAM(PULSE_STEER_MIN)
    SET_INT_PARAM(PULSE_STEER_MAX)
    SET_INT_PARAM(HYBRID_TRACK_ENABLE)
    SET_INT_PARAM(TRACK_CONTINUOUS_LEASE_US)
    SET_INT_PARAM(TRACK_CONTINUOUS_MAX_SPEED)
    SET_INT_PARAM(TRACK_CONTINUOUS_MIN_SPEED)
    SET_FLOAT_PARAM(TRACK_CONTINUOUS_SLOW_AREA)
    SET_INT_PARAM(TRACK_CONTINUOUS_SLOW_BOTTOM_Y)
    SET_FLOAT_PARAM(TRACK_CONTINUOUS_DECEL_EXPONENT)
    SET_INT_PARAM(TRACK_CONTINUOUS_MAX_OFFSET)
    SET_FLOAT_PARAM(TRACK_CONTINUOUS_STOP_AREA)
    SET_INT_PARAM(TRACK_CONTINUOUS_STOP_BOTTOM_Y)
    SET_INT_PARAM(TRACK_BRAKE_SETTLE_US)
    SET_INT_PARAM(TRACK_BRAKE_DISCARD_FRAMES)
    SET_INT_PARAM(TARGET_ACQUIRE_FRAMES)
    SET_INT_PARAM(TARGET_LOCK_LOST_FRAMES)
    SET_INT_PARAM(TARGET_LOCK_RADIUS_PX)
    SET_INT_PARAM(TARGET_NEAR_LOCK_RADIUS_PX)
    SET_INT_PARAM(TARGET_AMBIGUITY_COST_MARGIN)
    SET_FLOAT_PARAM(TARGET_FILTER_ALPHA)
    SET_INT_PARAM(CLOSE_TARGET_LOST_FRAMES)
    SET_INT_PARAM(CLOSE_RECOVERY_HOLD_FRAMES)
    SET_INT_PARAM(CLOSE_RECOVERY_BACKOFF_SPEED)
    SET_INT_PARAM(CLOSE_RECOVERY_BACKOFF_US)
    SET_INT_PARAM(TURN_SPEED)
    SET_INT_PARAM(PULSE_TURN_SPEED)
    SET_FLOAT_PARAM(K_TURN_PULSE)
    SET_INT_PARAM(TURN_PULSE_MIN)
    SET_INT_PARAM(TURN_PULSE_MAX)
    SET_INT_PARAM(SEARCH_SPEED)
    SET_INT_PARAM(SEARCH_PULSE_US)
    SET_INT_PARAM(CLOSE_ALIGN_SPEED)
    SET_INT_PARAM(CLOSE_ALIGN_PULSE_US)
    SET_INT_PARAM(PULSE_APPROACH_SPEED)
    SET_INT_PARAM(PULSE_APPROACH_US)
    SET_INT_PARAM(GRAB_CONFIRM_THRESHOLD)
    SET_INT_PARAM(BACKWARD_SPEED)
    SET_INT_PARAM(BACKWARD_PULSE_US)
    SET_INT_PARAM(BUCKET_ENABLE_BLACK)
    SET_INT_PARAM(BUCKET_ENABLE_RED)
    SET_INT_PARAM(BUCKET_MIN_AREA)
    SET_INT_PARAM(BUCKET_TARGET_SIZE)
    SET_INT_PARAM(BUCKET_SIZE_TOLERANCE)
    SET_INT_PARAM(BUCKET_CENTER_MARGIN)
    SET_INT_PARAM(BUCKET_CONFIRM_THRESHOLD)
    SET_INT_PARAM(BUCKET_SEARCH_SPEED)
    SET_INT_PARAM(BUCKET_SEARCH_PULSE_US)
    SET_INT_PARAM(BUCKET_ALIGN_SPEED)
    SET_INT_PARAM(BUCKET_ALIGN_PULSE_US)
    SET_INT_PARAM(BUCKET_APPROACH_SPEED)
    SET_INT_PARAM(BUCKET_APPROACH_PULSE_US)
    SET_INT_PARAM(BUCKET_NEAR_APPROACH_SPEED)
    SET_INT_PARAM(BUCKET_NEAR_APPROACH_PULSE_US)
    SET_INT_PARAM(BUCKET_FINAL_SPEED)
    SET_INT_PARAM(BUCKET_FINAL_PULSE_US)
    SET_INT_PARAM(BUCKET_BACK_OFF_SPEED)
    SET_INT_PARAM(BUCKET_BACK_OFF_PULSE_US)
    SET_INT_PARAM(GRAB_LEFT_TURN_SPEED)
    SET_INT_PARAM(GRAB_LEFT_TURN_US)
    SET_INT_PARAM(GRAB_LEFT_TURN_COUNT)
    SET_INT_PARAM(STARTUP_WARMUP_FRAMES)
    SET_INT_PARAM(LOST_HOLD_FRAMES)
    SET_INT_PARAM(NO_BALL_SLEEP_US)
    SET_INT_PARAM(POST_GRAB_PAUSE_US)

#define IGNORE_ARM_PARAM(name) \
    if (key == #name) return false;

    IGNORE_ARM_PARAM(ORIGIN_JOINT_0)
    IGNORE_ARM_PARAM(ORIGIN_JOINT_1)
    IGNORE_ARM_PARAM(ORIGIN_JOINT_2)
    IGNORE_ARM_PARAM(PICK_JOINT_0)
    IGNORE_ARM_PARAM(PICK_JOINT_1)
    IGNORE_ARM_PARAM(PICK_JOINT_2)
    IGNORE_ARM_PARAM(LIFT_JOINT_0)
    IGNORE_ARM_PARAM(LIFT_JOINT_1)
    IGNORE_ARM_PARAM(LIFT_JOINT_2)
    IGNORE_ARM_PARAM(CARRY_JOINT_0)
    IGNORE_ARM_PARAM(CARRY_JOINT_1)
    IGNORE_ARM_PARAM(CARRY_JOINT_2)
    IGNORE_ARM_PARAM(PUT_JOINT_0)
    IGNORE_ARM_PARAM(PUT_JOINT_1)
    IGNORE_ARM_PARAM(PUT_JOINT_2)
    IGNORE_ARM_PARAM(GRIPPER_OPEN_ANGLE)
    IGNORE_ARM_PARAM(GRIPPER_CLOSE_ANGLE)
    IGNORE_ARM_PARAM(ARM_MOVE_MS)
    IGNORE_ARM_PARAM(ARM_SETTLE_MS)

    LOGW("[config] line %d: unknown key ignored: %s", line_no, key.c_str());
    return false;

#undef SET_INT_PARAM
#undef SET_FLOAT_PARAM
#undef IGNORE_ARM_PARAM
}

static void load_runtime_config(const char* path, bool explicit_path)
{
    std::ifstream in(path);
    if (!in.is_open()) {
        if (explicit_path) {
            LOGW("[config] failed to open %s, using built-in defaults", path);
        } else {
            LOGI("[config] %s not found, using built-in defaults", path);
        }
        return;
    }

    int applied = 0;
    std::string line;
    for (int line_no = 1; std::getline(in, line); line_no++) {
        size_t comment = line.find('#');
        if (comment != std::string::npos) line = line.substr(0, comment);

        line = trim_copy(line);
        if (line.empty()) continue;

        size_t eq = line.find('=');
        if (eq == std::string::npos) {
            LOGW("[config] line %d: expected KEY=VALUE: %s", line_no, line.c_str());
            continue;
        }

        std::string key = trim_copy(line.substr(0, eq));
        std::string value = trim_copy(line.substr(eq + 1));
        if (key.empty() || value.empty()) {
            LOGW("[config] line %d: empty key/value ignored", line_no);
            continue;
        }

        if (set_config_value(key, value, line_no)) applied++;
    }

    LOGI("[config] loaded %d parameter(s) from %s", applied, path);
}

static bool validate_live_control_config()
{
    bool ok = true;
    auto reject = [&](bool invalid, const char* message) {
        if (!invalid) return;
        LOGE("[config] invalid live-control configuration: %s", message);
        ok = false;
    };

    reject(HYBRID_TRACK_ENABLE != 0 && HYBRID_TRACK_ENABLE != 1,
           "HYBRID_TRACK_ENABLE must be 0 or 1");
    reject(TRACK_CONTINUOUS_LEASE_US < 250000 ||
               TRACK_CONTINUOUS_LEASE_US > 2000000,
           "TRACK_CONTINUOUS_LEASE_US must be in [250000,2000000]");
    reject(TRACK_CONTINUOUS_MIN_SPEED < 1 ||
               TRACK_CONTINUOUS_MIN_SPEED > 100,
           "TRACK_CONTINUOUS_MIN_SPEED must be in [1,100]");
    reject(TRACK_CONTINUOUS_MAX_SPEED < TRACK_CONTINUOUS_MIN_SPEED ||
               TRACK_CONTINUOUS_MAX_SPEED > 100,
           "TRACK_CONTINUOUS_MAX_SPEED must be >= MIN and <= 100");
    reject(!isfinite(TRACK_CONTINUOUS_SLOW_AREA) ||
               TRACK_CONTINUOUS_SLOW_AREA < TRACK_MIN_AREA ||
               TRACK_CONTINUOUS_SLOW_AREA >= TRACK_CONTINUOUS_STOP_AREA,
           "TRACK_CONTINUOUS_SLOW_AREA must be between TRACK_MIN_AREA and STOP_AREA");
    reject(TRACK_CONTINUOUS_SLOW_BOTTOM_Y < 0 ||
               TRACK_CONTINUOUS_SLOW_BOTTOM_Y >= TRACK_CONTINUOUS_STOP_BOTTOM_Y,
           "TRACK_CONTINUOUS_SLOW_BOTTOM_Y must be below STOP_BOTTOM_Y");
    reject(!isfinite(TRACK_CONTINUOUS_DECEL_EXPONENT) ||
               TRACK_CONTINUOUS_DECEL_EXPONENT < 0.2f ||
               TRACK_CONTINUOUS_DECEL_EXPONENT > 1.0f,
           "TRACK_CONTINUOUS_DECEL_EXPONENT must be in [0.2,1.0]");
    reject(TRACK_CONTINUOUS_MAX_OFFSET <= TRACK_CENTER_MARGIN ||
               TRACK_CONTINUOUS_MAX_OFFSET > FRAME_WIDTH / 2,
           "TRACK_CONTINUOUS_MAX_OFFSET must be above CENTER_MARGIN and at most half the frame width");
    reject(!isfinite(TRACK_CONTINUOUS_STOP_AREA) ||
               TRACK_CONTINUOUS_STOP_AREA <= TRACK_MIN_AREA ||
               TRACK_CONTINUOUS_STOP_AREA >= GRAB_AREA,
           "TRACK_CONTINUOUS_STOP_AREA must be between TRACK_MIN_AREA and GRAB_AREA");
    reject(TRACK_CONTINUOUS_STOP_BOTTOM_Y <= 0 ||
               TRACK_CONTINUOUS_STOP_BOTTOM_Y >= GRAB_BOTTOM_Y,
           "TRACK_CONTINUOUS_STOP_BOTTOM_Y must be below GRAB_BOTTOM_Y");
    reject(TRACK_BRAKE_SETTLE_US < 0 || TRACK_BRAKE_SETTLE_US > 500000,
           "TRACK_BRAKE_SETTLE_US must be in [0,500000]");
    reject(TRACK_BRAKE_DISCARD_FRAMES < 1 ||
               TRACK_BRAKE_DISCARD_FRAMES > 10,
           "TRACK_BRAKE_DISCARD_FRAMES must be in [1,10]");
    reject(TARGET_ACQUIRE_FRAMES < 1 || TARGET_ACQUIRE_FRAMES > 10,
           "TARGET_ACQUIRE_FRAMES must be in [1,10]");
    reject(TARGET_LOCK_LOST_FRAMES < 0 || TARGET_LOCK_LOST_FRAMES > 30,
           "TARGET_LOCK_LOST_FRAMES must be in [0,30]");
    reject(TARGET_LOCK_RADIUS_PX < 10 || TARGET_LOCK_RADIUS_PX > FRAME_WIDTH,
           "TARGET_LOCK_RADIUS_PX must be in [10,FRAME_WIDTH]");
    reject(TARGET_NEAR_LOCK_RADIUS_PX < 10 ||
               TARGET_NEAR_LOCK_RADIUS_PX > TARGET_LOCK_RADIUS_PX,
           "TARGET_NEAR_LOCK_RADIUS_PX must be in [10,TARGET_LOCK_RADIUS_PX]");
    reject(TARGET_AMBIGUITY_COST_MARGIN < 0 ||
               TARGET_AMBIGUITY_COST_MARGIN > FRAME_WIDTH * FRAME_WIDTH,
           "TARGET_AMBIGUITY_COST_MARGIN is out of range");
    reject(!isfinite(TARGET_FILTER_ALPHA) || TARGET_FILTER_ALPHA <= 0.0f ||
               TARGET_FILTER_ALPHA > 1.0f,
           "TARGET_FILTER_ALPHA must be in (0,1]");
    reject(CLOSE_TARGET_LOST_FRAMES < TARGET_LOCK_LOST_FRAMES ||
               CLOSE_TARGET_LOST_FRAMES > 30,
           "CLOSE_TARGET_LOST_FRAMES must be in [TARGET_LOCK_LOST_FRAMES,30]");
    reject(CLOSE_RECOVERY_HOLD_FRAMES < 1 ||
               CLOSE_RECOVERY_HOLD_FRAMES > CLOSE_TARGET_LOST_FRAMES,
           "CLOSE_RECOVERY_HOLD_FRAMES must be in [1,CLOSE_TARGET_LOST_FRAMES]");
    reject(CLOSE_RECOVERY_BACKOFF_SPEED < 1 ||
               CLOSE_RECOVERY_BACKOFF_SPEED > 30,
           "CLOSE_RECOVERY_BACKOFF_SPEED must be in [1,30]");
    reject(CLOSE_RECOVERY_BACKOFF_US < 10000 ||
               CLOSE_RECOVERY_BACKOFF_US > 150000,
           "CLOSE_RECOVERY_BACKOFF_US must be in [10000,150000]");
    reject(TRACK_CENTER_MARGIN < 0 ||
               TRACK_SOFT_MARGIN <= TRACK_CENTER_MARGIN,
           "TRACK_SOFT_MARGIN must be greater than TRACK_CENTER_MARGIN");
    reject(ACTION_CONF_THRESH < DETECT_CONF_THRESH ||
               ACTION_CONF_THRESH > 1.0f,
           "ACTION_CONF_THRESH must be >= DETECT_CONF_THRESH and <= 1");
    reject(FAR_FORWARD_PULSE_US < FORWARD_PULSE_US ||
               FAR_FORWARD_PULSE_US > 500000,
           "FAR_FORWARD_PULSE_US must be in [FORWARD_PULSE_US,500000]");
    reject(!isfinite(PULSE_STEER_KP) || PULSE_STEER_KP < 0.0f ||
               PULSE_STEER_KP > 1.0f,
           "PULSE_STEER_KP must be in [0,1]");
    reject(PULSE_STEER_MIN < 0 || PULSE_STEER_MAX < PULSE_STEER_MIN ||
               PULSE_STEER_MAX > CHASE_SPEED,
           "pulse steer bounds must satisfy 0 <= MIN <= MAX <= CHASE_SPEED");
    reject(PULSE_TURN_SPEED < CLOSE_ALIGN_SPEED || PULSE_TURN_SPEED > 100,
           "PULSE_TURN_SPEED must be in [CLOSE_ALIGN_SPEED,100]");
    reject(GRAB_CONFIRM_THRESHOLD < 2 || GRAB_CONFIRM_THRESHOLD > 10,
           "GRAB_CONFIRM_THRESHOLD must be in [2,10]");
    reject(PULSE_APPROACH_SPEED < 1 || PULSE_APPROACH_SPEED > CHASE_SPEED,
           "PULSE_APPROACH_SPEED must be in [1,CHASE_SPEED]");
    reject(PULSE_APPROACH_US < 10000 || PULSE_APPROACH_US > 100000,
           "PULSE_APPROACH_US must be in [10000,100000]");
    reject(BUCKET_NEAR_APPROACH_SPEED < 1 ||
               BUCKET_NEAR_APPROACH_SPEED > BUCKET_APPROACH_SPEED,
           "BUCKET_NEAR_APPROACH_SPEED must be in [1,BUCKET_APPROACH_SPEED]");
    reject(BUCKET_NEAR_APPROACH_PULSE_US < 10000 ||
               BUCKET_NEAR_APPROACH_PULSE_US > BUCKET_APPROACH_PULSE_US,
           "BUCKET_NEAR_APPROACH_PULSE_US must be in [10000,BUCKET_APPROACH_PULSE_US]");

    return ok;
}

// ── State machine ─────────────────────────────────────────────────────────────
enum RobotStatus {
    STATUS_SEARCH,
    STATUS_TRACK,
    STATUS_PRE_GRAB,
    STATUS_GRAB,
    STATUS_RECOVER,
    STATUS_FIND_BUCKET,
    STATUS_APPROACH_BUCKET,
    STATUS_FINAL_APPROACH_BUCKET,
    STATUS_PUT,
    STATUS_BACK_OFF,
};

static const char* status_name(RobotStatus s) {
    switch (s) {
    case STATUS_SEARCH:   return "search";
    case STATUS_TRACK:    return "track";
    case STATUS_PRE_GRAB: return "pre_grab";
    case STATUS_GRAB:     return "grab";
    case STATUS_RECOVER:  return "recover";
    case STATUS_FIND_BUCKET:     return "find_bucket";
    case STATUS_APPROACH_BUCKET: return "approach_bucket";
    case STATUS_FINAL_APPROACH_BUCKET: return "final_approach_bucket";
    case STATUS_PUT:             return "put";
    case STATUS_BACK_OFF:        return "back_off";
    }
    return "unknown";
}

struct RobotState {
    RobotStatus status           = STATUS_SEARCH;
    float       area_ratio       = 0;
    int         ball_cx          = 0;
    int         grab_confirm_count = 0;
    int         no_ball_count    = 0;
    int         search_step_count = 0;
    // The ZP10S interface has no gripper force/position feedback.  This is a
    // deliberately explicit *weak* carrying state: a successful pick command
    // permits the delivery phase, while later hardware feedback can replace it
    // with a real grasp confirmation without changing the task state machine.
    bool        carrying_ball    = false;
    int         bucket_confirm_count = 0;
    int         no_bucket_count  = 0;

    bool        ball_target_locked = false;
    int         ball_target_miss_count = 0;
    int         ball_target_acquire_count = 0;
    float       ball_target_x = 0.0f;
    float       ball_target_y = 0.0f;
    float       ball_target_w = 0.0f;
    float       ball_target_h = 0.0f;
    bool        pulse_approach_latched = false;
    TargetContinuityState pulse_target_continuity;

    void reset_ball_target()
    {
        ball_target_locked = false;
        ball_target_miss_count = 0;
        ball_target_acquire_count = 0;
        ball_target_x = ball_target_y = 0.0f;
        ball_target_w = ball_target_h = 0.0f;
        pulse_approach_latched = false;
        reset_target_continuity(pulse_target_continuity);
    }
};

struct BallSelection {
    int index = -1;
    bool ready = false;
    bool lock_held_without_match = false;
    bool ambiguous_match = false;
    bool close_target_missing = false;
    int close_target_miss_count = 0;
};

static float detection_area_ratio(const detection& det)
{
    return (det.bbox.w * det.bbox.h) /
           static_cast<float>(FRAME_WIDTH * FRAME_HEIGHT);
}

static bool valid_track_detection(const detection& det)
{
    return det.score >= TRACK_CONF_THRESH &&
           detection_area_ratio(det) >= TRACK_MIN_AREA;
}

static float squared_distance(float ax, float ay, float bx, float by)
{
    const float dx = ax - bx;
    const float dy = ay - by;
    return dx * dx + dy * dy;
}

static void update_locked_ball_filter(RobotState& robot, const detection& det,
                                      bool initialize)
{
    const float alpha = initialize
                            ? 1.0f
                            : std::max(0.05f, std::min(1.0f, TARGET_FILTER_ALPHA));
    const float keep = 1.0f - alpha;
    robot.ball_target_x = alpha * det.bbox.x + keep * robot.ball_target_x;
    robot.ball_target_y = alpha * det.bbox.y + keep * robot.ball_target_y;
    robot.ball_target_w = alpha * det.bbox.w + keep * robot.ball_target_w;
    robot.ball_target_h = alpha * det.bbox.h + keep * robot.ball_target_h;
}

struct TargetMatch {
    int best = -1;
    float best_cost = 1e30f;
    float second_cost = 1e30f;

    bool ambiguous() const
    {
        return best >= 0 &&
               second_cost - best_cost <= TARGET_AMBIGUITY_COST_MARGIN;
    }
};

static bool locked_target_is_near(const RobotState& robot)
{
    const float area = (robot.ball_target_w * robot.ball_target_h) /
                       static_cast<float>(FRAME_WIDTH * FRAME_HEIGHT);
    const float bottom = robot.ball_target_y + robot.ball_target_h * 0.5f;
    return robot.pulse_approach_latched ||
           robot.status == STATUS_PRE_GRAB ||
           area >= TRACK_CONTINUOUS_STOP_AREA * 0.75f ||
           bottom >= TRACK_CONTINUOUS_STOP_BOTTOM_Y - 40;
}

static TargetMatch find_target_match(const RobotState& robot,
                                     const std::vector<detection>& dets,
                                     bool near_gate)
{
    TargetMatch match;
    const int radius = near_gate ? TARGET_NEAR_LOCK_RADIUS_PX
                                 : TARGET_LOCK_RADIUS_PX;
    const float radius_sq = static_cast<float>(radius) * radius;
    const float previous_area = std::max(
        1.0f, robot.ball_target_w * robot.ball_target_h);
    // Pulses can make the close box grow or shift substantially between two
    // ~200 ms inference decisions. Keep far association selective, but allow
    // the already-locked close ball to change scale without being declared
    // lost and handed to the global search state.
    const float min_area_ratio = near_gate ? 0.40f : 0.50f;
    const float max_area_ratio = near_gate ? 3.00f : 2.25f;

    for (int i = 0; i < static_cast<int>(dets.size()); ++i) {
        if (!valid_track_detection(dets[i])) continue;
        const float distance_sq = squared_distance(
            dets[i].bbox.x, dets[i].bbox.y,
            robot.ball_target_x, robot.ball_target_y);
        const float area = std::max(1.0f,
            dets[i].bbox.w * dets[i].bbox.h);
        const float area_ratio = area / previous_area;
        if (distance_sq > radius_sq || area_ratio < min_area_ratio ||
            area_ratio > max_area_ratio) {
            continue;
        }

        const float size_cost = fabsf(logf(area_ratio)) * 2500.0f;
        const float cost = distance_sq + size_cost;
        if (cost < match.best_cost) {
            match.second_cost = match.best_cost;
            match.best_cost = cost;
            match.best = i;
        } else if (cost < match.second_cost) {
            match.second_cost = cost;
        }
    }
    return match;
}

static BallSelection select_locked_ball(RobotState& robot,
                                        const std::vector<detection>& dets)
{
    BallSelection selection;
    int best = -1;

    if (robot.ball_target_locked) {
        const bool near_gate = locked_target_is_near(robot);
        const TargetMatch match = find_target_match(robot, dets, near_gate);
        if (match.best >= 0 && !match.ambiguous()) {
            robot.ball_target_miss_count = 0;
            update_locked_ball_filter(robot, dets[match.best], false);
            selection.index = match.best;
            selection.ready = true;
            return selection;
        }

        if (match.ambiguous()) {
            selection.ambiguous_match = true;
            LOGW("[TARGET] ambiguous locked match; holding chassis best=%.0f second=%.0f near=%d",
                 match.best_cost, match.second_cost, near_gate ? 1 : 0);
        }
        robot.ball_target_miss_count++;
        const int lost_limit = near_gate
                                   ? CLOSE_TARGET_LOST_FRAMES
                                   : TARGET_LOCK_LOST_FRAMES;
        selection.close_target_missing = near_gate;
        selection.close_target_miss_count =
            near_gate ? robot.ball_target_miss_count : 0;
        if (robot.ball_target_miss_count <= lost_limit) {
            selection.lock_held_without_match = true;
            return selection;
        }
        LOGI("[TARGET] %s lock released after %d unmatched/ambiguous frame(s)",
             near_gate ? "close" : "far",
             robot.ball_target_miss_count);
        robot.reset_ball_target();
        // Never select a replacement ball in the same frame that released a
        // lock. The chassis remains stopped and acquisition restarts from a
        // later stationary frame.
        return selection;
    }

    // Start with the nearest-looking valid ball (largest image area). During
    // the acquisition window, however, associate against the provisional
    // target instead of re-running "largest wins" every frame; two nearby
    // balls must not be accidentally counted as two confirmations of one.
    bool matched_provisional = false;
    if (robot.ball_target_acquire_count > 0) {
        const TargetMatch match = find_target_match(robot, dets, false);
        if (match.ambiguous()) {
            robot.ball_target_acquire_count = 0;
            selection.ambiguous_match = true;
            LOGW("[TARGET] ambiguous provisional match; restarting stationary acquisition");
            return selection;
        }
        if (match.best >= 0) {
            best = match.best;
            matched_provisional = true;
        }
    }

    if (best < 0) {
        if (robot.ball_target_acquire_count > 0 && !matched_provisional) {
            robot.ball_target_acquire_count = 0;
        }
        for (int i = 0; i < static_cast<int>(dets.size()); ++i) {
            if (!valid_track_detection(dets[i])) continue;
            if (best < 0 || dets[i].bbox.w * dets[i].bbox.h >
                            dets[best].bbox.w * dets[best].bbox.h) {
                best = i;
            }
        }
    }
    if (best < 0) return selection;

    if (robot.ball_target_acquire_count == 0) {
        robot.ball_target_acquire_count = 1;
        update_locked_ball_filter(robot, dets[best], true);
    } else {
        robot.ball_target_acquire_count++;
        update_locked_ball_filter(robot, dets[best], false);
    }

    selection.index = best;
    if (robot.ball_target_acquire_count >= std::max(1, TARGET_ACQUIRE_FRAMES)) {
        robot.ball_target_locked = true;
        robot.ball_target_miss_count = 0;
        selection.ready = true;
        LOGI("[TARGET] lock acquired cx=%.0f cy=%.0f frames=%d",
             robot.ball_target_x, robot.ball_target_y,
             robot.ball_target_acquire_count);
    }
    return selection;
}

struct ContinuousTrackCommand {
    int left = 0;
    int right = 0;
    float slowdown_progress = 0.0f;
    const char* action = "continuous_forward";
};

static float normalized_control_progress(float value,
                                         float slow_start,
                                         float stop_value)
{
    const float span = std::max(0.001f, stop_value - slow_start);
    return std::max(0.0f, std::min(1.0f,
        (value - slow_start) / span));
}

static ContinuousTrackCommand compute_continuous_track_command(
    float filtered_area, int filtered_bottom_y,
    float raw_area, int raw_bottom_y,
    int track_offset)
{
    ContinuousTrackCommand command;
    const float area_progress = std::max(
        normalized_control_progress(
            filtered_area, TRACK_CONTINUOUS_SLOW_AREA,
            TRACK_CONTINUOUS_STOP_AREA),
        normalized_control_progress(
            raw_area, TRACK_CONTINUOUS_SLOW_AREA,
            TRACK_CONTINUOUS_STOP_AREA));
    const float bottom_progress = std::max(
        normalized_control_progress(
            static_cast<float>(filtered_bottom_y),
            static_cast<float>(TRACK_CONTINUOUS_SLOW_BOTTOM_Y),
            static_cast<float>(TRACK_CONTINUOUS_STOP_BOTTOM_Y)),
        normalized_control_progress(
            static_cast<float>(raw_bottom_y),
            static_cast<float>(TRACK_CONTINUOUS_SLOW_BOTTOM_Y),
            static_cast<float>(TRACK_CONTINUOUS_STOP_BOTTOM_Y)));
    const float distance_progress = std::max(area_progress, bottom_progress);
    command.slowdown_progress = powf(
        distance_progress, TRACK_CONTINUOUS_DECEL_EXPONENT);
    int base_speed = static_cast<int>(
        TRACK_CONTINUOUS_MAX_SPEED -
        (TRACK_CONTINUOUS_MAX_SPEED - TRACK_CONTINUOUS_MIN_SPEED) *
        command.slowdown_progress);
    base_speed = std::max(TRACK_CONTINUOUS_MIN_SPEED,
                          std::min(TRACK_CONTINUOUS_MAX_SPEED, base_speed));
    command.left = base_speed;
    command.right = base_speed;

    const int abs_track_offset = abs(track_offset);
    if (abs_track_offset > TRACK_CONTINUOUS_MAX_OFFSET) {
        // Large heading errors are deliberately excluded from continuous
        // control. Returning a zero command makes this helper fail safe even
        // if a future call site forgets the continuous-zone gate.
        command.left = 0;
        command.right = 0;
        command.action = "continuous_rejected_offset";
        return command;
    }
    if (abs_track_offset > TRACK_CENTER_MARGIN) {
        int steer = static_cast<int>(fabsf(TRACK_STEER_KP * track_offset));
        steer = std::max(TRACK_STEER_MIN,
                         std::min(TRACK_STEER_MAX, steer));
        // Reduce the wheel-to-wheel delta together with forward speed. Near
        // the boundary an arc must not keep one wheel at a far-range command.
        steer = std::max(2, static_cast<int>(
            steer * (1.0f - 0.5f * command.slowdown_progress)));
        if (track_offset < 0) {
            command.left = base_speed - steer;
            command.right = base_speed + steer;
            command.action = "continuous_arc_left";
        } else {
            command.left = base_speed + steer;
            command.right = base_speed - steer;
            command.action = "continuous_arc_right";
        }
    }

    const int command_limit = std::max(1,
        std::min(100, TRACK_CONTINUOUS_MAX_SPEED));
    command.left = std::max(-command_limit,
                            std::min(command_limit, command.left));
    command.right = std::max(-command_limit,
                             std::min(command_limit, command.right));
    return command;
}

static bool continuous_distance_allowed(float filtered_area,
                                        int filtered_bottom_y,
                                        float raw_area,
                                        int raw_bottom_y)
{
    // Either the filtered track or the current raw observation may terminate
    // continuous motion. This prevents smoothing from hiding a newly-close
    // ball for one extra ~200 ms inference period.
    return filtered_area < TRACK_CONTINUOUS_STOP_AREA &&
           filtered_bottom_y < TRACK_CONTINUOUS_STOP_BOTTOM_Y &&
           raw_area < TRACK_CONTINUOUS_STOP_AREA &&
           raw_bottom_y < TRACK_CONTINUOUS_STOP_BOTTOM_Y;
}

static bool continuous_tracking_allowed(float filtered_area,
                                        int filtered_bottom_y,
                                        float raw_area,
                                        int raw_bottom_y,
                                        int track_offset)
{
    return abs(track_offset) <= TRACK_CONTINUOUS_MAX_OFFSET &&
           continuous_distance_allowed(filtered_area, filtered_bottom_y,
                                       raw_area, raw_bottom_y);
}

enum BucketColor {
    BUCKET_COLOR_NONE,
    BUCKET_COLOR_BLACK,
    BUCKET_COLOR_RED,
};

struct BucketTarget {
    bool found = false;
    BucketColor color = BUCKET_COLOR_NONE;
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    int area = 0;

    int cx() const { return x + w / 2; }
    int size() const { return std::min(w, h); }
};

static const char* bucket_color_name(BucketColor color)
{
    switch (color) {
    case BUCKET_COLOR_BLACK: return "black";
    case BUCKET_COLOR_RED:   return "red";
    default:                 return "none";
    }
}

// Convert one RGB pixel to OpenCV-compatible HSV ranges: hue 0..180,
// saturation/value 0..255.  The decoded camera image is already RGB.
static void rgb_to_hsv(uint8_t r, uint8_t g, uint8_t b,
                       int* hue, int* saturation, int* value)
{
    const int maxc = std::max(static_cast<int>(r),
                              std::max(static_cast<int>(g), static_cast<int>(b)));
    const int minc = std::min(static_cast<int>(r),
                              std::min(static_cast<int>(g), static_cast<int>(b)));
    const int delta = maxc - minc;
    *value = maxc;
    *saturation = maxc == 0 ? 0 : (255 * delta) / maxc;
    if (delta == 0) {
        *hue = 0;
        return;
    }

    int h = 0;
    if (maxc == r) {
        h = 30 * (static_cast<int>(g) - static_cast<int>(b)) / delta;
    } else if (maxc == g) {
        h = 60 + 30 * (static_cast<int>(b) - static_cast<int>(r)) / delta;
    } else {
        h = 120 + 30 * (static_cast<int>(r) - static_cast<int>(g)) / delta;
    }
    if (h < 0) h += 180;
    *hue = h;
}

static bool bucket_pixel_matches(const uint8_t* rgb, BucketColor color)
{
    int h = 0, s = 0, v = 0;
    rgb_to_hsv(rgb[0], rgb[1], rgb[2], &h, &s, &v);
    if (color == BUCKET_COLOR_RED) {
        return s >= 160 && v >= 120 && (h <= 12 || h >= 170);
    }
    // Do not require low saturation here: a black painted bucket can pick up
    // coloured reflections.  Shape, fill ratio, and component area below
    // reject most dark floor/shadow fragments.
    return v <= 75;
}

static BucketTarget find_bucket_component(const uint8_t* rgb,
                                          int image_w, int image_h,
                                          int pad_x, int pad_y,
                                          float scale,
                                          int source_w, int source_h,
                                          BucketColor color)
{
    BucketTarget best;
    if (!rgb || scale <= 0.0f) return best;

    const int roi_left = std::max(0, pad_x);
    const int roi_top = std::max(0, pad_y);
    const int roi_right = std::min(image_w, pad_x + static_cast<int>(source_w * scale + 0.5f));
    const int roi_bottom = std::min(image_h, pad_y + static_cast<int>(source_h * scale + 0.5f));
    if (roi_right <= roi_left || roi_bottom <= roi_top) return best;

    std::vector<uint8_t> visited(static_cast<size_t>(image_w) * image_h, 0);
    std::vector<int> queue;
    queue.reserve(4096);
    const float inv_scale = 1.0f / scale;

    for (int y = roi_top; y < roi_bottom; ++y) {
        for (int x = roi_left; x < roi_right; ++x) {
            const int start = y * image_w + x;
            if (visited[start]) continue;
            visited[start] = 1;
            if (!bucket_pixel_matches(rgb + static_cast<size_t>(start) * 3, color)) continue;

            queue.clear();
            queue.push_back(start);
            int min_x = x, max_x = x, min_y = y, max_y = y;
            int pixels = 0;
            for (size_t cursor = 0; cursor < queue.size(); ++cursor) {
                const int current = queue[cursor];
                const int cy = current / image_w;
                const int cx = current - cy * image_w;
                ++pixels;
                min_x = std::min(min_x, cx);
                max_x = std::max(max_x, cx);
                min_y = std::min(min_y, cy);
                max_y = std::max(max_y, cy);

                for (int dy = -1; dy <= 1; ++dy) {
                    const int ny = cy + dy;
                    if (ny < roi_top || ny >= roi_bottom) continue;
                    for (int dx = -1; dx <= 1; ++dx) {
                        if (dx == 0 && dy == 0) continue;
                        const int nx = cx + dx;
                        if (nx < roi_left || nx >= roi_right) continue;
                        const int next = ny * image_w + nx;
                        if (visited[next]) continue;
                        visited[next] = 1;
                        if (bucket_pixel_matches(rgb + static_cast<size_t>(next) * 3, color)) {
                            queue.push_back(next);
                        }
                    }
                }
            }

            const int source_x = static_cast<int>((min_x - pad_x) * inv_scale + 0.5f);
            const int source_y = static_cast<int>((min_y - pad_y) * inv_scale + 0.5f);
            const int source_w_box = static_cast<int>((max_x - min_x + 1) * inv_scale + 0.5f);
            const int source_h_box = static_cast<int>((max_y - min_y + 1) * inv_scale + 0.5f);
            const int source_area = static_cast<int>(pixels * inv_scale * inv_scale + 0.5f);
            if (source_w_box <= 0 || source_h_box <= 0 || source_area < BUCKET_MIN_AREA) continue;

            // A dark floor or a fully underexposed frame can otherwise become
            // one enormous "black bucket" component.  A real delivery bucket
            // should never cover most of the camera image before we have even
            // reached the delivery pose.
            if (color == BUCKET_COLOR_BLACK &&
                source_area > source_w * source_h * 45 / 100) continue;

            const float aspect = static_cast<float>(source_w_box) / source_h_box;
            const float fill_ratio = static_cast<float>(source_area) /
                                     static_cast<float>(source_w_box * source_h_box);
            // The reference bucket detector prefers a reasonably solid,
            // rectangular region.  Keep the aspect range broad because bucket
            // orientation differs between the supplied platform and ours.
            if (aspect < 0.45f || aspect > 4.0f || fill_ratio < 0.30f) continue;

            const bool better = !best.found || fill_ratio >
                    static_cast<float>(best.area) / std::max(1, best.w * best.h) ||
                    (fill_ratio == static_cast<float>(best.area) /
                                   std::max(1, best.w * best.h) && source_area > best.area);
            if (better) {
                best.found = true;
                best.color = color;
                best.x = std::max(0, std::min(source_w - 1, source_x));
                best.y = std::max(0, std::min(source_h - 1, source_y));
                best.w = std::min(source_w - best.x, source_w_box);
                best.h = std::min(source_h - best.y, source_h_box);
                best.area = source_area;
            }
        }
    }
    return best;
}

static BucketTarget detect_delivery_bucket(const uint8_t* rgb,
                                           int image_w, int image_h,
                                           int pad_x, int pad_y, float scale)
{
    // Preserve the supplied Linux program's preference order: black bucket,
    // then red bucket.  The first reliable component wins deliberately; a
    // later multi-target policy can be introduced without changing the state
    // machine or the ball model.
    if (BUCKET_ENABLE_BLACK) {
        BucketTarget black = find_bucket_component(rgb, image_w, image_h,
                                                    pad_x, pad_y, scale,
                                                    FRAME_WIDTH, FRAME_HEIGHT,
                                                    BUCKET_COLOR_BLACK);
        if (black.found) return black;
    }
    if (BUCKET_ENABLE_RED) {
        return find_bucket_component(rgb, image_w, image_h,
                                     pad_x, pad_y, scale,
                                     FRAME_WIDTH, FRAME_HEIGHT,
                                     BUCKET_COLOR_RED);
    }
    return BucketTarget{};
}

static void handle_no_valid_target(RobotState& robot,
                                   Motor& motor,
                                   LiveDriveTrace& trace,
                                   LiveDriveObservation observation,
                                   const char* reason,
                                   bool preserve_target_lock = false,
                                   bool close_target_missing = false,
                                   int close_target_miss_count = 0,
                                   bool close_target_ambiguous = false)
{
    const bool had_active_target =
        robot.status == STATUS_TRACK || robot.status == STATUS_PRE_GRAB;
    const bool first_locked_miss =
        preserve_target_lock && robot.ball_target_miss_count <= 1;
    robot.grab_confirm_count = 0;
    reset_target_continuity(robot.pulse_target_continuity);
    robot.no_ball_count++;

    // A close ball can disappear below the camera or produce a bbox jump
    // after a forward pulse. Turning here is the wrong recovery: it abandons
    // the ball at the gripper and eventually locks a different far ball.
    // Recheck while stopped, then use a tiny reverse pulse to restore the
    // original ball to view. Only after the bounded recovery window expires
    // may the ordinary global search run on a later frame.
    if (close_target_missing) {
        robot.status = STATUS_RECOVER;
        robot.search_step_count = 0;
        observation.state_after = status_name(robot.status);

        if (trace.continuous_active()) {
            trace.run_brake_settle(motor, observation,
                                   "close_target_missing_brake",
                                   TRACK_BRAKE_SETTLE_US);
            return;
        }

        const CloseTargetRecoveryAction recovery =
            plan_close_target_recovery(
                close_target_miss_count,
                CLOSE_TARGET_LOST_FRAMES,
                CLOSE_RECOVERY_HOLD_FRAMES,
                close_target_ambiguous);
        if (recovery == CloseTargetRecoveryAction::Backoff) {
            LOGW("[CLOSE_RECOVER] %s miss=%d/%d; reverse speed=%d pulse=%dms",
                 reason, close_target_miss_count,
                 CLOSE_TARGET_LOST_FRAMES,
                 CLOSE_RECOVERY_BACKOFF_SPEED,
                 CLOSE_RECOVERY_BACKOFF_US / 1000);
            trace.run_pulse(motor, observation, "close_recover_backoff",
                            -CLOSE_RECOVERY_BACKOFF_SPEED,
                            -CLOSE_RECOVERY_BACKOFF_SPEED,
                            CLOSE_RECOVERY_BACKOFF_US);
        } else {
            LOGD("[CLOSE_RECOVER] %s miss=%d/%d; motors held%s",
                 reason, close_target_miss_count,
                 CLOSE_TARGET_LOST_FRAMES,
                 recovery == CloseTargetRecoveryAction::Exhausted
                     ? "; recovery exhausted"
                     : "");
            trace.run_stop(
                motor, observation,
                recovery == CloseTargetRecoveryAction::Exhausted
                    ? "close_recovery_exhausted_hold"
                    : "close_target_recheck_hold");
        }
        return;
    }

    robot.status = STATUS_SEARCH;
    observation.state_after = status_name(robot.status);

    // Preserve our stronger multi-ball identity lock, but use the proven
    // aggressiveplus search cadence after one stationary fresh-frame check.
    // A continuous command is always synchronously braked before any search
    // pulse is allowed.
    if (trace.continuous_active()) {
        trace.run_brake_settle(motor, observation,
                               "missing_target_brake",
                               TRACK_BRAKE_SETTLE_US);
        return;
    }
    if (LOST_HOLD_FRAMES > 0 &&
        (had_active_target || first_locked_miss) &&
        robot.search_step_count == 0) {
        LOGD("[SEARCH] %s; one fresh-frame hold before active search",
             reason);
        trace.run_stop(motor, observation, "search_hold");
        return;
    }

    const int search_frame = ++robot.search_step_count;
    const int search_pulse_us =
        plan_progressive_search_pulse(SEARCH_PULSE_US, search_frame);
    // 没球时单向分步脉冲转圈搜索：
    //   - 不左右来回摆头；
    //   - 也不持续猛转；
    //   - 每帧只给一个有界左转脉冲，停车后下一帧再看有没有重新看到球；
    //   - 检测到有效球后 no_ball_count 清零，后续由 TRACK/PRE_GRAB 短脉冲微调。
    if (search_frame == 1 || search_frame % 5 == 0) {
        LOGI("[SEARCH] %s; pulsed left sweep frame=%d speed=%d pulse=%dms",
             reason, search_frame, SEARCH_SPEED, search_pulse_us / 1000);
    } else {
        LOGD("[SEARCH] %s; pulsed left sweep frame=%d", reason, search_frame);
    }
    trace.run_pulse(motor, observation, "search_left",
                    -SEARCH_SPEED, SEARCH_SPEED, search_pulse_us);
}

// Execute the carrying-ball half of the task loop.  This deliberately does
// not call RKNN: tennis.rknn has one class (ball), while the delivery bucket is
// detected directly from the decoded RGB frame using the supplied project's
// HSV/shape strategy.
static void handle_bucket_target(RobotState& robot,
                                 const uint8_t* rgb,
                                 int image_w, int image_h,
                                 int pad_x, int pad_y, float scale,
                                 Motor& motor,
                                 ArmController& arm,
                                 UvcCapture& capture,
                                 LiveDriveTrace& trace,
                                 LiveDriveObservation observation)
{
    const BucketTarget bucket = detect_delivery_bucket(rgb, image_w, image_h,
                                                         pad_x, pad_y, scale);
    if (!bucket.found) {
        robot.status = STATUS_FIND_BUCKET;
        robot.bucket_confirm_count = 0;
        robot.no_bucket_count++;
        observation.state_after = status_name(robot.status);
        if (robot.no_bucket_count == 1 || robot.no_bucket_count % 5 == 0) {
            LOGI("[BUCKET] not visible; searching step=%d speed=%d pulse=%dms",
                 robot.no_bucket_count, BUCKET_SEARCH_SPEED,
                 BUCKET_SEARCH_PULSE_US / 1000);
        }
        trace.run_pulse(motor, observation, "bucket_search_left",
                        -BUCKET_SEARCH_SPEED, BUCKET_SEARCH_SPEED,
                        BUCKET_SEARCH_PULSE_US);
        return;
    }

    robot.no_bucket_count = 0;
    const int offset = bucket.cx() - FRAME_WIDTH / 2;
    const int size = bucket.size();
    LOGD("[BUCKET] color=%s box=%d,%d %dx%d area=%d cx=%d size=%d offset=%d",
         bucket_color_name(bucket.color), bucket.x, bucket.y, bucket.w, bucket.h,
         bucket.area, bucket.cx(), size, offset);

    if (abs(offset) > BUCKET_CENTER_MARGIN) {
        robot.status = STATUS_APPROACH_BUCKET;
        robot.bucket_confirm_count = 0;
        observation.state_after = status_name(robot.status);
        if (offset < 0) {
            trace.run_pulse(motor, observation, "bucket_align_left",
                            -BUCKET_ALIGN_SPEED, BUCKET_ALIGN_SPEED,
                            BUCKET_ALIGN_PULSE_US);
        } else {
            trace.run_pulse(motor, observation, "bucket_align_right",
                            BUCKET_ALIGN_SPEED, -BUCKET_ALIGN_SPEED,
                            BUCKET_ALIGN_PULSE_US);
        }
        return;
    }

    if (size < BUCKET_TARGET_SIZE - BUCKET_SIZE_TOLERANCE) {
        robot.status = STATUS_APPROACH_BUCKET;
        robot.bucket_confirm_count = 0;
        observation.state_after = status_name(robot.status);
        const MotionPulsePlan approach = plan_bucket_approach(
            size, BUCKET_TARGET_SIZE, BUCKET_SIZE_TOLERANCE,
            BUCKET_APPROACH_SPEED, BUCKET_APPROACH_PULSE_US,
            BUCKET_NEAR_APPROACH_SPEED, BUCKET_NEAR_APPROACH_PULSE_US);
        LOGD("[BUCKET] forward size=%d boundary=%d speed=%d pulse=%dms",
             size, BUCKET_TARGET_SIZE - BUCKET_SIZE_TOLERANCE,
             approach.left_speed, approach.pulse_us / 1000);
        trace.run_pulse(motor, observation, "bucket_forward",
                        approach.left_speed, approach.right_speed,
                        approach.pulse_us);
        return;
    }

    if (size > BUCKET_TARGET_SIZE + BUCKET_SIZE_TOLERANCE) {
        robot.status = STATUS_APPROACH_BUCKET;
        robot.bucket_confirm_count = 0;
        observation.state_after = status_name(robot.status);
        trace.run_pulse(motor, observation, "bucket_back_adjust",
                        -BUCKET_ALIGN_SPEED, -BUCKET_ALIGN_SPEED,
                        BUCKET_ALIGN_PULSE_US);
        return;
    }

    robot.status = STATUS_APPROACH_BUCKET;
    observation.state_after = status_name(robot.status);
    ++robot.bucket_confirm_count;
    LOGD("[BUCKET] delivery pose confirm %d/%d color=%s size=%d offset=%d",
         robot.bucket_confirm_count, BUCKET_CONFIRM_THRESHOLD,
         bucket_color_name(bucket.color), size, offset);
    trace.run_stop(motor, observation, "bucket_delivery_hold");
    if (trace.stop_requested() || robot.bucket_confirm_count < BUCKET_CONFIRM_THRESHOLD) return;

    // Four centred, size-stable frames are already the robust visual gate for
    // delivery. Do not add a red-area coverage threshold here: UVC exposure,
    // compression and frame cadence differ between Linux and Starry and would
    // otherwise make this final action intermittent. After this point, run a
    // single calibrated nudge and put without requiring another camera frame.
    if (bucket.color == BUCKET_COLOR_RED) {
        robot.status = STATUS_FINAL_APPROACH_BUCKET;
        observation.state_after = status_name(robot.status);
        LOGI("[BUCKET] stable red delivery pose; final forward nudge speed=%d pulse=%dms",
             BUCKET_FINAL_SPEED, BUCKET_FINAL_PULSE_US / 1000);
        trace.run_pulse(motor, observation, "bucket_final_forward",
                        BUCKET_FINAL_SPEED, BUCKET_FINAL_SPEED,
                        BUCKET_FINAL_PULSE_US);
        if (trace.stop_requested()) return;
    }

    robot.status = STATUS_PUT;
    observation.state_after = status_name(robot.status);
    trace.run_stop(motor, observation, "put_hold");
    if (trace.stop_requested()) return;

    // This is a weak delivery confirmation for the same reason as the weak
    // carrying state: the current arm driver reports command success, not a
    // gripper load or joint feedback measurement.
    const bool put_ok = arm.is_connected() && arm.put();
    LOGI("[PUT] delivery command %s (weak confirmation)",
         put_ok ? "completed" : "failed");
    if (!put_ok) {
        robot.status = STATUS_FIND_BUCKET;
        robot.bucket_confirm_count = 0;
        return;
    }

    // `put()` already finishes at LIFT_*, the raised carrying pose.  Preserve
    // it for the next search cycle: returning to origin here would lower the
    // arm and make a tall bucket unreachable on the following delivery.
    LOGI("[PUT] arm remains in raised carry pose");
    capture.discardMotionFrames();

    robot.status = STATUS_BACK_OFF;
    robot.bucket_confirm_count = 0;
    observation.state_after = status_name(robot.status);
    trace.run_pulse(motor, observation, "bucket_back_off",
                    -BUCKET_BACK_OFF_SPEED, -BUCKET_BACK_OFF_SPEED,
                    BUCKET_BACK_OFF_PULSE_US);
    if (trace.stop_requested()) return;

    capture.discardMotionFrames();
    robot.carrying_ball = false;
    robot.status = STATUS_SEARCH;
    robot.no_ball_count = LOST_HOLD_FRAMES;
    robot.search_step_count = 0;
    robot.reset_ball_target();
    LOGI("[TASK] delivery complete; returning to ball search");
}

static LiveLoopControlConfig make_live_loop_control_config()
{
    LiveLoopControlConfig cfg;
    cfg.frame_width = FRAME_WIDTH;
    cfg.frame_height = FRAME_HEIGHT;
    cfg.camera_to_gripper_offset_px = CAMERA_TO_GRIPPER_OFFSET_PX;
    cfg.grab_area = GRAB_AREA;
    cfg.grab_bottom_y = GRAB_BOTTOM_Y;
    cfg.track_conf_thresh = TRACK_CONF_THRESH;
    cfg.action_conf_thresh = ACTION_CONF_THRESH;
    cfg.track_min_area = TRACK_MIN_AREA;
    cfg.track_center_margin = TRACK_CENTER_MARGIN;
    cfg.track_soft_margin = TRACK_SOFT_MARGIN;
    cfg.grab_center_margin = GRAB_CENTER_MARGIN;
    cfg.chase_speed = CHASE_SPEED;
    cfg.forward_pulse_us = FORWARD_PULSE_US;
    cfg.turn_speed = TURN_SPEED;
    cfg.turn_pulse_min_us = TURN_PULSE_MIN;
    cfg.turn_pulse_max_us = TURN_PULSE_MAX;
    cfg.k_turn_pulse = K_TURN_PULSE;
    cfg.search_speed = SEARCH_SPEED;
    cfg.search_pulse_us = SEARCH_PULSE_US;
    cfg.close_align_speed = CLOSE_ALIGN_SPEED;
    cfg.close_align_pulse_us = CLOSE_ALIGN_PULSE_US;
    cfg.grab_confirm_threshold = GRAB_CONFIRM_THRESHOLD;
    cfg.startup_warmup_frames = STARTUP_WARMUP_FRAMES;
    cfg.lost_hold_frames = LOST_HOLD_FRAMES;
    cfg.no_ball_sleep_us = NO_BALL_SLEEP_US;
    cfg.post_grab_pause_us = POST_GRAB_PAUSE_US;
    cfg.grab_left_turn_count = GRAB_LEFT_TURN_COUNT;
    cfg.grab_left_turn_speed = GRAB_LEFT_TURN_SPEED;
    cfg.grab_left_turn_us = GRAB_LEFT_TURN_US;
    return cfg;
}

// ── Globals for signal handler ────────────────────────────────────────────────
static Motor*      g_motor   = nullptr;
static ArmController* g_arm  = nullptr;
static UvcCapture* g_capture = nullptr;
static rknn_app_context_t* g_rknn_ctx = nullptr;
static LiveDriveTrace* g_live_trace = nullptr;
static volatile sig_atomic_t g_exit_requested = 0;

static void cleanup_and_exit() {
    if (g_live_trace) g_live_trace->shutdown();
    if (g_motor)   g_motor->standby();
    if (g_arm)     g_arm->disconnect();
    if (g_capture) g_capture->close();
    if (g_rknn_ctx) detect_deinit(g_rknn_ctx);
}

static void signal_handler(int /*sig*/) {
    // Keep the signal path async-signal-safe. If perception is currently
    // blocked, the independent motor lease still expires and sends STOP.
    g_exit_requested = 1;
}

// ── Save raw JPEG to file ─────────────────────────────────────────────────────
static int save_jpeg(const char* path, const uint8_t* data, size_t len)
{
    FILE* f = fopen(path, "wb");
    if (!f) { LOGE("Cannot open %s for writing", path); return -1; }
    fwrite(data, 1, len, f);
    fclose(f);
    LOGI("Saved %zu bytes → %s", len, path);
    return 0;
}

// ── Draw bounding box on RGB buffer (in-place) ───────────────────────────────
static void draw_box_rgb(uint8_t* rgb, int img_w, int img_h,
                         int x, int y, int w, int h,
                         uint8_t r, uint8_t g, uint8_t b)
{
    auto clamp = [](int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); };
    int x0 = clamp(x, 0, img_w - 1);
    int y0 = clamp(y, 0, img_h - 1);
    int x1 = clamp(x + w - 1, 0, img_w - 1);
    int y1 = clamp(y + h - 1, 0, img_h - 1);
    // top / bottom
    for (int px = x0; px <= x1; px++) {
        uint8_t* t = rgb + (y0 * img_w + px) * 3;
        uint8_t* bot = rgb + (y1 * img_w + px) * 3;
        t[0] = bot[0] = r; t[1] = bot[1] = g; t[2] = bot[2] = b;
    }
    // left / right
    for (int py = y0; py <= y1; py++) {
        uint8_t* l = rgb + (py * img_w + x0) * 3;
        uint8_t* ri = rgb + (py * img_w + x1) * 3;
        l[0] = ri[0] = r; l[1] = ri[1] = g; l[2] = ri[2] = b;
    }
}

// ── Save RGB888 as JPEG ───────────────────────────────────────────────────────
static int save_rgb_as_jpeg(const char* path, const uint8_t* rgb, int w, int h)
{
    tjhandle tj = tjInitCompress();
    if (!tj) { LOGE("tjInitCompress failed"); return -1; }
    unsigned char* buf = nullptr;
    unsigned long  buf_len = 0;
    int ret = tjCompress2(tj, rgb, w, 0, h, TJPF_RGB,
                          &buf, &buf_len, TJSAMP_420, 90, TJFLAG_FASTDCT);
    tjDestroy(tj);
    if (ret < 0) { LOGE("tjCompress2 failed"); return -1; }
    FILE* f = fopen(path, "wb");
    if (!f) { tjFree(buf); LOGE("Cannot open %s for writing", path); return -1; }
    fwrite(buf, 1, buf_len, f);
    fclose(f);
    tjFree(buf);
    LOGI("Saved %lu bytes → %s", buf_len, path);
    return 0;
}

// ── test-uvc: capture one frame and save as JPEG ─────────────────────────────
static int cmd_test_uvc(int uvc_index, const char* output_path)
{
    UvcCapture capture;
    if (capture.open(uvc_index, FRAME_WIDTH, FRAME_HEIGHT, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        return 1;
    }
    LOGI("Camera opened (%dx%d), waiting for frame...", FRAME_WIDTH, FRAME_HEIGHT);

    const size_t BUF = 1024 * 1024;
    uint8_t* buf = static_cast<uint8_t*>(malloc(BUF));

    // Skip first 20 frames to let AE/AWB settle
    LOGI("Warming up camera (skip 20 frames)...");
    for (int i = 0; i < 20; i++)
        capture.getFrame(buf, BUF, 500);

    int len = capture.getFrame(buf, BUF, 2000);
    capture.close();

    if (len <= 0) {
        LOGE("No frame received (timeout)");
        free(buf);
        return 1;
    }
    LOGI("Got MJPEG frame: %d bytes", len);
    if (save_jpeg(output_path, buf, len) != 0) {
        free(buf);
        return 1;
    }
    free(buf);
    return 0;
}

// ── test-yolo: capture one frame, run inference, draw bboxes, save result ────
static int cmd_test_yolo(const char* model_path, int uvc_index,
                         const char* capture_path, const char* result_path)
{
    // Open camera
    UvcCapture capture;
    if (capture.open(uvc_index, FRAME_WIDTH, FRAME_HEIGHT, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        return 1;
    }

    // Load model
    rknn_app_context_t rknn_ctx;
    if (detect_init(model_path, &rknn_ctx) != 0) {
        LOGE("Failed to load model: %s", model_path);
        capture.close();
        return 1;
    }
    int model_w = rknn_ctx.model_width;
    int model_h = rknn_ctx.model_height;
    LOGI("Model input %dx%d", model_w, model_h);

    // Capture frame
    const size_t MJPEG_BUF = 1024 * 1024;
    uint8_t* mjpeg_buf = static_cast<uint8_t*>(malloc(MJPEG_BUF));

    // Skip first 20 frames to let AE/AWB settle
    LOGI("Warming up camera (skip 20 frames)...");
    for (int i = 0; i < 20; i++)
        capture.getFrame(mjpeg_buf, MJPEG_BUF, 500);

    LOGI("Waiting for frame...");
    int jpeg_len = capture.getFrame(mjpeg_buf, MJPEG_BUF, 2000);
    capture.close();

    if (jpeg_len <= 0) {
        LOGE("No frame received");
        free(mjpeg_buf); detect_deinit(&rknn_ctx); return 1;
    }
    LOGI("Got MJPEG frame: %d bytes", jpeg_len);
    if (save_jpeg(capture_path, mjpeg_buf, jpeg_len) != 0) {
        free(mjpeg_buf); detect_deinit(&rknn_ctx); return 1;
    }

    // Decode to RGB letterboxed to model resolution, get letterbox params
    uint8_t* rgb_model = static_cast<uint8_t*>(malloc(model_w * model_h * 3));
    int lb_pad_x = 0, lb_pad_y = 0;
    float lb_scale = 1.0f;
    if (decode_mjpeg_letterbox(mjpeg_buf, jpeg_len, rgb_model, model_w, model_h,
                               &lb_pad_x, &lb_pad_y, &lb_scale) != 0) {
        LOGE("JPEG decode failed");
        free(mjpeg_buf); free(rgb_model); detect_deinit(&rknn_ctx); return 1;
    }
    free(mjpeg_buf);
    LOGI("Letterbox: scale=%.4f pad=(%d,%d)", lb_scale, lb_pad_x, lb_pad_y);

    // Decode again at native resolution for display (no letterbox needed for display)
    // Reuse: extract the letterboxed region back to FRAME_WIDTH×FRAME_HEIGHT
    uint8_t* rgb_disp = static_cast<uint8_t*>(malloc(FRAME_WIDTH * FRAME_HEIGHT * 3));
    for (int y = 0; y < FRAME_HEIGHT; y++) {
        int sy = (int)(y * lb_scale) + lb_pad_y;
        sy = std::max(0, std::min(sy, model_h - 1));
        for (int x = 0; x < FRAME_WIDTH; x++) {
            int sx = (int)(x * lb_scale) + lb_pad_x;
            sx = std::max(0, std::min(sx, model_w - 1));
            const uint8_t* s = rgb_model + (sy * model_w + sx) * 3;
            uint8_t*       d = rgb_disp  + (y  * FRAME_WIDTH + x) * 3;
            d[0] = s[0]; d[1] = s[1]; d[2] = s[2];
        }
    }

    // Inference
    std::vector<detection> dets;
    {
        int saved_stdout = dup(STDOUT_FILENO);
        int devnull = open("/dev/null", O_WRONLY);
        dup2(devnull, STDOUT_FILENO);
        close(devnull);
        detect_run(&rknn_ctx, rgb_model, model_w, model_h,
                   FRAME_WIDTH, FRAME_HEIGHT, lb_pad_x, lb_pad_y, lb_scale,
                   DETECT_CONF_THRESH, DETECT_IOU_THRESH, dets);
        fflush(stdout);
        dup2(saved_stdout, STDOUT_FILENO);
        close(saved_stdout);
    }
    detect_deinit(&rknn_ctx);
    free(rgb_model);

    LOGI("Detections: %d", (int)dets.size());
    for (int i = 0; i < (int)dets.size(); i++) {
        const detection& d = dets[i];
        LOGI("  [%d] cls=%d score=%.3f bbox=(%.0f,%.0f,%.0f,%.0f)",
             i, d.cls, d.score, d.bbox.x, d.bbox.y, d.bbox.w, d.bbox.h);
        // bbox.x/y is center; draw_box_rgb expects top-left corner
        draw_box_rgb(rgb_disp, FRAME_WIDTH, FRAME_HEIGHT,
                     (int)(d.bbox.x - d.bbox.w * 0.5f),
                     (int)(d.bbox.y - d.bbox.h * 0.5f),
                     (int)d.bbox.w, (int)d.bbox.h,
                     0, 255, 0);
    }

    if (save_rgb_as_jpeg(result_path, rgb_disp, FRAME_WIDTH, FRAME_HEIGHT) != 0) {
        free(rgb_disp);
        return 1;
    }
    free(rgb_disp);
    return 0;
}

// ── test-npu: synthetic input loop, no camera or motor required ─────────────
static int cmd_test_npu(const char* model_path, int iterations)
{
    if (iterations <= 0) {
        LOGE("iterations must be a positive integer");
        return 1;
    }

    rknn_app_context_t rknn_ctx;
    if (detect_init(model_path, &rknn_ctx) != 0) {
        LOGE("Failed to load model: %s", model_path);
        return 1;
    }

    const int model_w = rknn_ctx.model_width;
    const int model_h = rknn_ctx.model_height;
    const int channels = rknn_ctx.model_channel;
    if (model_w <= 0 || model_h <= 0 || channels <= 0) {
        LOGE("Invalid model input shape: %dx%dx%d", model_w, model_h, channels);
        detect_deinit(&rknn_ctx);
        return 1;
    }

    const size_t input_size =
        static_cast<size_t>(model_w) * model_h * channels;
    std::vector<uint8_t> input(input_size, 114);

    int success = 0;
    int failed = 0;
    bool all_outputs_valid = true;
    long long total_us = 0;
    long long min_us = LLONG_MAX;
    long long max_us = 0;

    LOGI("Synthetic NPU test: model=%s input=%dx%dx%d iterations=%d",
         model_path, model_w, model_h, channels, iterations);

    for (int i = 0; i < iterations; i++) {
        input[static_cast<size_t>(i) % input.size()] =
            static_cast<uint8_t>((114 + i) & 0xff);

        struct timeval start, end;
        gettimeofday(&start, nullptr);
        bool output_valid = false;
        const int ret =
            detect_run_npu_once(&rknn_ctx, input.data(), input.size(), &output_valid);
        gettimeofday(&end, nullptr);

        const long long elapsed_us =
            static_cast<long long>(end.tv_sec - start.tv_sec) * 1000000LL +
            (end.tv_usec - start.tv_usec);
        total_us += elapsed_us;
        min_us = std::min(min_us, elapsed_us);
        max_us = std::max(max_us, elapsed_us);

        if (ret == 0 && output_valid) {
            success++;
        } else {
            failed++;
            all_outputs_valid = false;
            LOGE("NPU iteration %d failed: ret=%d output_valid=%d",
                 i + 1, ret, output_valid ? 1 : 0);
            break;
        }
    }

    const int attempted = success + failed;
    const long long avg_us = attempted > 0 ? total_us / attempted : 0;
    if (attempted == 0) min_us = 0;
    printf("RKNPU_APP_STATS test_requested=%d test_total=%d test_success=%d "
           "test_failed=%d output_valid=%d inference_total_us=%lld "
           "inference_avg_us=%lld inference_min_us=%lld inference_max_us=%lld\n",
           iterations, attempted, success, failed, all_outputs_valid ? 1 : 0,
           total_us, avg_us, min_us, max_us);

    detect_deinit(&rknn_ctx);
    return success == iterations && failed == 0 && all_outputs_valid ? 0 : 1;
}

// ── test-motor: exercise the ESP32 UART motor controller ─────────────────────

// Raw UART helpers (mirrors test_uart.py logic exactly)
namespace raw_uart {

static uint8_t calc_chk(uint8_t cmd, uint8_t len, const uint8_t* p) {
    uint8_t c = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) c ^= p[i];
    return c;
}

static bool open_port(const char* dev, int& fd) {
    fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { perror("open"); return false; }
    struct termios tty{};
    tcgetattr(fd, &tty);
    cfsetospeed(&tty, B115200); cfsetispeed(&tty, B115200);
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8 | CLOCAL | CREAD;
    tty.c_cflag &= ~(PARENB|PARODD|CSTOPB|CRTSCTS);
    tty.c_iflag &= ~(IXON|IXOFF|IXANY|IGNBRK|BRKINT|PARMRK|ISTRIP|INLCR|IGNCR|ICRNL);
    tty.c_oflag &= ~OPOST;
    tty.c_lflag = 0;
    tty.c_cc[VMIN] = 0; tty.c_cc[VTIME] = 0;
    tcflush(fd, TCIOFLUSH);
    tcsetattr(fd, TCSANOW, &tty);
    return true;
}

static bool read_byte(int fd, uint8_t& b, int timeout_ms = 200) {
    fd_set fds; FD_ZERO(&fds); FD_SET(fd, &fds);
    struct timeval tv = { timeout_ms/1000, (timeout_ms%1000)*1000 };
    if (select(fd+1, &fds, nullptr, nullptr, &tv) <= 0) return false;
    return read(fd, &b, 1) == 1;
}

static void send_frame(int fd, uint8_t cmd, const uint8_t* payload = nullptr, uint8_t len = 0) {
    uint8_t buf[64];
    buf[0]=0xAA; buf[1]=0x55; buf[2]=cmd; buf[3]=len;
    if (len && payload) memcpy(&buf[4], payload, len);
    buf[4+len] = calc_chk(cmd, len, payload ? payload : (const uint8_t*)"");
    ssize_t w = write(fd, buf, 5+len); (void)w;
}

// Returns true and fills cmd_out/payload_out/len_out on success
static bool recv_frame(int fd, uint8_t& cmd_out, uint8_t* payload_out, uint8_t& len_out,
                        int timeout_ms = 500) {
    // Wait for 0xAA 0x55
    int deadline = timeout_ms;
    while (deadline > 0) {
        uint8_t b;
        if (!read_byte(fd, b, 20)) { deadline -= 20; continue; }
        if (b != 0xAA) continue;
        if (!read_byte(fd, b, 50)) return false;
        if (b == 0x55) break;
    }
    if (deadline <= 0) return false;
    uint8_t cmd, len;
    if (!read_byte(fd, cmd, 100)) return false;
    if (!read_byte(fd, len, 100)) return false;
    uint8_t payload[32]{};
    for (uint8_t i = 0; i < len && i < 32; i++)
        if (!read_byte(fd, payload[i], 100)) return false;
    uint8_t chk;
    if (!read_byte(fd, chk, 100)) return false;
    if (calc_chk(cmd, len, payload) != chk) {
        printf("  [WARN] checksum mismatch\n"); return false;
    }
    cmd_out = cmd; len_out = len;
    if (payload_out) memcpy(payload_out, payload, len);
    return true;
}

static const char* resp_name(uint8_t cmd) {
    switch(cmd) {
        case 0x80: return "ACK";
        case 0x81: return "NACK";
        case 0x90: return "RPM_DATA";
        case 0x91: return "STATUS";
        default:   return "???";
    }
}
static const char* err_name(uint8_t e) {
    switch(e) {
        case 0x01: return "WRONG_STATE";
        case 0x02: return "BAD_CHECKSUM";
        case 0x03: return "INVALID_PARAM";
        case 0x04: return "UNKNOWN_CMD";
        default:   return "?";
    }
}
static const char* state_name(uint8_t s) {
    switch(s) {
        case 0: return "UNINIT"; case 1: return "IDLE";
        case 2: return "READY";  case 3: return "RUNNING";
        case 4: return "ERROR";  default: return "?";
    }
}

// Send a command, print response. Returns true if ACK.
static bool do_cmd(int fd, const char* label, uint8_t cmd,
                   const uint8_t* payload = nullptr, uint8_t len = 0) {
    send_frame(fd, cmd, payload, len);
    uint8_t rcmd=0, rlen=0, rbuf[32]{};
    bool got = recv_frame(fd, rcmd, rbuf, rlen);
    if (!got) {
        printf("  [FAIL] %-30s → NO RESPONSE\n", label);
        return false;
    }
    if (rcmd == 0x80) { // ACK
        printf("  [ACK ] %-30s → ACK(cmd=%02x)\n", label, rbuf[0]);
        return true;
    } else if (rcmd == 0x81) { // NACK
        uint8_t err = rlen >= 2 ? rbuf[1] : 0;
        printf("  [NACK] %-30s → NACK err=%s(%02x)\n", label, err_name(err), err);
        return false;
    } else {
        printf("  [????] %-30s → rsp=%02x(%s) len=%d\n", label, rcmd, resp_name(rcmd), rlen);
        return false;
    }
}

static void get_status(int fd) {
    send_frame(fd, 0x21); // CMD_GET_STATUS
    uint8_t rcmd=0, rlen=0, rbuf[32]{};
    if (!recv_frame(fd, rcmd, rbuf, rlen) || rcmd != 0x91 || rlen < 5) {
        printf("  [WARN] GET_STATUS: no valid response (rcmd=%02x rlen=%d)\n", rcmd, rlen);
        return;
    }
    int16_t rpm1 = (int16_t)((rbuf[1]<<8)|rbuf[2]);
    int16_t rpm2 = (int16_t)((rbuf[3]<<8)|rbuf[4]);
    printf("  [STAT] state=%-8s  M1=%d RPM  M2=%d RPM\n",
           state_name(rbuf[0]), rpm1, rpm2);
}

} // namespace raw_uart

static int cmd_test_motor(const char* uart_dev, int argc, char** argv)
{
    // Parse optional m1=<speed> m2=<speed> from remaining argv
    // argv here is the full argv; scan from index 3 onward
    bool manual = false;
    int  m1_speed = 0, m2_speed = 0;
    for (int i = 3; i < argc; i++) {
        if (strncmp(argv[i], "m1=", 3) == 0) { m1_speed = atoi(argv[i] + 3); manual = true; }
        if (strncmp(argv[i], "m2=", 3) == 0) { m2_speed = atoi(argv[i] + 3); manual = true; }
    }

    printf("=== test-motor RAW: %s ===\n", uart_dev);

    int fd;
    if (!raw_uart::open_port(uart_dev, fd)) return 1;
    usleep(100000);
    tcflush(fd, TCIOFLUSH);

    // Always: INIT → CONFIG
    printf("\n[INIT]\n");
    raw_uart::do_cmd(fd, "INIT",               0x01);
    printf("\n[CONFIG]\n");
    uint8_t cfg[4] = {0x12,0x48, 0x4E,0x20}; // PPR=4680, FREQ=20000
    raw_uart::do_cmd(fd, "CONFIG(4680,20000)", 0x02, cfg, 4);
    raw_uart::get_status(fd);

    if (manual) {
        // ── Manual mode: set requested speeds and hold ────────────────────────
        auto make_spd = [](int16_t spd, uint8_t id, uint8_t out[3]) {
            out[0] = id;
            out[1] = (uint8_t)((uint16_t)spd >> 8);
            out[2] = (uint8_t)((uint16_t)spd & 0xFF);
        };
        printf("\n[MANUAL] M1=%d  M2=%d\n", m1_speed, m2_speed);
        uint8_t p1[3], p2[3];
        make_spd((int16_t)m1_speed, 0, p1);
        make_spd((int16_t)m2_speed, 1, p2);
        char lbl1[32], lbl2[32];
        snprintf(lbl1, sizeof(lbl1), "SET_SPEED M1=%d", m1_speed);
        snprintf(lbl2, sizeof(lbl2), "SET_SPEED M2=%d", m2_speed);
        raw_uart::do_cmd(fd, lbl1, 0x10, p1, 3);
        raw_uart::do_cmd(fd, lbl2, 0x10, p2, 3);
        raw_uart::get_status(fd);

        printf("  (running for 5s, then STOP)\n");
        sleep(5);

        raw_uart::do_cmd(fd, "STOP M1", 0x11, (const uint8_t*)"\x00", 1);
        raw_uart::do_cmd(fd, "STOP M2", 0x11, (const uint8_t*)"\x01", 1);
        raw_uart::get_status(fd);

    } else {
        // ── Auto sequence ─────────────────────────────────────────────────────
        printf("\n[3] SET_SPEED forward (200, 200)\n");
        uint8_t spd_fwd_m1[3] = {0x00, 0x00,0xC8};
        uint8_t spd_fwd_m2[3] = {0x01, 0x00,0xC8};
        raw_uart::do_cmd(fd, "SET_SPEED M1=200",  0x10, spd_fwd_m1, 3);
        raw_uart::do_cmd(fd, "SET_SPEED M2=200",  0x10, spd_fwd_m2, 3);
        raw_uart::get_status(fd);
        sleep(2);

        printf("\n[4] STOP both\n");
        raw_uart::do_cmd(fd, "STOP M1", 0x11, (const uint8_t*)"\x00", 1);
        raw_uart::do_cmd(fd, "STOP M2", 0x11, (const uint8_t*)"\x01", 1);
        raw_uart::get_status(fd);
        sleep(1);

        printf("\n[5] SET_SPEED backward (-200, -200)\n");
        uint8_t spd_bwd_m1[3] = {0x00, 0xFF,0x38};
        uint8_t spd_bwd_m2[3] = {0x01, 0xFF,0x38};
        raw_uart::do_cmd(fd, "SET_SPEED M1=-200", 0x10, spd_bwd_m1, 3);
        raw_uart::do_cmd(fd, "SET_SPEED M2=-200", 0x10, spd_bwd_m2, 3);
        raw_uart::get_status(fd);
        sleep(2);

        printf("\n[6] STOP both\n");
        raw_uart::do_cmd(fd, "STOP M1", 0x11, (const uint8_t*)"\x00", 1);
        raw_uart::do_cmd(fd, "STOP M2", 0x11, (const uint8_t*)"\x01", 1);
        raw_uart::get_status(fd);
        sleep(1);

        printf("\n[7] Spin left (-180, +180)\n");
        uint8_t spd_l_m1[3] = {0x00, 0xFF,0x4A};
        uint8_t spd_l_m2[3] = {0x01, 0x00,0xB4};
        raw_uart::do_cmd(fd, "SET_SPEED M1=-180", 0x10, spd_l_m1, 3);
        raw_uart::do_cmd(fd, "SET_SPEED M2=+180", 0x10, spd_l_m2, 3);
        raw_uart::get_status(fd);
        sleep(2);

        printf("\n[8] STOP → RESET\n");
        raw_uart::do_cmd(fd, "STOP M1", 0x11, (const uint8_t*)"\x00", 1);
        raw_uart::do_cmd(fd, "STOP M2", 0x11, (const uint8_t*)"\x01", 1);
        usleep(300000);
        raw_uart::do_cmd(fd, "RESET", 0xFF);
    }

    printf("\n=== test-motor DONE ===\n");
    close(fd);
    return 0;
}

// ── test-arm: exercise the ZP10S serial arm controller ────────────────────────
static int cmd_test_arm(const char* arm_dev, const char* action)
{
    const char* resolved_action = action;
    if (strcmp(action, "o") == 0) resolved_action = "origin";
    else if (strcmp(action, "p") == 0) resolved_action = "pick";
    else if (strcmp(action, "open") == 0) resolved_action = "open_gripper";
    else if (strcmp(action, "close") == 0) resolved_action = "close_gripper";

    LOGI("=== test-arm: dev=%s action=%s ===", arm_dev, resolved_action);

    Zp10sArmDriver arm_driver(arm_dev);
    ArmController arm(&arm_driver);
    if (!arm.connect()) {
        LOGE("Failed to open arm UART: %s", arm_dev);
        return 1;
    }

    bool ok = arm.execute_action_sequence(resolved_action);
    arm.disconnect();

    LOGI("=== test-arm %s ===", ok ? "DONE" : "FAILED");
    return ok ? 0 : 1;
}

// ── Usage ─────────────────────────────────────────────────────────────────────
static void usage(const char* prog) {
    LOGI("Usage:");
    LOGI("  %s <model.rknn> [base_uart_dev] [uvc_device_index] [arm_uart_dev]", prog);
    LOGI("  Example: %s tennis.rknn /dev/ttyS6 0 /dev/ttyS3", prog);
    LOGI("  base_uart_dev default: /dev/ttyS6");
    LOGI("  uvc_device_index default: 0");
    LOGI("  arm_uart_dev default: /dev/ttyS3");
    LOGI("  config default: /home/orangepi/starry/app/tennis.conf");
    LOGI("  override config: TENNIS_CONFIG=/path/to/tennis.conf %s ...", prog);
    LOGI("  motor-action scheduler: TENNIS_SCHED_PRIORITY=0..99 %s ...", prog);
    LOGI("  live perf mode: TENNIS_PERF_MODE=baseline|npu0|rr|aggressive %s ...", prog);
    LOGI("  live A/B overrides: TENNIS_NPU_CORES=auto|0|1|2|0_1|0_1_2|all");
    LOGI("                    TENNIS_PERCEPTION_PRIORITY=0..99");
    LOGI("");
    LOGI("  %s test-uvc [uvc_device_index] [output.jpg]", prog);
    LOGI("  %s test-yolo <model.rknn> [uvc_index] [capture.jpg] [result.jpg]", prog);
    LOGI("  %s test-npu <model.rknn> [iterations]   -- synthetic NPU loop, no camera", prog);
    LOGI("  %s bench-image <model.rknn> <image.jpg> [--warmup N] [--repeat N] [--mode inference|end-to-end] [--csv PATH] [--output-mode fp32|fp16|auto] [--npu-cores auto|0|1|2|0_1|0_1_2|all]", prog);
    LOGI("  %s bench-dir <model.rknn> <image_dir>   [--warmup N] [--repeat N] [--mode inference|end-to-end] [--csv PATH] [--output-mode fp32|fp16|auto] [--npu-cores auto|0|1|2|0_1|0_1_2|all]", prog);
    LOGI("  %s bench-live <model.rknn> <motor_uart|none> <uvc_index> <arm_uart|none> [--warmup N] [--repeat N] [--timeout-ms N] [--mode observe|drive] [--require-ball on|off] [--csv PATH] [--infer-log on|off] [--output-mode fp32|fp16|auto] [--npu-cores auto|0|1|2|0_1|0_1_2|all]", prog);
    LOGI("  %s bench-uvc [uvc_device_index] [--warmup N] [--repeat N] [--timeout-ms N] [--csv PATH]", prog);
    LOGI("  %s bench-motor <uart_dev> [--left-rpm N] [--right-rpm N] [--dwell-ms N] [--sched-priority 0..99] [--warmup N] [--repeat N] [--csv PATH]", prog);
    LOGI("  %s bench-arm <arm_uart_dev> [origin|carry|pick|put|open_gripper|close_gripper] [--warmup N] [--repeat N] [--csv PATH]", prog);
    LOGI("  %s test-motor [uart_dev] [m1=<rpm>] [m2=<rpm>]", prog);
    LOGI("      -- no m1/m2: run auto sequence");
    LOGI("      -- with m1/m2: hold that speed for 5s then stop");
    LOGI("      -- example: %s test-motor /dev/ttyUSB0 m1=200 m2=200", prog);
    LOGI("      -- example: %s test-motor /dev/ttyUSB0 m1=-150 m2=150", prog);
    LOGI("  %s test-arm [arm_uart_dev] [origin|carry|pick|put|open_gripper|close_gripper]", prog);
    LOGI("      -- aliases: o=origin, p=pick, open=open_gripper, close=close_gripper");
}

// ── Main ──────────────────────────────────────────────────────────────────────
int main(int argc, char** argv)
{
    if (argc < 2) { usage(argv[0]); return 1; }

    const char* env_config_path = getenv("TENNIS_CONFIG");
    const char* config_path = env_config_path ? env_config_path : DEFAULT_CONFIG_PATH;
    load_runtime_config(config_path, env_config_path != nullptr);

    // ── Sub-commands ──────────────────────────────────────────────────────────
    if (strcmp(argv[1], "test-uvc") == 0) {
        int idx = (argc >= 3) ? atoi(argv[2]) : 0;
        const char* output_path = (argc >= 4) ? argv[3] : "capture.jpg";
        return cmd_test_uvc(idx, output_path);
    }
    if (strcmp(argv[1], "test-yolo") == 0) {
        if (argc < 3) {
            LOGE("test-yolo requires <model.rknn>");
            usage(argv[0]); return 1;
        }
        int idx = (argc >= 4) ? atoi(argv[3]) : 0;
        const char* capture_path = (argc >= 5) ? argv[4] : "capture.jpg";
        const char* result_path = (argc >= 6) ? argv[5] : "result.jpg";
        return cmd_test_yolo(argv[2], idx, capture_path, result_path);
    }
    if (strcmp(argv[1], "test-npu") == 0) {
        if (argc < 3) {
            LOGE("test-npu requires <model.rknn>");
            usage(argv[0]); return 1;
        }
        int iterations = (argc >= 4) ? atoi(argv[3]) : 100;
        return cmd_test_npu(argv[2], iterations);
    }
    if (strcmp(argv[1], "bench-image") == 0) {
        if (argc < 4) {
            LOGE("bench-image requires <model.rknn> <image.jpg>");
            usage(argv[0]); return 1;
        }
        return cmd_bench_image(argv[0], argv[2], argv[3], argc - 4, argv + 4);
    }
    if (strcmp(argv[1], "bench-dir") == 0) {
        if (argc < 4) {
            LOGE("bench-dir requires <model.rknn> <image_dir>");
            usage(argv[0]); return 1;
        }
        return cmd_bench_dir(argv[0], argv[2], argv[3], argc - 4, argv + 4);
    }
    if (strcmp(argv[1], "bench-uvc") == 0) {
        int idx = (argc >= 3 && argv[2][0] != '-') ? atoi(argv[2]) : 0;
        int opt_offset = (argc >= 3 && argv[2][0] != '-') ? 3 : 2;
        return cmd_bench_uvc(argv[0], idx, argc - opt_offset, argv + opt_offset);
    }
    if (strcmp(argv[1], "bench-live") == 0) {
        if (argc < 6) {
            LOGE("bench-live requires <model.rknn> <motor_uart|none> <uvc_index> <arm_uart|none>");
            usage(argv[0]); return 1;
        }
        LiveLoopControlConfig cfg = make_live_loop_control_config();
        return cmd_bench_live(argv[0], argv[2], argv[3], atoi(argv[4]), argv[5],
                              cfg, argc - 6, argv + 6);
    }
    if (strcmp(argv[1], "bench-motor") == 0) {
        if (argc < 3) {
            LOGE("bench-motor requires <uart_dev>");
            usage(argv[0]); return 1;
        }
        return cmd_bench_motor(argv[0], argv[2], argc - 3, argv + 3);
    }
    if (strcmp(argv[1], "bench-arm") == 0) {
        if (argc < 3) {
            LOGE("bench-arm requires <arm_uart_dev>");
            usage(argv[0]); return 1;
        }
        const char* action = (argc >= 4 && argv[3][0] != '-') ? argv[3] : "origin";
        int opt_offset = (argc >= 4 && argv[3][0] != '-') ? 4 : 3;
        return cmd_bench_arm(argv[0], argv[2], action, argc - opt_offset, argv + opt_offset);
    }
    if (strcmp(argv[1], "test-motor") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyUSB0";
        return cmd_test_motor(dev, argc, argv);
    }
    if (strcmp(argv[1], "test-arm") == 0) {
        const char* dev = (argc >= 3) ? argv[2] : "/dev/ttyS3";
        const char* action = (argc >= 4) ? argv[3] : "pick";
        return cmd_test_arm(dev, action);
    }

    const char* model_path  = argv[1];
    const char* uart_dev    = (argc >= 3) ? argv[2] : "/dev/ttyS6";
    int         uvc_index   = (argc >= 4) ? atoi(argv[3]) : 0;
    const char* arm_dev     = (argc >= 5) ? argv[4] : "/dev/ttyS3";

    if (!validate_live_control_config()) return 1;

    // 在摄像头和 RKNN 工作线程创建前验证优先级，并先恢复到 SCHED_OTHER。
    // 实时循环中只在感知窗口和电机动作窗口内临时提升当前线程优先级。
    LivePerfConfig perf_config;
    if (!load_live_perf_config(&perf_config)) return 1;

    signal(SIGINT,  signal_handler);
    signal(SIGTERM, signal_handler);

    // ── Motor ─────────────────────────────────────────────────────────────────
    Motor motor(MotorDriverType::UART, uart_dev);
    g_motor = &motor;
    if (!motor.healthy()) {
        LOGE("Motor UART %s unavailable; refusing to start live drive", uart_dev);
        return 1;
    }

    LiveDriveTrace live_trace(perf_config.motor_sched_priority);
    g_live_trace = &live_trace;
    if (live_trace.stop_requested() || !live_trace.attach_motor(motor)) {
        LOGE("Live-drive motor lease initialization failed");
        return 1;
    }
    LOGI("Motor initialized (UART %s)", uart_dev);
    LOGI("Control params: chase=%d turn=%d pulse=[%d,%d] k=%.1f search=%d center=%d/%d grab_center=%d grab_area=%.3f grab_bottom_y=%d track_conf=%.2f track_min_area=%.3f action_conf=%.2f offset_px=%d",
         CHASE_SPEED, TURN_SPEED, TURN_PULSE_MIN / 1000, TURN_PULSE_MAX / 1000, K_TURN_PULSE, SEARCH_SPEED,
         TRACK_CENTER_MARGIN, TRACK_SOFT_MARGIN, GRAB_CENTER_MARGIN,
         GRAB_AREA, GRAB_BOTTOM_Y, TRACK_CONF_THRESH, TRACK_MIN_AREA, ACTION_CONF_THRESH, CAMERA_TO_GRIPPER_OFFSET_PX);
    LOGI("Control handoff: far=hybrid-continuous close=aggressiveplus-pulse "
         "pulse_forward=%d/%dms pulse_turn=%d steer=%.2f/%d/%d "
         "search=%d@%d..%dms bucket=%d@%dms->%d@%dms",
         CHASE_SPEED, FAR_FORWARD_PULSE_US / 1000,
         PULSE_TURN_SPEED, PULSE_STEER_KP,
         PULSE_STEER_MIN, PULSE_STEER_MAX,
         SEARCH_SPEED, SEARCH_PULSE_US / 1000,
         plan_progressive_search_pulse(SEARCH_PULSE_US, 3) / 1000,
         BUCKET_APPROACH_SPEED, BUCKET_APPROACH_PULSE_US / 1000,
         BUCKET_NEAR_APPROACH_SPEED,
         BUCKET_NEAR_APPROACH_PULSE_US / 1000);
    printf("LIVE_CLOSED_LOOP_SAFETY search_speed=%d search_pulse_us=%d capture_timeout_ms=%d "
           "hybrid=%d continuous_speed=%d/%d max_offset=%d lease_us=%d "
           "slow_area=%.3f slow_bottom_y=%d decel_exp=%.2f "
           "stop_area=%.3f stop_bottom_y=%d brake_settle_us=%d discard_frames=%d "
           "pulse_approach=%d/%d "
           "target_acquire=%d target_lost=%d target_radius_px=%d/%d "
           "ambiguity_margin=%d filter_alpha=%.2f grab_confirm=%d "
           "arm_carry_pose=1 set_ack_timeout_ms=100 stop_ack_retries=3 verified=1\n",
           SEARCH_SPEED, SEARCH_PULSE_US, CAPTURE_TIMEOUT_MS,
           HYBRID_TRACK_ENABLE, TRACK_CONTINUOUS_MIN_SPEED,
           TRACK_CONTINUOUS_MAX_SPEED, TRACK_CONTINUOUS_MAX_OFFSET,
           TRACK_CONTINUOUS_LEASE_US,
           TRACK_CONTINUOUS_SLOW_AREA,
           TRACK_CONTINUOUS_SLOW_BOTTOM_Y,
           TRACK_CONTINUOUS_DECEL_EXPONENT,
           TRACK_CONTINUOUS_STOP_AREA, TRACK_CONTINUOUS_STOP_BOTTOM_Y,
           TRACK_BRAKE_SETTLE_US, TRACK_BRAKE_DISCARD_FRAMES,
           PULSE_APPROACH_SPEED, PULSE_APPROACH_US,
           TARGET_ACQUIRE_FRAMES, TARGET_LOCK_LOST_FRAMES,
           TARGET_LOCK_RADIUS_PX, TARGET_NEAR_LOCK_RADIUS_PX,
           TARGET_AMBIGUITY_COST_MARGIN, TARGET_FILTER_ALPHA,
           GRAB_CONFIRM_THRESHOLD);

    // ── Arm ───────────────────────────────────────────────────────────────────
    Zp10sArmDriver arm_driver(arm_dev);
    ArmController arm(&arm_driver);
    g_arm = &arm;
    if (arm.connect()) {
        LOGI("Arm initialized (UART %s)", arm_dev);
        const bool carry_ok = arm.move_carry();
        LOGI("Arm initial raised carry pose %s", carry_ok ? "completed" : "failed");
    } else {
        LOGW("Arm UART %s unavailable; robot will chase but cannot grab", arm_dev);
    }

    // ── Camera ────────────────────────────────────────────────────────────────
    UvcCapture capture;
    capture.setCallbackSchedPriority(perf_config.perception_sched_priority);
    capture.enableFrameMetadata(live_trace.enabled());
    g_capture = &capture;
    if (capture.open(uvc_index, FRAME_WIDTH, FRAME_HEIGHT, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        return 1;
    }
    LOGI("Camera opened (%dx%d)", FRAME_WIDTH, FRAME_HEIGHT);

    // ── RKNN model ────────────────────────────────────────────────────────────
    rknn_app_context_t rknn_ctx;
    g_rknn_ctx = &rknn_ctx;
    if (detect_init(model_path, &rknn_ctx, perf_config.npu_core_mode) != 0) {
        LOGE("Failed to load model: %s", model_path);
        return 1;
    }
    int model_w = rknn_ctx.model_width;
    int model_h = rknn_ctx.model_height;
    LOGI("Model input %dx%d", model_w, model_h);

    // Buffers
    const size_t MJPEG_BUF = 1024 * 1024; // 1 MB should be enough for 640×480 MJPEG
    uint8_t* mjpeg_buf = static_cast<uint8_t*>(malloc(MJPEG_BUF));
    uint8_t* rgb_buf   = static_cast<uint8_t*>(malloc(model_w * model_h * 3));
    if (!mjpeg_buf || !rgb_buf) { LOGE("OOM"); return 1; }
    MjpegDecoder mjpeg_decoder;
    std::vector<detection> dets;
    dets.reserve(32);

    // ── State machine ─────────────────────────────────────────────────────────
    RobotState robot;

    int frame_idx   = 0;
    long total_us   = 0;
    int  frame_cnt  = 0;
    int64_t last_trace_frame_start_us = -1;
    uint64_t consumed_motion_generation = live_trace.motion_generation();

    while (!live_trace.stop_requested() && !g_exit_requested) {
        // A pulse may leave a cached image that was exposed while the chassis
        // was rotating. Clear that stale slot, then accept the first new frame
        // after STOP instead of adding a second full-frame delay.
        if (live_trace.motion_generation() != consumed_motion_generation) {
            capture.discardMotionFrames();
            consumed_motion_generation = live_trace.motion_generation();
        }

        struct timeval t_start, t_end;
        gettimeofday(&t_start, nullptr);
        frame_idx++;
        int64_t trace_frame_start_us = live_trace.frame_start_us();
        RobotStatus frame_state_before = robot.status;
        LiveDriveObservation observation;
        observation.frame_id = frame_idx;
        observation.frame_start_us = trace_frame_start_us;
        if (trace_frame_start_us >= 0 && last_trace_frame_start_us >= 0) {
            observation.control_period_us =
                trace_frame_start_us - last_trace_frame_start_us;
        }
        last_trace_frame_start_us = trace_frame_start_us;
        observation.state_before = status_name(frame_state_before);
        observation.state_after = status_name(robot.status);

        // 1. Grab MJPEG frame
        UvcFrameMeta frame_meta;
        const int64_t capture_start_us = live_trace.enabled()
                                             ? perf::monotonic_us()
                                             : -1;
        int jpeg_len = capture.getFrame(mjpeg_buf, MJPEG_BUF,
                                        CAPTURE_TIMEOUT_MS, &frame_meta);
        const int64_t frame_read_us = live_trace.enabled()
                                          ? perf::monotonic_us()
                                          : -1;
        if (capture_start_us >= 0) {
            observation.capture_wait_us = frame_read_us - capture_start_us;
        }
        observation.frame_bytes = jpeg_len > 0 ? jpeg_len : 0;
        observation.uvc_sequence = frame_meta.sequence;
        observation.uvc_overwritten_total = frame_meta.overwritten_total;
        observation.uvc_callback_interval_us = frame_meta.callback_interval_us;
        observation.frame_arrival_us = frame_meta.arrival_us;
        if (frame_read_us >= 0 && frame_meta.arrival_us >= 0) {
            observation.frame_age_at_read_us = frame_read_us - frame_meta.arrival_us;
        }
        if (jpeg_len <= 0) {
            LOGW("[Frame %d] No frame (timeout)", frame_idx);
            if (live_trace.continuous_active()) {
                live_trace.run_brake_settle(
                    motor, observation, "capture_timeout_brake",
                    TRACK_BRAKE_SETTLE_US);
            }
            usleep(10000);
            continue;
        }

        // 2. Decode MJPEG → RGB letterboxed to model input, capture letterbox params
        int lb_pad_x = 0, lb_pad_y = 0;
        float lb_scale = 1.0f;
        const int64_t decode_start_us = live_trace.enabled()
                                            ? perf::monotonic_us()
                                            : -1;
        if (mjpeg_decoder.decodeLetterbox(
                mjpeg_buf, jpeg_len, rgb_buf, model_w, model_h,
                &lb_pad_x, &lb_pad_y, &lb_scale) != 0) {
            if (decode_start_us >= 0) {
                observation.decode_preprocess_us =
                    perf::monotonic_us() - decode_start_us;
            }
            LOGW("[Frame %d] JPEG decode failed", frame_idx);
            if (live_trace.continuous_active()) {
                live_trace.run_brake_settle(
                    motor, observation, "jpeg_failure_brake",
                    TRACK_BRAKE_SETTLE_US);
            }
            continue;
        }
        if (decode_start_us >= 0) {
            observation.decode_preprocess_us =
                perf::monotonic_us() - decode_start_us;
        }

        // 3. Inference (suppress library stdout chatter).  Once a pick command
        // has succeeded, the task switches to the HSV bucket detector below;
        // tennis.rknn only knows balls, so running it during delivery would be
        // both misleading and needless NPU work.
        dets.clear();
        int detect_result = 0;
        if (!robot.carrying_ball) {
            int saved_stdout = dup(STDOUT_FILENO);
            int devnull = open("/dev/null", O_WRONLY);
            dup2(devnull, STDOUT_FILENO);
            close(devnull);
            detect_result = detect_run(
                &rknn_ctx, rgb_buf, model_w, model_h,
                FRAME_WIDTH, FRAME_HEIGHT, lb_pad_x, lb_pad_y, lb_scale,
                DETECT_CONF_THRESH, DETECT_IOU_THRESH, dets,
                live_trace.enabled() ? &observation.detect : nullptr,
                false, DETECT_OUTPUT_FP32,
                perf_config.perception_sched_priority,
                live_trace.enabled() ? &observation.perception_sched_enter_us : nullptr,
                live_trace.enabled() ? &observation.perception_sched_leave_us : nullptr);
            fflush(stdout);
            dup2(saved_stdout, STDOUT_FILENO);
            close(saved_stdout);
        } else {
            LOGD("[BUCKET] carrying ball: skip tennis RKNN inference");
        }
        observation.detect_result = detect_result;
        observation.detection_count = static_cast<int>(dets.size());

        observation.decision_start_us = live_trace.enabled()
                                            ? perf::monotonic_us()
                                            : -1;

        if (detect_result < 0) {
            LOGW("[Frame %d] inference failed", frame_idx);
        }

        // A signal may arrive while capture, JPEG decode, or rknn_run is
        // blocked. Re-check it before any decision can renew a velocity lease
        // or start a mechanical action.
        if (g_exit_requested) {
            live_trace.run_stop(motor, observation, "signal_stop");
            break;
        }

        // Let UVC auto-exposure and RKNN/camera buffers settle before any motor
        // command is allowed. Without this guard, the first few low-confidence
        // frames can trigger the no-ball branch and rotate the robot away from a
        // ball that is already in front of the camera.
        if (frame_idx <= STARTUP_WARMUP_FRAMES) {
            live_trace.run_stop(motor, observation, "startup_warmup_hold");
            LOGD("[WARMUP] frame %d/%d: motors held", frame_idx, STARTUP_WARMUP_FRAMES);
            continue;
        }

        // 4. 任务状态机
        //
        // 这一段是整车行为的核心：每一帧都会重新根据 YOLO 检测结果做一次决策。
        // 可以把它理解成“视觉闭环控制”：
        //
        //   摄像头图像
        //      ↓
        //   YOLO/RKNN 检测网球框
        //      ↓
        //   取最大框，得到球的横向位置 cx 和距离估计 area_ratio
        //      ↓
        //   根据 cx/area_ratio 选择底盘动作或机械臂动作
        //
        // 这里没有让底盘持续执行一个很长的动作，而是每帧发一个短决策。
        // 好处是：下一帧如果球的位置变了，动作可以马上修正。
        //
        // 当前找球状态含义：
        //
        // SEARCH:
        //   当前帧没有检测到球。底盘低速左/右交替扫视，希望重新看到球。
        //
        // TRACK:
        //   当前帧检测到球，但球还比较远。底盘向前追球：
        //   - 球大致在中间：直行；
        //   - 球偏得很厉害：左右轮同向差速，走弧线靠过去。
        //
        // PRE_GRAB:
        //   球已经接近抓取距离。底盘不再持续往前冲：
        //   - 如果横向没对准：短促低速微调；
        //   - 如果横向已经对准：停车并连续确认若干帧。
        //
        // GRAB:
        //   确认球在抓取区内，底盘停车，执行机械臂 pick 序列。
        //
        // RECOVER:
        //   太近保护或抓取后的恢复。主要动作是短暂停车，必要时后退一点。
        //
        // 调试时建议盯这几类日志：
        //   [DETECT]    当前检测框面积、中心点、置信度、进入分支前的状态。
        //   [TRACK]     远距离追球动作。
        //   [PRE_GRAB]  近距离对准/抓取确认。
        //   [GRAB]      机械臂抓取。
        //   [SEARCH]    没看到球时的搜索。
        const int track_aim_center = FRAME_WIDTH / 2;
        const int grab_aim_center = FRAME_WIDTH / 2 + CAMERA_TO_GRIPPER_OFFSET_PX;

        if (robot.carrying_ball) {
            handle_bucket_target(robot, rgb_buf, model_w, model_h,
                                 lb_pad_x, lb_pad_y, lb_scale,
                                 motor, arm, capture, live_trace, observation);
        } else if (!dets.empty()) {
            // Keep one ball identity across frames. Continuous motion makes a
            // frame-by-frame "largest box wins" switch far more disruptive
            // than it was with tiny stop-and-look pulses.
            BallSelection selection = select_locked_ball(robot, dets);
            if (selection.index < 0) {
                const char* missing_reason = selection.ambiguous_match
                    ? "target association ambiguous"
                    : (selection.lock_held_without_match
                        ? "locked target temporarily missing"
                        : "no valid ball candidate");
                handle_no_valid_target(
                    robot, motor, live_trace, observation,
                    missing_reason,
                    selection.lock_held_without_match,
                    selection.close_target_missing,
                    selection.close_target_miss_count,
                    selection.ambiguous_match);
                continue;
            }

            const int best = selection.index;
            if (!selection.ready) {
                robot.status = STATUS_SEARCH;
                robot.grab_confirm_count = 0;
                observation.state_after = status_name(robot.status);
                LOGD("[TARGET] acquiring %d/%d cx=%.0f cy=%.0f; motors held",
                     robot.ball_target_acquire_count,
                     std::max(1, TARGET_ACQUIRE_FRAMES),
                     robot.ball_target_x, robot.ball_target_y);
                live_trace.run_stop(motor, observation, "target_acquire_hold");
                continue;
            }

            // Use the filtered target geometry for steering and distance
            // transitions, while preserving the raw model confidence for the
            // action gate and logs.
            const box b = {robot.ball_target_x, robot.ball_target_y,
                           robot.ball_target_w, robot.ball_target_h};
            const box raw_b = dets[best].bbox;

            // area_ratio 是用检测框面积估算距离：
            //   area_ratio = bbox_area / image_area
            //
            // 它不是物理距离，但足够作为“远 / 可抓 / 太近”的经验阈值。
            // 现场调参时主要看串口里的 area：
            //   - 球刚好在夹爪可抓位置时的 area，应该接近 GRAB_AREA；
            //   - 球已经快撞到车时的 area，可以作为后续恢复策略参考。
            float img_area  = FRAME_WIDTH * FRAME_HEIGHT;
            float area_ratio = (b.w * b.h) / img_area;
            float raw_area_ratio = (raw_b.w * raw_b.h) / img_area;

            // ball_cx 是检测框中心点横坐标。
            // detect 后处理里 bbox.x 已经表示框中心 x，不是左上角。
            int   ball_cx    = static_cast<int>(b.x);
            int   ball_bottom_y = static_cast<int>(b.y + b.h * 0.5f);
            int   raw_ball_cx = static_cast<int>(raw_b.x);
            int   raw_ball_bottom_y = static_cast<int>(raw_b.y + raw_b.h * 0.5f);

            robot.area_ratio = area_ratio;
            robot.ball_cx    = ball_cx;
            observation.ball_cx = ball_cx;
            observation.ball_bottom_y = ball_bottom_y;
            observation.area_ratio = area_ratio;
            observation.confidence = dets[best].score;

            // 这条日志是调状态机最重要的观测点：
            //   area 越大，球越近；
            //   bottom_y 越大，球越靠近画面底部，通常也越接近车；
            //   cx 越接近 track_aim_center，越适合追踪直行；
            //   cx 越接近 grab_aim_center，越适合机械臂抓取；
            //   conf 是模型置信度；
            //   status 是进入本帧决策前上一轮留下的状态。
            LOGD("[DETECT] area=%.3f raw_area=%.3f cx=%d bottom_y=%d raw_bottom_y=%d conf=%.3f status=%s",
                 area_ratio, raw_area_ratio, ball_cx, ball_bottom_y,
                 raw_ball_bottom_y, dets[best].score,
                 status_name(robot.status));

            if (dets[best].score < TRACK_CONF_THRESH) {
                // 低置信度检测框直接忽略。
                //
                // 这类框常见于背景、反光、地面纹理等误检。
                // 低于 TRACK_CONF_THRESH 时，不允许它驱动底盘追踪，更不允许抓取。
                // 同时仍然执行 SEARCH，让车继续主动找真正的球。
                LOGD("[FILTER] ignore low-conf detection conf=%.3f need=%.3f area=%.3f bottom_y=%d cx=%d",
                     dets[best].score, TRACK_CONF_THRESH, area_ratio, ball_bottom_y, ball_cx);
                handle_no_valid_target(robot, motor, live_trace, observation,
                                       "low-conf only");
                continue;
            }

            if (area_ratio < TRACK_MIN_AREA) {
                // 面积太小的高置信度框也忽略。
                //
                // 实测中 area=0.002 左右的小框会在没有球时反复出现，
                // 这类框不应该让底盘进入 TRACK。
                robot.status = STATUS_SEARCH;
                LOGD("[FILTER] ignore tiny detection area=%.4f need=%.4f conf=%.3f cx=%d bottom_y=%d",
                     area_ratio, TRACK_MIN_AREA, dets[best].score, ball_cx, ball_bottom_y);
                handle_no_valid_target(robot, motor, live_trace, observation,
                                       "tiny detection only");
                continue;
            }

            // 追踪和抓取用两个不同中心：
            //
            // track_offset:
            //   追球阶段使用摄像头中心。只要人把球放在车正前方，
            //   车就应该认为“看到了，且大致在前方”。
            //
            // grab_offset:
            //   抓取阶段使用夹爪中心。夹爪和摄像头不共线时，用
            //   CAMERA_TO_GRIPPER_OFFSET_PX 修正。
            //
            // offset < 0：球在目标中心左边。
            // offset > 0：球在目标中心右边。
            // offset 绝对值越大，横向偏差越大。
            int  track_offset = ball_cx - track_aim_center;
            // Far continuous steering uses the filtered locked target. Once
            // stopped, aggressiveplus makes its close/grab decisions from the
            // current raw observation; keep that behavior exactly while the
            // selected raw box still belongs to our sticky target identity.
            int  grab_offset = raw_ball_cx - grab_aim_center;

            // 三种横向容忍范围：
            //
            // centered:
            //   很接近中心。远距离追球时可以放心直行。
            //
            // grab_centered:
            //   抓取前的横向容忍范围。球已经很近时，是否允许机械臂出手看这个。
            //
            // action_confident:
            //   检测置信度达到抓取动作阈值。低置信度框可以用于观察/追踪，
            //   但不能触发机械臂抓取。
            int abs_track_offset = abs(track_offset);
            bool centered = abs_track_offset <= TRACK_CENTER_MARGIN;
            bool bottom_ready = raw_ball_bottom_y >= GRAB_BOTTOM_Y;
            bool action_confident = dets[best].score >= ACTION_CONF_THRESH;
            bool grab_centered = abs(grab_offset) <= GRAB_CENTER_MARGIN;
            bool distance_ready = raw_area_ratio >= GRAB_AREA && bottom_ready;
            // near_zone 表示“已经比较接近，需要从距离脉冲切到保守微调”。
            // 这个阈值不能太早，否则 1m 左右就会进入很短的 near nudge，
            // 看起来像卡住；但也不能太晚，否则会恢复成撞球式前冲。
            bool near_zone = bottom_ready ||
                             raw_area_ratio >= GRAB_AREA * 0.88f;
            bool grab_ready = distance_ready && grab_centered && action_confident;
            const bool continuous_distance_zone = continuous_distance_allowed(
                area_ratio, ball_bottom_y,
                raw_area_ratio, raw_ball_bottom_y);
            if (!continuous_distance_zone &&
                !robot.pulse_approach_latched) {
                robot.pulse_approach_latched = true;
                LOGI("[TRACK] close-approach latch armed; continuous re-entry disabled "
                     "area=%.3f raw_area=%.3f bottom_y=%d raw_bottom_y=%d",
                     area_ratio, raw_area_ratio,
                     ball_bottom_y, raw_ball_bottom_y);
            }
            const bool continuous_zone =
                !robot.pulse_approach_latched &&
                continuous_tracking_allowed(
                    area_ratio, ball_bottom_y,
                    raw_area_ratio, raw_ball_bottom_y,
                    track_offset);

            // 一旦重新看到球，就清零搜索计数。
            // 这样下次丢球时，搜索动作会从固定方向重新开始，行为更可预测。
            robot.no_ball_count = 0;
            robot.search_step_count = 0;
            const int stable_detection_count = update_target_continuity(
                robot.pulse_target_continuity,
                raw_ball_cx, raw_area_ratio,
                TRACK_CENTER_MARGIN);

            // A continuous velocity must never flow across the boundary into
            // close alignment or an arm action. Stop synchronously, let the
            // main loop discard the cached moving frame, and make the pulse
            // controller decide again from a post-STOP image.
            if (HYBRID_TRACK_ENABLE && !continuous_zone &&
                live_trace.continuous_active()) {
                robot.status = STATUS_PRE_GRAB;
                robot.grab_confirm_count = 0;
                observation.state_after = status_name(robot.status);
                LOGI("[TRACK] continuous-to-pulse brake area=%.3f raw_area=%.3f "
                     "bottom_y=%d raw_bottom_y=%d offset=%d stop_area=%.3f "
                     "stop_bottom_y=%d settle=%dms",
                     area_ratio, raw_area_ratio, ball_bottom_y,
                     raw_ball_bottom_y, track_offset,
                     TRACK_CONTINUOUS_STOP_AREA,
                     TRACK_CONTINUOUS_STOP_BOTTOM_Y,
                     TRACK_BRAKE_SETTLE_US / 1000);
                live_trace.run_brake_settle(
                    motor, observation, "continuous_to_pulse_brake",
                    TRACK_BRAKE_SETTLE_US);
                capture.discardMotionFrames(
                    static_cast<unsigned int>(TRACK_BRAKE_DISCARD_FRAMES));
                continue;
            }

            if (grab_ready) {
                // 抓取准备分支。
                //
                // 同时满足：
                //   1. area >= GRAB_AREA，球已经足够近；
                //   2. bottom_y >= GRAB_BOTTOM_Y，距离够近；
                //   3. grab_offset 在 GRAB_CENTER_MARGIN 内，夹爪横向对准；
                //   4. conf >= ACTION_CONF_THRESH，检测足够可靠。
                //
                // 为什么不一到 GRAB_AREA 就立刻抓？
                //   因为单帧检测可能抖动，或者球横向还没对准夹爪。
                //   所以这里要求连续 GRAB_CONFIRM_THRESHOLD 帧满足条件。
                robot.status = STATUS_PRE_GRAB;

                // 近距离、大小合适、横向对准。
                //
                // 这一帧不再移动底盘，只增加确认计数。
                // 连续确认的目的：
                //   1. 过滤偶发检测抖动；
                //   2. 给底盘一点停稳时间；
                //   3. 避免一闪而过的误框触发机械臂。
                robot.grab_confirm_count++;
                LOGD("[PRE_GRAB] confirm %d/%d area=%.3f bottom_y=%d cx=%d grab_offset=%d conf=%.3f",
                     robot.grab_confirm_count, GRAB_CONFIRM_THRESHOLD,
                     raw_area_ratio, raw_ball_bottom_y,
                     raw_ball_cx, grab_offset, dets[best].score);
                observation.state_after = status_name(robot.status);
                live_trace.run_stop(motor, observation, "pre_grab_hold");
                if (live_trace.stop_requested()) break;

                if (robot.grab_confirm_count >= GRAB_CONFIRM_THRESHOLD) {
                    // 满足连续确认，正式进入抓取。
                    //
                    // 从这里开始，底盘必须保持停止，让机械臂动作在相对稳定的位置执行。
                    // 机械臂 pick 的具体角度在 arm/arm_controller.cpp 顶部调。
                    robot.status = STATUS_GRAB;
                    observation.state_after = status_name(robot.status);
                    live_trace.run_stop(motor, observation, "grab_hold");
                    if (live_trace.stop_requested()) break;

                    // 抓取前固定补偿。
                    //
                    // 默认 GRAB_LEFT_TURN_COUNT = 0，也就是不启用。
                    // 只有当大量测试证明“每次都稳定偏同一侧”，而且通过
                    // CAMERA_TO_GRIPPER_OFFSET_PX 还调不回来时，再打开这个补偿。
                    for (int i = 0; i < GRAB_LEFT_TURN_COUNT; i++) {
                        LOGD("[GRAB] Left turn compensation %d/%d", i + 1, GRAB_LEFT_TURN_COUNT);
                        live_trace.run_pulse(motor, observation, "grab_compensate_left",
                                             -GRAB_LEFT_TURN_SPEED,
                                             GRAB_LEFT_TURN_SPEED,
                                             GRAB_LEFT_TURN_US);
                        if (live_trace.stop_requested()) break;
                        usleep(100 * 1000);
                    }
                    if (live_trace.stop_requested()) break;

                    // 执行机械臂抓球序列：
                    //   open gripper -> 下探 -> close gripper -> 抬起
                    //
                    // 如果这里日志显示 arm disconnected，说明 /dev/ttyS3 或权限/接线有问题。
                    // 如果动作执行了但抓不到，多半是 arm_controller.cpp 的 PICK_JOINT_*
                    // 或 GRIPPER_* 需要调。
                    LOGI("[GRAB] Grab confirmed - executing arm pick");
                    bool pick_ok = false;
                    if (arm.is_connected()) {
                        pick_ok = arm.pick();
                        LOGI("[GRAB] Arm pick %s (weak grasp confirmation)",
                             pick_ok ? "completed" : "failed");
                        // pick() already ends at LIFT_*, our raised carry pose.
                        // Do not call move_origin() here: the bucket is high
                        // enough that lowering the arm would prevent delivery.
                        LOGI("[GRAB] Arm remains in raised carry pose");
                        // The arm and held ball can cover the camera during the
                        // sequence. Do not feed those cached frames into search.
                        capture.discardMotionFrames();
                    } else {
                        LOGW("[GRAB] Arm is not connected; skip pick action");
                    }

                    // A successful command begins the delivery half of the
                    // task loop.  There is no force/position feedback from the
                    // current gripper, so this is intentionally logged as a
                    // weak confirmation; a failed arm command must *not* make
                    // the robot drive to the bucket and perform an empty put.
                    robot.status = pick_ok ? STATUS_FIND_BUCKET : STATUS_RECOVER;
                    robot.carrying_ball = pick_ok;
                    robot.reset_ball_target();
                    robot.grab_confirm_count = 0;
                    robot.bucket_confirm_count = 0;
                    robot.no_bucket_count = 0;
                    robot.search_step_count = 0;
                    // For a failed pick, the arm-return and recovery pause
                    // provide a safe reacquisition window.  For a successful
                    // pick, the same pause clears the arm/ball occlusion before
                    // the HSV bucket search begins.
                    robot.no_ball_count = LOST_HOLD_FRAMES;
                    observation.state_after = status_name(robot.status);
                    live_trace.run_stop(motor, observation,
                                        pick_ok ? "pick_to_bucket_hold" : "recover_hold");
                    LOGI("[TASK] pick %s; next state=%s",
                         pick_ok ? "accepted" : "failed", status_name(robot.status));
                    usleep(POST_GRAB_PAUSE_US);
                }

            } else if (distance_ready && !action_confident) {
                // 距离和大小看起来合适，但置信度还不够高。
                //
                // 这种情况下不要继续往前冲，也不要机械臂抓取。
                // 先停车等下一帧，避免 0.7 左右的抖动框触发误抓。
                robot.status = STATUS_PRE_GRAB;
                robot.grab_confirm_count = 0;
                LOGD("[PRE_GRAB] low confidence hold conf=%.3f need=%.3f area=%.3f bottom_y=%d cx=%d grab_offset=%d",
                     dets[best].score, ACTION_CONF_THRESH,
                     raw_area_ratio, raw_ball_bottom_y,
                     raw_ball_cx, grab_offset);
                observation.state_after = status_name(robot.status);
                live_trace.run_stop(motor, observation, "low_confidence_hold");

            } else if (distance_ready && !grab_centered) {
                // 距离和大小已经合适，但横向没对准。
                //
                // 这时候目标是“把球调进中心”，不是继续向前。
                // 用短促原地微调，下一帧重新看视觉结果。
                robot.status = STATUS_PRE_GRAB;
                robot.grab_confirm_count = 0;
                LOGD("[ALIGN] close area=%.3f bottom_y=%d cx=%d grab_offset=%d pulse=%dms conf=%.3f",
                     raw_area_ratio, raw_ball_bottom_y,
                     raw_ball_cx, grab_offset,
                     CLOSE_ALIGN_PULSE_US / 1000, dets[best].score);
                observation.state_after = status_name(robot.status);
                if (grab_offset < 0) {
                    live_trace.run_pulse(motor, observation, "close_align_left",
                                         -CLOSE_ALIGN_SPEED, CLOSE_ALIGN_SPEED,
                                         CLOSE_ALIGN_PULSE_US);
                } else {
                    live_trace.run_pulse(motor, observation, "close_align_right",
                                         CLOSE_ALIGN_SPEED, -CLOSE_ALIGN_SPEED,
                                         CLOSE_ALIGN_PULSE_US);
                }

            } else {
                // 远距离追踪分支。
                //
                // 没有同时满足 GRAB_AREA 和 GRAB_BOTTOM_Y，说明球还没到抓取距离。
                // 这能避免“检测框面积偶然偏大，但球实际还在远处”时误触发抓取。
                // 这里的目标不是精细对准，而是平稳靠近球。
                //
                // 注意：这里尽量避免原地大转。
                // 原地大转会让球迅速离开视野，所以用“同向差速”走弧线：
                //   左转：左轮慢，右轮快；
                //   右转：左轮快，右轮慢。
                robot.status = STATUS_TRACK;
                observation.state_after = status_name(robot.status);
                robot.grab_confirm_count = 0;

                int turn_pulse_us = std::max(TURN_PULSE_MIN,
                                     std::min(TURN_PULSE_MAX,
                                              static_cast<int>(K_TURN_PULSE * area_ratio * 1000)));

                if (HYBRID_TRACK_ENABLE && continuous_zone) {
                    // Sample-and-hold visual servo: the previous command stays
                    // active while UVC/JPEG/RKNN process the next frame, but an
                    // independent lease watchdog stops it if that refresh does
                    // not arrive in time.
                    const ContinuousTrackCommand command =
                        compute_continuous_track_command(
                            area_ratio, ball_bottom_y,
                            raw_area_ratio, raw_ball_bottom_y,
                            track_offset);

                    LOGD("[TRACK] %s area=%.3f raw_area=%.3f bottom_y=%d "
                         "raw_bottom_y=%d decel=%.2f cx=%d offset=%d "
                         "cmd=%d/%d lease=%dms conf=%.3f",
                         command.action, area_ratio, raw_area_ratio,
                         ball_bottom_y, raw_ball_bottom_y,
                         command.slowdown_progress,
                         ball_cx, track_offset, command.left, command.right,
                         TRACK_CONTINUOUS_LEASE_US / 1000,
                         dets[best].score);
                    live_trace.run_continuous(
                        motor, observation, command.action,
                        command.left, command.right,
                        TRACK_CONTINUOUS_LEASE_US);
                } else if (robot.pulse_approach_latched) {
                    // The continuous controller owns only the far range. Once
                    // its distance boundary is crossed, use the complete,
                    // hardware-tested aggressiveplus pulse policy until grab.
                    // Raw geometry is safe here because `best` is still the
                    // detection associated with our sticky target lock.
                    const int pulse_track_offset =
                        raw_ball_cx - track_aim_center;
                    const int abs_pulse_track_offset = abs(pulse_track_offset);
                    const bool pulse_centered =
                        abs_pulse_track_offset <= TRACK_CENTER_MARGIN;
                    const float approach =
                        ball_approach_ratio(raw_area_ratio, GRAB_AREA);
                    const MotionPulsePlan base_forward_plan =
                        plan_centered_ball_approach(
                            approach, CHASE_SPEED, FORWARD_PULSE_US,
                            FAR_FORWARD_PULSE_US, CLOSE_ALIGN_SPEED,
                            CLOSE_ALIGN_PULSE_US);
                    const MotionPulsePlan forward_plan =
                        plan_stable_centered_ball_approach(
                            approach, stable_detection_count,
                            CHASE_SPEED, FORWARD_PULSE_US,
                            FAR_FORWARD_PULSE_US, CLOSE_ALIGN_SPEED,
                            base_forward_plan);
                    const int pulse_turn_us = std::max(
                        TURN_PULSE_MIN,
                        std::min(TURN_PULSE_MAX,
                                 static_cast<int>(
                                     K_TURN_PULSE * raw_area_ratio * 1000)));

                    if (near_zone) {
                        if (grab_centered) {
                            LOGD("[TRACK] near forward nudge area=%.3f bottom_y=%d "
                                 "cx=%d grab_offset=%d pulse=%dms speed=%d conf=%.3f",
                                 raw_area_ratio, raw_ball_bottom_y,
                                 raw_ball_cx, grab_offset,
                                 PULSE_APPROACH_US / 1000,
                                 PULSE_APPROACH_SPEED, dets[best].score);
                            live_trace.run_pulse(
                                motor, observation, "near_forward",
                                PULSE_APPROACH_SPEED, PULSE_APPROACH_SPEED,
                                PULSE_APPROACH_US);
                        } else if (grab_offset < 0) {
                            live_trace.run_pulse(
                                motor, observation, "near_align_left",
                                -CLOSE_ALIGN_SPEED, CLOSE_ALIGN_SPEED,
                                CLOSE_ALIGN_PULSE_US);
                        } else {
                            live_trace.run_pulse(
                                motor, observation, "near_align_right",
                                CLOSE_ALIGN_SPEED, -CLOSE_ALIGN_SPEED,
                                CLOSE_ALIGN_PULSE_US);
                        }
                    } else if (pulse_centered) {
                        LOGD("[TRACK] pulse adaptive-forward area=%.3f bottom_y=%d "
                             "cx=%d approach=%.2f stable=%d pulse=%dms speed=%d conf=%.3f",
                             raw_area_ratio, raw_ball_bottom_y, raw_ball_cx,
                             approach, stable_detection_count,
                             forward_plan.pulse_us / 1000,
                             forward_plan.left_speed, dets[best].score);
                        live_trace.run_pulse(
                            motor, observation, "pulse_forward",
                            forward_plan.left_speed,
                            forward_plan.right_speed,
                            forward_plan.pulse_us);
                    } else if (abs_pulse_track_offset <= TRACK_SOFT_MARGIN) {
                        if (approach < 0.40f) {
                            const MotionPulsePlan arc = plan_far_ball_arc(
                                pulse_track_offset,
                                PULSE_STEER_KP,
                                PULSE_STEER_MIN,
                                PULSE_STEER_MAX,
                                CLOSE_ALIGN_SPEED,
                                base_forward_plan);
                            live_trace.run_pulse(
                                motor, observation,
                                pulse_track_offset < 0
                                    ? "pulse_arc_left"
                                    : "pulse_arc_right",
                                arc.left_speed, arc.right_speed,
                                arc.pulse_us);
                        } else {
                            int aim_turn_speed = static_cast<int>(
                                PULSE_TURN_SPEED *
                                (0.75f + 0.25f * (1.0f - approach)));
                            int aim_turn_pulse_us = static_cast<int>(
                                TURN_PULSE_MIN +
                                (TURN_PULSE_MAX - TURN_PULSE_MIN) *
                                    (1.0f - approach));
                            aim_turn_speed = std::max(
                                CLOSE_ALIGN_SPEED,
                                std::min(PULSE_TURN_SPEED, aim_turn_speed));
                            aim_turn_pulse_us = std::max(
                                TURN_PULSE_MIN,
                                std::min(TURN_PULSE_MAX,
                                         aim_turn_pulse_us));
                            if (pulse_track_offset < 0) {
                                live_trace.run_pulse(
                                    motor, observation, "pulse_aim_left",
                                    -aim_turn_speed, aim_turn_speed,
                                    aim_turn_pulse_us);
                            } else {
                                live_trace.run_pulse(
                                    motor, observation, "pulse_aim_right",
                                    aim_turn_speed, -aim_turn_speed,
                                    aim_turn_pulse_us);
                            }
                        }
                    } else if (pulse_track_offset < 0) {
                        live_trace.run_pulse(
                            motor, observation, "pulse_turn_left",
                            -PULSE_TURN_SPEED, PULSE_TURN_SPEED, pulse_turn_us);
                    } else {
                        live_trace.run_pulse(
                            motor, observation, "pulse_turn_right",
                            PULSE_TURN_SPEED, -PULSE_TURN_SPEED, pulse_turn_us);
                    }
                } else if (centered) {
                    // 横向对准后，根据球的远近决定前进速度和脉冲时间：
                    //   - 远：速度更接近 CHASE_SPEED，脉冲更接近 FORWARD_PULSE_US；
                    //   - 近：速度/脉冲逐步收短，避免一口气冲到球上。
                    float approach = area_ratio / std::max(0.001f, GRAB_AREA * 0.88f);
                    approach = std::max(0.0f, std::min(1.0f, approach));
                    int forward_speed = static_cast<int>(
                        CLOSE_ALIGN_SPEED + (CHASE_SPEED - CLOSE_ALIGN_SPEED) * (1.0f - approach));
                    int forward_pulse_us = static_cast<int>(
                        CLOSE_ALIGN_PULSE_US + (FORWARD_PULSE_US - CLOSE_ALIGN_PULSE_US) * (1.0f - approach));
                    forward_speed = std::max(CLOSE_ALIGN_SPEED, std::min(CHASE_SPEED, forward_speed));
                    forward_pulse_us = std::max(CLOSE_ALIGN_PULSE_US,
                                                std::min(FORWARD_PULSE_US, forward_pulse_us));

                    LOGD("[TRACK] forward distance-pulse area=%.3f bottom_y=%d cx=%d approach=%.2f pulse=%dms speed=%d conf=%.3f",
                         area_ratio, ball_bottom_y, ball_cx, approach,
                         forward_pulse_us / 1000, forward_speed, dets[best].score);
                    live_trace.run_pulse(motor, observation, "forward",
                                         forward_speed, forward_speed,
                                         forward_pulse_us);
                } else if (abs_track_offset <= TRACK_SOFT_MARGIN) {
                    // 中距离方向修正：
                    // 球还没正对时只原地转向，不向前走。等下一帧进入
                    // centered 后再前进，避免“转一下走一下”导致越走越偏。
                    float approach = area_ratio / std::max(0.001f, GRAB_AREA * 0.88f);
                    approach = std::max(0.0f, std::min(1.0f, approach));
                    int aim_turn_speed = static_cast<int>(TURN_SPEED * (0.75f + 0.25f * (1.0f - approach)));
                    int aim_turn_pulse_us = static_cast<int>(
                        TURN_PULSE_MIN + (TURN_PULSE_MAX - TURN_PULSE_MIN) * (1.0f - approach));
                    aim_turn_speed = std::max(CLOSE_ALIGN_SPEED, std::min(TURN_SPEED, aim_turn_speed));
                    aim_turn_pulse_us = std::max(TURN_PULSE_MIN,
                                                 std::min(TURN_PULSE_MAX, aim_turn_pulse_us));
                    if (track_offset < 0) {
                        LOGD("[TRACK] aim left area=%.3f bottom_y=%d cx=%d track_offset=%d approach=%.2f pulse=%dms speed=%d conf=%.3f",
                             area_ratio, ball_bottom_y, ball_cx, track_offset,
                             approach, aim_turn_pulse_us / 1000, aim_turn_speed, dets[best].score);
                        live_trace.run_pulse(motor, observation, "aim_left",
                                             -aim_turn_speed, aim_turn_speed,
                                             aim_turn_pulse_us);
                    } else {
                        LOGD("[TRACK] aim right area=%.3f bottom_y=%d cx=%d track_offset=%d approach=%.2f pulse=%dms speed=%d conf=%.3f",
                             area_ratio, ball_bottom_y, ball_cx, track_offset,
                             approach, aim_turn_pulse_us / 1000, aim_turn_speed, dets[best].score);
                        live_trace.run_pulse(motor, observation, "aim_right",
                                             aim_turn_speed, -aim_turn_speed,
                                             aim_turn_pulse_us);
                    }
                } else {
                    // 偏得比较厉害时，再用老式原地短脉冲转向。
                    // 这里只给短一下，避免像连续转向那样过激。
                    if (track_offset < 0) {
                        LOGD("[TRACK] turn left area=%.3f bottom_y=%d cx=%d track_offset=%d pulse=%dms speed=%d conf=%.3f",
                             area_ratio, ball_bottom_y, ball_cx, track_offset,
                             turn_pulse_us / 1000, TURN_SPEED, dets[best].score);
                        live_trace.run_pulse(motor, observation, "turn_left",
                                             -TURN_SPEED, TURN_SPEED,
                                             turn_pulse_us);
                    } else {
                        LOGD("[TRACK] turn right area=%.3f bottom_y=%d cx=%d track_offset=%d pulse=%dms speed=%d conf=%.3f",
                             area_ratio, ball_bottom_y, ball_cx, track_offset,
                             turn_pulse_us / 1000, TURN_SPEED, dets[best].score);
                        live_trace.run_pulse(motor, observation, "turn_right",
                                             TURN_SPEED, -TURN_SPEED,
                                             turn_pulse_us);
                    }
                }
            }

        } else {
            // 当前帧没有检测到球。
            //
            // 这可能有几种原因：
            //   1. 画面里确实没有球；
            //   2. 球太近或太偏，已经出了摄像头视野；
            //   3. 光照/曝光导致模型置信度过低；
            //   4. 车刚运动完，画面模糊。
            //
            // 策略：不要高速乱转，而是低速单向分步扫描。
            // 每次只转 SEARCH_PULSE_US，然后停一下，等待下一帧检测结果。
            BallSelection selection = select_locked_ball(robot, dets);
            handle_no_valid_target(
                robot, motor, live_trace, observation,
                selection.ambiguous_match
                    ? "target association ambiguous"
                    : (selection.lock_held_without_match
                    ? "locked target temporarily missing"
                    : "no ball"),
                selection.lock_held_without_match,
                selection.close_target_missing,
                selection.close_target_miss_count,
                selection.ambiguous_match);
        }

        // FPS — only print when a ball is detected
        gettimeofday(&t_end, nullptr);
        long frame_us = (t_end.tv_sec  - t_start.tv_sec)  * 1000000L
                      + (t_end.tv_usec - t_start.tv_usec);
        frame_cnt++;
        total_us += frame_us;
        if (!dets.empty()) {
            printf("[FPS] %.2f  avg: %.2f  (%.1fms)\n",
                   1e6f / frame_us,
                   1e6f * frame_cnt / total_us,
                   frame_us / 1000.0f);
        }
    }

    if (live_trace.stop_requested()) {
        LOGI("[live-trace] automatic stop complete");
    }
    if (g_exit_requested) {
        LOGI("[signal] shutdown requested; motor lease cancelled");
    }

    free(mjpeg_buf);
    free(rgb_buf);
    cleanup_and_exit();
    g_live_trace = nullptr;
    return 0;
}
