#include "arm_controller.hpp"

#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits.h>
#include <string>
#include <unistd.h>

namespace {

// ── ZP10S 机械臂参数：现场调抓取成功率主要改这里 ───────────────────────────────
// 三个角度分别对应 servo0 / servo1 / servo2，单位是度。
// 当前封装里 servo2 同时被当作夹爪角度使用。
//
// 调参建议：
//   1. 先单独运行 test-arm origin，确认初始姿态安全。
//   2. 再运行 test-arm pick，看爪子下探位置和闭合效果。
//   3. 如果爪子在球前/球后落下：优先调 PICK_JOINT_0。
//   4. 如果爪子太高/太低：优先调 PICK_JOINT_1。
//   5. 如果爪子张开不够：调大 GRIPPER_OPEN_ANGLE。
//   6. 如果夹不住：调 GRIPPER_CLOSE_ANGLE。
//   7. 如果动作太快导致球被拨走：调大 ARM_MOVE_MS 和 ARM_SETTLE_MS。

// 原点/待机姿态：开机后会先移动到这里。
// 如果这个姿态会撞车身或挡住摄像头，优先改 ORIGIN_JOINT_*。
static float ORIGIN_JOINT_0 = 180.0f;
static float ORIGIN_JOINT_1 = 120.0f;
static float ORIGIN_JOINT_2 = 90.0f;

// 抓球下探姿态：pick 动作中，夹爪打开后会移动到这里。
// 这是最关键的一组机械臂参数。
static float PICK_JOINT_0 = 235.0f;
static float PICK_JOINT_1 = 165.0f;
static float PICK_JOINT_2 = 90.0f;

// 抓住球后的抬起姿态。
// 如果抓到后球会掉，先让 LIFT 动作慢一点，再看是否需要改角度。
static float LIFT_JOINT_0 = 130.0f;
static float LIFT_JOINT_1 = 30.0f;
static float LIFT_JOINT_2 = 90.0f;

// 高桶运输姿态：大臂抬高，前臂保持平直，避免夹爪仍向下折而
// 低于桶沿。独立于 LIFT_*，因此不会影响已经调好的抓球下探/抬起。
static float CARRY_JOINT_0 = 130.0f;
static float CARRY_JOINT_1 = 90.0f;
static float CARRY_JOINT_2 = 90.0f;

// 放球姿态：put 动作使用。
static float PUT_JOINT_0 = 160.0f;
static float PUT_JOINT_1 = 110.0f;
static float PUT_JOINT_2 = 90.0f;

// 夹爪角度。
//   打不开：增大 GRIPPER_OPEN_ANGLE。
//   闭合太松夹不住：根据实际方向调 GRIPPER_CLOSE_ANGLE。
//   闭合太紧卡舵机：反向调 GRIPPER_CLOSE_ANGLE，避免长时间堵转。
static float GRIPPER_OPEN_ANGLE  = 150.0f;
static float GRIPPER_CLOSE_ANGLE = 90.0f;

// 机械臂动作节奏。
//   ARM_MOVE_MS：每一步舵机运动时间。
//   ARM_SETTLE_MS：每一步完成后的等待时间。
//   动作太急、球被推走：两个都调大。
//   动作太慢影响流程：确认稳定后再逐步调小。
static int ARM_MOVE_MS = 350;
static int ARM_SETTLE_MS = 150;

static const char* DEFAULT_ARM_CONFIG_PATH = "/home/orangepi/starry/app/tennis.conf";

static std::string trim_copy(const std::string& s)
{
    size_t begin = 0;
    while (begin < s.size() && std::isspace(static_cast<unsigned char>(s[begin]))) begin++;

    size_t end = s.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(s[end - 1]))) end--;

    return s.substr(begin, end - begin);
}

static bool parse_int(const std::string& text, int* out)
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

static bool parse_float(const std::string& text, float* out)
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

static bool set_arm_config_value(const std::string& key, const std::string& value)
{
#define SET_ARM_FLOAT(name) \
    if (key == #name) { \
        float parsed = 0.0f; \
        if (!parse_float(value, &parsed)) return false; \
        name = parsed; \
        return true; \
    }

#define SET_ARM_INT(name) \
    if (key == #name) { \
        int parsed = 0; \
        if (!parse_int(value, &parsed)) return false; \
        name = parsed; \
        return true; \
    }

    SET_ARM_FLOAT(ORIGIN_JOINT_0)
    SET_ARM_FLOAT(ORIGIN_JOINT_1)
    SET_ARM_FLOAT(ORIGIN_JOINT_2)
    SET_ARM_FLOAT(PICK_JOINT_0)
    SET_ARM_FLOAT(PICK_JOINT_1)
    SET_ARM_FLOAT(PICK_JOINT_2)
    SET_ARM_FLOAT(LIFT_JOINT_0)
    SET_ARM_FLOAT(LIFT_JOINT_1)
    SET_ARM_FLOAT(LIFT_JOINT_2)
    SET_ARM_FLOAT(CARRY_JOINT_0)
    SET_ARM_FLOAT(CARRY_JOINT_1)
    SET_ARM_FLOAT(CARRY_JOINT_2)
    SET_ARM_FLOAT(PUT_JOINT_0)
    SET_ARM_FLOAT(PUT_JOINT_1)
    SET_ARM_FLOAT(PUT_JOINT_2)
    SET_ARM_FLOAT(GRIPPER_OPEN_ANGLE)
    SET_ARM_FLOAT(GRIPPER_CLOSE_ANGLE)
    SET_ARM_INT(ARM_MOVE_MS)
    SET_ARM_INT(ARM_SETTLE_MS)

    return false;

#undef SET_ARM_FLOAT
#undef SET_ARM_INT
}

static void load_arm_runtime_config_once()
{
    static bool loaded = false;
    if (loaded) return;
    loaded = true;

    const char* env_path = std::getenv("TENNIS_CONFIG");
    const char* path = env_path ? env_path : DEFAULT_ARM_CONFIG_PATH;
    std::ifstream in(path);
    if (!in.is_open()) return;

    int applied = 0;
    std::string line;
    while (std::getline(in, line)) {
        size_t comment = line.find('#');
        if (comment != std::string::npos) line = line.substr(0, comment);
        line = trim_copy(line);
        if (line.empty()) continue;

        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = trim_copy(line.substr(0, eq));
        std::string value = trim_copy(line.substr(eq + 1));
        if (!key.empty() && !value.empty() && set_arm_config_value(key, value)) {
            applied++;
        }
    }

    std::fprintf(stderr, "[ArmController] loaded %d arm parameter(s) from %s\n", applied, path);
}

ArmStep joint_step(float s0, float s1, float s2, int duration_ms = 1000)
{
    return ArmStep{ArmStepType::Joint, {s0, s1, s2}, 0.0f, duration_ms};
}

ArmStep gripper_step(float position, int duration_ms = 1000)
{
    return ArmStep{ArmStepType::Gripper, {}, position, duration_ms};
}

ArmStep delay_step(int duration_ms)
{
    return ArmStep{ArmStepType::Delay, {}, 0.0f, duration_ms};
}

} // namespace

ArmController::ArmController(ArmDriver* driver)
    : driver_(driver), current_positions_({})
{
    load_arm_runtime_config_once();
    current_positions_ = {ORIGIN_JOINT_0, ORIGIN_JOINT_1, ORIGIN_JOINT_2};
    load_default_sequences();
}

bool ArmController::connect()
{
    const bool was_connected = is_connected();
    const bool connected = driver_ && driver_->connect();
    if (!connected || !was_connected) {
        gripper_preopened_ = false;
    }
    return connected;
}

void ArmController::disconnect()
{
    if (driver_) driver_->disconnect();
    gripper_preopened_ = false;
}

bool ArmController::is_connected() const
{
    return driver_ && driver_->is_connected();
}

bool ArmController::execute_action_sequence(const std::string& action_name)
{
    auto it = sequences_.find(action_name);
    if (it == sequences_.end()) {
        std::fprintf(stderr, "[ArmController] Unknown action: %s\n", action_name.c_str());
        return false;
    }
    if (!connect()) {
        gripper_preopened_ = false;
        return false;
    }

    // The shortened pick sequence is safe only after this controller has
    // successfully established the raised, open-gripper search pose.  Check
    // after connect(), which invalidates the state whenever it had to reopen
    // the device, and retain the original full pick as the safe fallback.
    if (action_name == "pick_preopened" && !gripper_preopened_) {
        std::fprintf(stderr,
                     "[ArmController] gripper pre-open not confirmed; using full pick\n");
        return execute_action_sequence("pick");
    }

    for (const ArmStep& step : it->second) {
        if (!execute_step(step)) {
            std::fprintf(stderr, "[ArmController] Action failed: %s\n", action_name.c_str());
            gripper_preopened_ = false;
            return false;
        }
    }

    if (action_name == "search" || action_name == "put" ||
        action_name == "open_gripper") {
        gripper_preopened_ = true;
    } else if (action_name == "origin" || action_name == "carry" ||
               action_name == "pick" || action_name == "pick_preopened" ||
               action_name == "close_gripper") {
        gripper_preopened_ = false;
    }
    return true;
}

bool ArmController::move_origin()
{
    return execute_action_sequence("origin");
}

bool ArmController::move_carry()
{
    return execute_action_sequence("carry");
}

bool ArmController::move_search()
{
    return execute_action_sequence("search");
}

bool ArmController::pick()
{
    return execute_action_sequence("pick");
}

bool ArmController::pick_preopened()
{
    return execute_action_sequence("pick_preopened");
}

bool ArmController::put()
{
    return execute_action_sequence("put");
}

bool ArmController::open_gripper()
{
    return execute_action_sequence("open_gripper");
}

bool ArmController::close_gripper()
{
    return execute_action_sequence("close_gripper");
}

void ArmController::load_default_sequences()
{
    sequences_["origin"] = {
        joint_step(ORIGIN_JOINT_0, ORIGIN_JOINT_1, ORIGIN_JOINT_2, ARM_MOVE_MS),
    };

    // Safe raised, straight-forearm pose for carrying a ball to a high delivery
    // bucket. `pick` finishes here with the gripper closed; `put` returns to the
    // separate open-gripper search pose below.
    sequences_["carry"] = {
        joint_step(CARRY_JOINT_0, CARRY_JOINT_1, CARRY_JOINT_2, ARM_MOVE_MS),
    };

    // Ball-search pose: keep the arm raised while opening the gripper ahead of
    // time. This overlaps the otherwise redundant first pick step with startup
    // or the previous delivery cycle, without changing the calibrated reach,
    // close, settle, or lift phases.
    sequences_["search"] = {
        joint_step(CARRY_JOINT_0, CARRY_JOINT_1,
                   GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
    };

    sequences_["pick"] = {
        gripper_step(GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        // Keep the gripper open while the arm moves down to the ball.
        // servo2 is the gripper on this robot, so using PICK_JOINT_2 here can
        // make the claw close during the reach motion. The close command must
        // happen only after the reach has completed and settled.
        joint_step(PICK_JOINT_0, PICK_JOINT_1, GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        gripper_step(GRIPPER_CLOSE_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        joint_step(CARRY_JOINT_0, CARRY_JOINT_1, CARRY_JOINT_2, ARM_MOVE_MS),
    };

    sequences_["pick_preopened"] = {
        // move_search() already completed the open command. Keep the gripper
        // open during reach, then preserve the original settle/close/lift path.
        joint_step(PICK_JOINT_0, PICK_JOINT_1,
                   GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        gripper_step(GRIPPER_CLOSE_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        joint_step(CARRY_JOINT_0, CARRY_JOINT_1, CARRY_JOINT_2, ARM_MOVE_MS),
    };

    sequences_["put"] = {
        joint_step(PUT_JOINT_0, PUT_JOINT_1, PUT_JOINT_2, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        gripper_step(GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        // Return directly to the next ball's raised search pose. Keeping the
        // empty gripper open does not alter release.
        joint_step(CARRY_JOINT_0, CARRY_JOINT_1,
                   GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
    };

    sequences_["open_gripper"] = {
        gripper_step(GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
    };

    sequences_["close_gripper"] = {
        gripper_step(GRIPPER_CLOSE_ANGLE, ARM_MOVE_MS),
    };
}

bool ArmController::execute_step(const ArmStep& step)
{
    switch (step.type) {
    case ArmStepType::Joint:
        if (!driver_->move_to_joint_positions(step.positions, step.duration_ms)) {
            return false;
        }
        current_positions_ = step.positions;
        usleep(step.duration_ms * 1000);
        return true;

    case ArmStepType::Gripper: {
        std::vector<float> next = current_positions_;
        if (next.size() < 3) next = {ORIGIN_JOINT_0, ORIGIN_JOINT_1, ORIGIN_JOINT_2};
        next[2] = step.position;
        if (!driver_->move_to_joint_positions(next, step.duration_ms)) {
            return false;
        }
        current_positions_ = next;
        usleep(step.duration_ms * 1000);
        return true;
    }

    case ArmStepType::Delay:
        usleep(step.duration_ms * 1000);
        return true;
    }

    return false;
}
