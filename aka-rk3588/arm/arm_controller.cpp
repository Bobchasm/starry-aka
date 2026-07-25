#include "arm_controller.hpp"

#include <cstdio>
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
static const float ORIGIN_JOINT_0 = 200.0f;
static const float ORIGIN_JOINT_1 = 30.0f;
static const float ORIGIN_JOINT_2 = 90.0f;

// 抓球下探姿态：pick 动作中，夹爪打开后会移动到这里。
// 这是最关键的一组机械臂参数。
static const float PICK_JOINT_0 = 230.0f;
static const float PICK_JOINT_1 = 70.0f;
static const float PICK_JOINT_2 = 150.0f;

// 抓住球后的抬起姿态。
// 如果抓到后球会掉，先让 LIFT 动作慢一点，再看是否需要改角度。
static const float LIFT_JOINT_0 = 130.0f;
static const float LIFT_JOINT_1 = 30.0f;
static const float LIFT_JOINT_2 = 90.0f;

// 放球姿态：put 动作使用。
static const float PUT_JOINT_0 = 160.0f;
static const float PUT_JOINT_1 = 110.0f;
static const float PUT_JOINT_2 = 90.0f;

// 夹爪角度。
//   打不开：增大 GRIPPER_OPEN_ANGLE。
//   闭合太松夹不住：根据实际方向调 GRIPPER_CLOSE_ANGLE。
//   闭合太紧卡舵机：反向调 GRIPPER_CLOSE_ANGLE，避免长时间堵转。
static const float GRIPPER_OPEN_ANGLE  = 150.0f;
static const float GRIPPER_CLOSE_ANGLE = 90.0f;

// 机械臂动作节奏。
//   ARM_MOVE_MS：每一步舵机运动时间。
//   ARM_SETTLE_MS：每一步完成后的等待时间。
//   动作太急、球被推走：两个都调大。
//   动作太慢影响流程：确认稳定后再逐步调小。
static const int ARM_MOVE_MS = 1000;
static const int ARM_SETTLE_MS = 1000;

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
    : driver_(driver), current_positions_({ORIGIN_JOINT_0, ORIGIN_JOINT_1, ORIGIN_JOINT_2})
{
    load_default_sequences();
}

bool ArmController::connect()
{
    return driver_ && driver_->connect();
}

void ArmController::disconnect()
{
    if (driver_) driver_->disconnect();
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
    if (!connect()) return false;

    for (const ArmStep& step : it->second) {
        if (!execute_step(step)) {
            std::fprintf(stderr, "[ArmController] Action failed: %s\n", action_name.c_str());
            return false;
        }
    }
    return true;
}

bool ArmController::move_origin()
{
    return execute_action_sequence("origin");
}

bool ArmController::pick()
{
    return execute_action_sequence("pick");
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

    sequences_["pick"] = {
        gripper_step(GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        joint_step(PICK_JOINT_0, PICK_JOINT_1, PICK_JOINT_2, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        gripper_step(GRIPPER_CLOSE_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        joint_step(LIFT_JOINT_0, LIFT_JOINT_1, LIFT_JOINT_2, ARM_MOVE_MS),
    };

    sequences_["put"] = {
        joint_step(PUT_JOINT_0, PUT_JOINT_1, PUT_JOINT_2, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        gripper_step(GRIPPER_OPEN_ANGLE, ARM_MOVE_MS),
        delay_step(ARM_SETTLE_MS),
        joint_step(LIFT_JOINT_0, LIFT_JOINT_1, LIFT_JOINT_2, ARM_MOVE_MS),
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
