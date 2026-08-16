#include <algorithm>
#include <cstdio>

#include "control/pulse_policy.hpp"

namespace {

bool expect(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", message);
    return false;
}

MotionPulsePlan old_centered_plan(float approach)
{
    const int close_speed = 14;
    const int chase_speed = 44;
    const int close_pulse = 38000;
    const int forward_pulse = 95000;
    int speed = static_cast<int>(
        close_speed + (chase_speed - close_speed) * (1.0f - approach));
    int pulse = static_cast<int>(
        close_pulse + (forward_pulse - close_pulse) * (1.0f - approach));
    speed = std::max(close_speed, std::min(chase_speed, speed));
    pulse = std::max(close_pulse, std::min(forward_pulse, pulse));
    return MotionPulsePlan{speed, speed, pulse};
}

} // namespace

int main()
{
    bool ok = true;

    for (float approach : {0.40f, 0.55f, 0.75f, 1.0f}) {
        const MotionPulsePlan old_plan = old_centered_plan(approach);
        const MotionPulsePlan new_plan = plan_centered_ball_approach(
            approach, 44, 95000, 150000, 14, 38000);
        ok &= expect(new_plan.left_speed == old_plan.left_speed,
                     "near/mid ball speed must match previous curve");
        ok &= expect(new_plan.pulse_us == old_plan.pulse_us,
                     "near/mid ball pulse must match previous curve");
    }

    int previous_pulse = 150001;
    for (int step = 0; step <= 100; ++step) {
        const float approach = step / 100.0f;
        const MotionPulsePlan plan = plan_centered_ball_approach(
            approach, 44, 95000, 150000, 14, 38000);
        ok &= expect(plan.pulse_us <= 150000,
                     "far ball pulse must stay bounded");
        ok &= expect(plan.pulse_us <= previous_pulse,
                     "ball pulse must not grow while approaching");
        previous_pulse = plan.pulse_us;
    }

    const MotionPulsePlan far = plan_centered_ball_approach(
        0.0f, 44, 95000, 150000, 14, 38000);
    ok &= expect(far.left_speed == 44 && far.pulse_us == 150000,
                 "fully far target should use configured far limit");

    const MotionPulsePlan arc_left = plan_far_ball_arc(
        -100, 0.16f, 7, 24, 14, far);
    const MotionPulsePlan arc_right = plan_far_ball_arc(
        100, 0.16f, 7, 24, 14, far);
    ok &= expect(arc_left.left_speed > 0 && arc_left.right_speed > 0,
                 "left arc must keep both wheels moving forward");
    ok &= expect(arc_left.left_speed < arc_left.right_speed,
                 "left arc must slow the left wheel");
    ok &= expect(arc_right.left_speed > arc_right.right_speed &&
                 arc_right.right_speed > 0,
                 "right arc must slow the right wheel without reversing");

    const MotionPulsePlan bucket_far = plan_bucket_approach(
        200, 470, 30, 30, 90000, 20, 50000);
    const MotionPulsePlan bucket_mid = plan_bucket_approach(
        330, 470, 30, 30, 90000, 20, 50000);
    const MotionPulsePlan bucket_near = plan_bucket_approach(
        440, 470, 30, 30, 90000, 20, 50000);
    ok &= expect(bucket_far.left_speed == 30 && bucket_far.pulse_us == 90000,
                 "far bucket should use configured fast limit");
    ok &= expect(bucket_far.left_speed >= bucket_mid.left_speed &&
                 bucket_mid.left_speed >= bucket_near.left_speed,
                 "bucket speed must decrease toward delivery boundary");
    ok &= expect(bucket_far.pulse_us >= bucket_mid.pulse_us &&
                 bucket_mid.pulse_us >= bucket_near.pulse_us,
                 "bucket pulse must decrease toward delivery boundary");
    ok &= expect(bucket_near.left_speed == 20 && bucket_near.pulse_us == 50000,
                 "near bucket must preserve previous conservative values");

    if (!ok) return 1;
    std::puts("pulse_policy_test: PASS");
    return 0;
}
