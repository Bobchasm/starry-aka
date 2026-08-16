#include <algorithm>
#include <cstdio>

#include "control/pulse_policy.hpp"
#include "control/target_policy.hpp"

namespace {

bool expect(bool condition, const char* message)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", message);
    return false;
}

} // namespace

int main()
{
    bool ok = true;

    const MotionPulsePlan base = plan_centered_ball_approach(
        0.70f, 44, 95000, 150000, 14, 38000);
    const MotionPulsePlan stable = plan_stable_centered_ball_approach(
        0.70f, 3, 44, 95000, 150000, 14, base);
    ok &= expect(stable.left_speed >= base.left_speed,
                 "stable pulse must not lose breakaway speed");
    ok &= expect(stable.pulse_us > base.pulse_us,
                 "stable target must coalesce pulse work");

    const MotionPulsePlan near = plan_centered_ball_approach(
        0.90f, 44, 95000, 150000, 14, 38000);
    const MotionPulsePlan near_stable = plan_stable_centered_ball_approach(
        0.90f, 3, 44, 95000, 150000, 14, near);
    ok &= expect(near_stable.left_speed == near.left_speed &&
                     near_stable.pulse_us == near.pulse_us,
                 "final ten percent must not receive adaptive acceleration");

    const MotionPulsePlan bucket_far = plan_bucket_approach(
        200, 470, 30, 30, 90000, 20, 50000);
    const MotionPulsePlan bucket_near = plan_bucket_approach(
        440, 470, 30, 30, 90000, 20, 50000);
    ok &= expect(bucket_far.left_speed == 30 &&
                     bucket_far.pulse_us == 90000,
                 "far bucket plan must use the aggressive profile");
    ok &= expect(bucket_near.left_speed == 20 &&
                     bucket_near.pulse_us == 50000,
                 "near bucket plan must restore conservative values");

    ok &= expect(plan_progressive_search_pulse(130000, 1) == 130000 &&
                     plan_progressive_search_pulse(130000, 2) == 156000 &&
                     plan_progressive_search_pulse(130000, 9) == 182000,
                 "search sweep must expand as 100/120/140 percent");

    ok &= expect(plan_close_target_recovery(1, 12, 2, false) ==
                     CloseTargetRecoveryAction::Hold &&
                     plan_close_target_recovery(2, 12, 2, false) ==
                     CloseTargetRecoveryAction::Hold &&
                     plan_close_target_recovery(3, 12, 2, false) ==
                     CloseTargetRecoveryAction::Backoff,
                 "close loss must recheck twice before a small backoff");
    ok &= expect(plan_close_target_recovery(3, 12, 2, true) ==
                     CloseTargetRecoveryAction::Hold,
                 "ambiguous close candidates must never trigger motion");
    ok &= expect(plan_close_target_recovery(13, 12, 2, false) ==
                     CloseTargetRecoveryAction::Exhausted,
                 "close recovery must end after its bounded miss window");

    TargetContinuityState continuity;
    ok &= expect(update_target_continuity(continuity, 320, 0.05f, 65) == 1,
                 "first target observation starts continuity");
    ok &= expect(update_target_continuity(continuity, 340, 0.07f, 65) == 2,
                 "nearby growing target continues stability");
    ok &= expect(update_target_continuity(continuity, 600, 0.02f, 65) == 1,
                 "abrupt target jump resets stability");

    if (!ok) return 1;
    std::puts("pulse_policy_test: PASS");
    return 0;
}
