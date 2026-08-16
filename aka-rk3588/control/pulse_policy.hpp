#ifndef CONTROL_PULSE_POLICY_HPP
#define CONTROL_PULSE_POLICY_HPP

#include <algorithm>
#include <cmath>

struct MotionPulsePlan {
    int left_speed = 0;
    int right_speed = 0;
    int pulse_us = 0;
};

inline float control_clamp01(float value)
{
    return std::max(0.0f, std::min(1.0f, value));
}

inline float ball_approach_ratio(float area_ratio, float grab_area)
{
    return control_clamp01(area_ratio / std::max(0.001f, grab_area * 0.88f));
}

// Preserve the previous distance-based speed/pulse curve from 40% approach
// onward. Only the genuinely far portion receives an extra pulse-duration
// boost, so the existing near-ball braking and alignment behaviour is intact.
inline MotionPulsePlan plan_centered_ball_approach(
    float approach,
    int chase_speed,
    int normal_forward_pulse_us,
    int far_forward_pulse_us,
    int close_align_speed,
    int close_align_pulse_us)
{
    approach = control_clamp01(approach);
    int speed = static_cast<int>(
        close_align_speed +
        (chase_speed - close_align_speed) * (1.0f - approach));
    int pulse_us = static_cast<int>(
        close_align_pulse_us +
        (normal_forward_pulse_us - close_align_pulse_us) * (1.0f - approach));
    speed = std::max(close_align_speed, std::min(chase_speed, speed));
    pulse_us = std::max(close_align_pulse_us,
                        std::min(normal_forward_pulse_us, pulse_us));

    const float far_blend = control_clamp01((0.40f - approach) / 0.40f);
    const int far_limit_us = std::max(normal_forward_pulse_us,
                                      far_forward_pulse_us);
    pulse_us += static_cast<int>((far_limit_us - pulse_us) * far_blend);
    pulse_us = std::min(far_limit_us, pulse_us);
    return MotionPulsePlan{speed, speed, pulse_us};
}

// A short, low-speed command can be dominated by drivetrain backlash and by
// the two motors reaching closed-loop speed at slightly different times.  For
// the middle part of a centred approach, raise the command toward a value
// derived from the existing close/chase speeds.  Once approach reaches 90%,
// the original speed is returned exactly.
//
// After two spatially-consistent detections, also coalesce part of the next
// forward step into the current one.  The pulse is capped at one configured
// normal pulse beyond the far limit, and the boost fades continuously to zero
// before the near-grab zone.
inline MotionPulsePlan plan_stable_centered_ball_approach(
    float approach,
    int stable_detection_count,
    int chase_speed,
    int normal_forward_pulse_us,
    int far_forward_pulse_us,
    int close_align_speed,
    const MotionPulsePlan& base)
{
    approach = control_clamp01(approach);
    MotionPulsePlan plan = base;

    const float breakaway_blend =
        control_clamp01((0.90f - approach) / 0.30f);
    const int breakaway_speed = (chase_speed + close_align_speed) / 2;
    if (plan.left_speed < breakaway_speed) {
        const int raised_speed = plan.left_speed + static_cast<int>(
            (breakaway_speed - plan.left_speed) * breakaway_blend);
        plan.left_speed = raised_speed;
        plan.right_speed = raised_speed;
    }

    if (stable_detection_count >= 2 && approach < 0.90f) {
        const float distance_blend =
            control_clamp01((0.90f - approach) / 0.90f);
        const float stability_blend =
            control_clamp01((stable_detection_count - 1) / 2.0f);
        const float pulse_scale =
            1.0f + 0.65f * distance_blend * stability_blend;
        const int coalesced_limit =
            std::max(base.pulse_us,
                     std::max(far_forward_pulse_us, normal_forward_pulse_us) +
                         normal_forward_pulse_us);
        plan.pulse_us = std::min(
            coalesced_limit,
            static_cast<int>(base.pulse_us * pulse_scale));
    }
    return plan;
}

// When a far target is only moderately off-centre, keep both wheels moving
// forward and slow the inside wheel. Large errors still use the existing
// in-place turn, and approach >= 40% returns to the old conservative path.
inline MotionPulsePlan plan_far_ball_arc(
    int track_offset,
    float steer_kp,
    int steer_min,
    int steer_max,
    int close_align_speed,
    const MotionPulsePlan& forward)
{
    int steer = static_cast<int>(std::abs(track_offset) * steer_kp + 0.5f);
    steer = std::max(steer_min, std::min(steer_max, steer));
    const int inner_speed = std::max(close_align_speed,
                                     forward.left_speed - steer);
    if (track_offset < 0) {
        return MotionPulsePlan{inner_speed, forward.right_speed,
                               forward.pulse_us};
    }
    return MotionPulsePlan{forward.left_speed, inner_speed,
                           forward.pulse_us};
}

// BUCKET_TARGET_SIZE - tolerance is the first acceptable delivery distance.
// Approach faster when the detected bucket is clearly smaller/farther away,
// then continuously return to the old near speed and pulse at the boundary.
inline MotionPulsePlan plan_bucket_approach(
    int bucket_size,
    int target_size,
    int tolerance,
    int far_speed,
    int far_pulse_us,
    int near_speed,
    int near_pulse_us)
{
    const int delivery_boundary = std::max(1, target_size - tolerance);
    const int transition_span = std::max(1, delivery_boundary / 2);
    const float far_blend = control_clamp01(
        static_cast<float>(delivery_boundary - bucket_size) / transition_span);
    const int speed = near_speed + static_cast<int>(
        (std::max(near_speed, far_speed) - near_speed) * far_blend);
    const int pulse_us = near_pulse_us + static_cast<int>(
        (std::max(near_pulse_us, far_pulse_us) - near_pulse_us) * far_blend);
    return MotionPulsePlan{speed, speed, pulse_us};
}

// Search begins with the configured, already-tested step.  Repeated misses
// expand the angular step by 20% and then 40%, rather than increasing wheel
// speed.  This avoids adding wheel slip while reducing the number of slow NPU
// cycles needed for a full sweep.
inline int plan_progressive_search_pulse(int base_pulse_us, int search_step)
{
    const int expansion_step = std::max(0, std::min(2, search_step - 1));
    return base_pulse_us + base_pulse_us * expansion_step / 5;
}

#endif // CONTROL_PULSE_POLICY_HPP
