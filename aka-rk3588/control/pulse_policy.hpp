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

#endif // CONTROL_PULSE_POLICY_HPP
