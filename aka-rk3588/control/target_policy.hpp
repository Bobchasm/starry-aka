#ifndef CONTROL_TARGET_POLICY_HPP
#define CONTROL_TARGET_POLICY_HPP

#include <algorithm>
#include <cmath>

// Select only from candidates that are already allowed to drive the chassis.
// This prevents a large low-confidence false box from hiding a smaller valid
// tennis ball merely because target size was compared before confidence.
template <typename ScoreAt, typename AreaAt>
inline int select_largest_valid_target(int count,
                                       float min_score,
                                       float min_area_ratio,
                                       ScoreAt score_at,
                                       AreaAt area_ratio_at)
{
    int best = -1;
    float best_area = -1.0f;
    for (int i = 0; i < count; ++i) {
        const float score = score_at(i);
        const float area = area_ratio_at(i);
        if (!(score >= min_score) || !(area >= min_area_ratio)) continue;
        if (best < 0 || area > best_area) {
            best = i;
            best_area = area;
        }
    }
    return best;
}

struct TargetContinuityState {
    int stable_count = 0;
    int last_cx = -1;
    float last_area_ratio = 0.0f;
};

// Confirm that consecutive decisions refer to a spatially plausible target
// before allowing pulse coalescing.  Bounds are intentionally broad enough for
// a ball to grow while the robot approaches, but reject abrupt target jumps.
inline int update_target_continuity(TargetContinuityState& state,
                                    int cx,
                                    float area_ratio,
                                    int center_margin)
{
    const bool had_target = state.last_cx >= 0 && state.last_area_ratio > 0.0f;
    const bool center_consistent =
        had_target && std::abs(cx - state.last_cx) <= std::max(1, center_margin * 2);
    const bool area_consistent =
        had_target && area_ratio >= state.last_area_ratio * 0.50f &&
        area_ratio <= state.last_area_ratio * 2.00f;

    state.stable_count = center_consistent && area_consistent
                             ? std::min(3, state.stable_count + 1)
                             : 1;
    state.last_cx = cx;
    state.last_area_ratio = area_ratio;
    return state.stable_count;
}

inline void reset_target_continuity(TargetContinuityState& state)
{
    state = TargetContinuityState{};
}

#endif // CONTROL_TARGET_POLICY_HPP
