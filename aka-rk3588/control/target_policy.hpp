#ifndef CONTROL_TARGET_POLICY_HPP
#define CONTROL_TARGET_POLICY_HPP

#include <algorithm>
#include <cmath>

struct TargetContinuityState {
    int stable_count = 0;
    int last_cx = -1;
    float last_area_ratio = 0.0f;
};

inline int update_target_continuity(TargetContinuityState& state,
                                    int cx,
                                    float area_ratio,
                                    int center_margin)
{
    const bool had_target = state.last_cx >= 0 && state.last_area_ratio > 0.0f;
    const bool center_consistent =
        had_target && std::abs(cx - state.last_cx) <=
                          std::max(1, center_margin * 2);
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

enum class CloseTargetRecoveryAction {
    Hold,
    Backoff,
    Exhausted,
};

inline CloseTargetRecoveryAction plan_close_target_recovery(
    int miss_count,
    int max_misses,
    int hold_frames,
    bool ambiguous)
{
    if (miss_count > max_misses) {
        return CloseTargetRecoveryAction::Exhausted;
    }
    if (ambiguous) return CloseTargetRecoveryAction::Hold;

    const int cycle = std::max(1, hold_frames) + 1;
    return miss_count > 0 && miss_count % cycle == 0
               ? CloseTargetRecoveryAction::Backoff
               : CloseTargetRecoveryAction::Hold;
}

#endif // CONTROL_TARGET_POLICY_HPP
