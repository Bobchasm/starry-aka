#ifndef PERF_LIVE_PERF_CONFIG_HPP
#define PERF_LIVE_PERF_CONFIG_HPP

#include "detect/options.hpp"

struct LivePerfConfig {
    const char* mode = "baseline";
    int motor_sched_priority = -1;
    int perception_sched_priority = -1;
    detect_npu_core_mode_t npu_core_mode = DETECT_NPU_CORES_AUTO;
};

bool load_live_perf_config(LivePerfConfig* config);

#endif // PERF_LIVE_PERF_CONFIG_HPP
