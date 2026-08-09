#include "perf/live_perf_config.hpp"

#include <errno.h>
#include <limits.h>
#include <stdlib.h>
#include <string.h>

#include "logger.hpp"
#include "perf/hardware_bench.hpp"

static bool parse_live_priority(const char* name, const char* value, int* priority)
{
    char* end = nullptr;
    errno = 0;
    long parsed = strtol(value, &end, 10);
    if (errno != 0 || end == value || *end != '\0' || parsed < 0 || parsed > 99) {
        LOGE("Invalid %s=%s (expected 0..99)", name, value);
        return false;
    }
    *priority = static_cast<int>(parsed);
    return true;
}

static bool verify_live_scheduler(const char* label, int priority)
{
    if (priority < 0) return true;

    int elevated_policy = 0;
    int elevated_priority = 0;
    if (!configure_current_scheduler(priority,
                                     &elevated_policy,
                                     &elevated_priority)) {
        return false;
    }

    int idle_policy = 0;
    int idle_priority = 0;
    if (!configure_current_scheduler(0, &idle_policy, &idle_priority)) {
        return false;
    }

    if (strcmp(label, "MOTOR") == 0) {
        printf("LIVE_MOTOR_SCHED requested_priority=%d action_policy=%d action_priority=%d "
               "idle_policy=%d idle_priority=%d scope=action-window verified=1\n",
               priority, elevated_policy, elevated_priority,
               idle_policy, idle_priority);
    } else {
        printf("LIVE_PERCEPTION_SCHED requested_priority=%d perception_policy=%d "
               "perception_priority=%d idle_policy=%d idle_priority=%d "
               "scope=capture-decode-inference-window verified=1\n",
               priority, elevated_policy, elevated_priority,
               idle_policy, idle_priority);
    }
    return true;
}

bool load_live_perf_config(LivePerfConfig* config)
{
    const char* mode = getenv("TENNIS_PERF_MODE");
    if (mode && *mode) {
        if (strcmp(mode, "aggressive") == 0) {
            config->mode = "aggressive";
            config->motor_sched_priority = 50;
            config->perception_sched_priority = 30;
            config->npu_core_mode = DETECT_NPU_CORES_0;
        } else if (strcmp(mode, "npu0") == 0) {
            config->mode = "npu0";
            config->npu_core_mode = DETECT_NPU_CORES_0;
        } else if (strcmp(mode, "rr") == 0 || strcmp(mode, "sched") == 0) {
            config->mode = "rr";
            config->motor_sched_priority = 50;
            config->perception_sched_priority = 30;
        } else if (strcmp(mode, "baseline") == 0 || strcmp(mode, "off") == 0) {
            config->mode = "baseline";
        } else {
            LOGE("Invalid TENNIS_PERF_MODE=%s (expected baseline|npu0|rr|aggressive)", mode);
            return false;
        }
    }

    const char* motor = getenv("TENNIS_SCHED_PRIORITY");
    if (motor && *motor &&
        !parse_live_priority("TENNIS_SCHED_PRIORITY", motor,
                             &config->motor_sched_priority)) return false;

    const char* perception = getenv("TENNIS_PERCEPTION_PRIORITY");
    if (perception && *perception &&
        !parse_live_priority("TENNIS_PERCEPTION_PRIORITY", perception,
                             &config->perception_sched_priority)) return false;

    const char* cores = getenv("TENNIS_NPU_CORES");
    if (cores && *cores &&
        !detect_parse_npu_core_mode(cores, &config->npu_core_mode)) {
        LOGE("Invalid TENNIS_NPU_CORES=%s (expected auto|0|1|2|0_1|0_1_2|all)",
             cores);
        return false;
    }

    if (config->motor_sched_priority > 0 &&
        config->perception_sched_priority >= config->motor_sched_priority) {
        LOGE("Perception priority %d must be lower than motor priority %d",
             config->perception_sched_priority,
             config->motor_sched_priority);
        return false;
    }

    if (!verify_live_scheduler("MOTOR", config->motor_sched_priority)) return false;
    if (!verify_live_scheduler("PERCEPTION", config->perception_sched_priority)) return false;

    printf("LIVE_PERF_CONFIG mode=%s npu_cores=%s perception_priority=%d "
           "motor_priority=%d verified=1\n",
           config->mode,
           detect_npu_core_mode_name(config->npu_core_mode),
           config->perception_sched_priority,
           config->motor_sched_priority);
    return true;
}
