#include "perf/live_loop_bench.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <unistd.h>

#include "arm/arm_controller.hpp"
#include "arm/zp10s_arm_driver.hpp"
#include "capture/image_decode.hpp"
#include "capture/uvc_capture.hpp"
#include "control/pulse_policy.hpp"
#include "control/target_policy.hpp"
#include "detect/detect.hpp"
#include "logger.hpp"
#include "motor/motor.hpp"
#include "perf/hardware_bench.hpp"
#include "perf/live_perf_config.hpp"
#include "perf/timing.hpp"

namespace {

enum class LiveBenchMode {
    Observe,
    Drive,
};

enum class ActionKind {
    HoldWarmup,
    HoldReacquire,
    SearchSweep,
    IgnoreLowConf,
    IgnoreTiny,
    PreGrabConfirm,
    PreGrabLowConfHold,
    CloseAlignLeft,
    CloseAlignRight,
    NearForward,
    NearAlignLeft,
    NearAlignRight,
    Forward,
    FarArcLeft,
    FarArcRight,
    AimLeft,
    AimRight,
    TurnLeft,
    TurnRight,
    Grab,
};

enum {
    LOOP_STATUS_SEARCH = 0,
    LOOP_STATUS_TRACK,
    LOOP_STATUS_PRE_GRAB,
    LOOP_STATUS_GRAB,
    LOOP_STATUS_RECOVER,
};

struct LiveBenchOptions {
    int warmup = 5;
    int repeat = 100;
    int timeout_ms = 500;
    bool require_ball = false;
    LiveBenchMode mode = LiveBenchMode::Observe;
    std::string csv_path;
    bool infer_log = false;
    detect_output_mode_t output_mode = DETECT_OUTPUT_FP32;
    detect_npu_core_mode_t core_mode = DETECT_NPU_CORES_AUTO;
};

struct LoopRobotState {
    int status = LOOP_STATUS_SEARCH;
    float area_ratio = 0.0f;
    int ball_cx = 0;
    int grab_confirm_count = 0;
    int no_ball_count = 0;
    int search_step_count = 0;
    TargetContinuityState target_continuity;
};

struct LiveBenchSample {
    int iteration = 0;
    bool success = false;
    bool has_ball = false;
    int frame_bytes = 0;
    int detection_count = 0;
    float max_confidence = 0.0f;
    float area_ratio = 0.0f;
    int ball_cx = -1;
    int ball_bottom_y = -1;
    int state_before = LOOP_STATUS_SEARCH;
    int state_after = LOOP_STATUS_SEARCH;
    ActionKind action = ActionKind::HoldReacquire;
    int64_t capture_wait_us = 0;
    int64_t decode_preprocess_us = 0;
    perf::DetectStageTiming detect{};
    int64_t decision_us = 0;
    int64_t actuation_us = 0;
    int64_t total_us = 0;
};

const char* live_mode_name(LiveBenchMode mode)
{
    return mode == LiveBenchMode::Drive ? "drive" : "observe";
}

const char* loop_status_name(int status)
{
    switch (status) {
    case LOOP_STATUS_SEARCH: return "search";
    case LOOP_STATUS_TRACK: return "track";
    case LOOP_STATUS_PRE_GRAB: return "pre_grab";
    case LOOP_STATUS_GRAB: return "grab";
    case LOOP_STATUS_RECOVER: return "recover";
    default: return "unknown";
    }
}

const char* action_name(ActionKind action)
{
    switch (action) {
    case ActionKind::HoldWarmup: return "hold_warmup";
    case ActionKind::HoldReacquire: return "hold_reacquire";
    case ActionKind::SearchSweep: return "search_sweep";
    case ActionKind::IgnoreLowConf: return "ignore_low_conf";
    case ActionKind::IgnoreTiny: return "ignore_tiny";
    case ActionKind::PreGrabConfirm: return "pre_grab_confirm";
    case ActionKind::PreGrabLowConfHold: return "pre_grab_low_conf_hold";
    case ActionKind::CloseAlignLeft: return "close_align_left";
    case ActionKind::CloseAlignRight: return "close_align_right";
    case ActionKind::NearForward: return "near_forward";
    case ActionKind::NearAlignLeft: return "near_align_left";
    case ActionKind::NearAlignRight: return "near_align_right";
    case ActionKind::Forward: return "forward";
    case ActionKind::FarArcLeft: return "far_arc_left";
    case ActionKind::FarArcRight: return "far_arc_right";
    case ActionKind::AimLeft: return "aim_left";
    case ActionKind::AimRight: return "aim_right";
    case ActionKind::TurnLeft: return "turn_left";
    case ActionKind::TurnRight: return "turn_right";
    case ActionKind::Grab: return "grab";
    }
    return "unknown";
}

bool action_moves_chassis(ActionKind action)
{
    switch (action) {
    case ActionKind::SearchSweep:
    case ActionKind::CloseAlignLeft:
    case ActionKind::CloseAlignRight:
    case ActionKind::NearForward:
    case ActionKind::NearAlignLeft:
    case ActionKind::NearAlignRight:
    case ActionKind::Forward:
    case ActionKind::FarArcLeft:
    case ActionKind::FarArcRight:
    case ActionKind::AimLeft:
    case ActionKind::AimRight:
    case ActionKind::TurnLeft:
    case ActionKind::TurnRight:
        return true;
    default:
        return false;
    }
}

bool parse_nonnegative_int(const char* text, int* value)
{
    if (!text || !*text) return false;
    char* end = nullptr;
    long parsed = strtol(text, &end, 10);
    if (*end != '\0' || parsed < 0 || parsed > 100000000L) return false;
    *value = (int)parsed;
    return true;
}

bool parse_on_off(const char* text, bool* value)
{
    if (strcmp(text, "on") == 0) {
        *value = true;
        return true;
    }
    if (strcmp(text, "off") == 0) {
        *value = false;
        return true;
    }
    return false;
}

bool parse_options(int argc, char** argv, LiveBenchOptions* options)
{
    for (int i = 0; i < argc; i++) {
        const char* arg = argv[i];
        if (strcmp(arg, "--warmup") == 0 || strcmp(arg, "--repeat") == 0 ||
            strcmp(arg, "--timeout-ms") == 0) {
            if (++i >= argc) {
                LOGE("%s requires an integer value", arg);
                return false;
            }
            int value = 0;
            if (!parse_nonnegative_int(argv[i], &value)) {
                LOGE("Invalid value for %s: %s", arg, argv[i]);
                return false;
            }
            if (strcmp(arg, "--repeat") == 0 && value == 0) {
                LOGE("--repeat must be greater than zero");
                return false;
            }
            if (strcmp(arg, "--timeout-ms") == 0 && value == 0) {
                LOGE("--timeout-ms must be greater than zero");
                return false;
            }
            if (strcmp(arg, "--warmup") == 0) options->warmup = value;
            else if (strcmp(arg, "--repeat") == 0) options->repeat = value;
            else options->timeout_ms = value;
        } else if (strcmp(arg, "--csv") == 0) {
            if (++i >= argc || argv[i][0] == '\0') {
                LOGE("--csv requires a file path");
                return false;
            }
            options->csv_path = argv[i];
        } else if (strcmp(arg, "--mode") == 0) {
            if (++i >= argc) {
                LOGE("--mode requires observe or drive");
                return false;
            }
            if (strcmp(argv[i], "observe") == 0) options->mode = LiveBenchMode::Observe;
            else if (strcmp(argv[i], "drive") == 0) options->mode = LiveBenchMode::Drive;
            else {
                LOGE("Invalid --mode value: %s", argv[i]);
                return false;
            }
        } else if (strcmp(arg, "--require-ball") == 0) {
            if (++i >= argc || !parse_on_off(argv[i], &options->require_ball)) {
                LOGE("--require-ball requires on or off");
                return false;
            }
        } else if (strcmp(arg, "--infer-log") == 0) {
            if (++i >= argc || !parse_on_off(argv[i], &options->infer_log)) {
                LOGE("--infer-log requires on or off");
                return false;
            }
        } else if (strcmp(arg, "--output-mode") == 0) {
            if (++i >= argc || !detect_parse_output_mode(argv[i], &options->output_mode)) {
                LOGE("Invalid --output-mode value");
                return false;
            }
        } else if (strcmp(arg, "--npu-cores") == 0) {
            if (++i >= argc || !detect_parse_npu_core_mode(argv[i], &options->core_mode)) {
                LOGE("Invalid --npu-cores value");
                return false;
            }
        } else {
            LOGE("Unknown bench-live option: %s", arg);
            return false;
        }
    }
    return true;
}

float max_detection_confidence(const std::vector<detection>& dets)
{
    float max_conf = 0.0f;
    for (const detection& det : dets) {
        max_conf = std::max(max_conf, det.score);
    }
    return max_conf;
}

int best_detection_index(const std::vector<detection>& dets)
{
    if (dets.empty()) return -1;
    int best = 0;
    for (int i = 1; i < (int)dets.size(); i++) {
        if (dets[i].bbox.w * dets[i].bbox.h > dets[best].bbox.w * dets[best].bbox.h) {
            best = i;
        }
    }
    return best;
}

void do_standby(Motor* motor)
{
    if (motor) motor->standby();
}

void do_drive(Motor* motor, int left, int right)
{
    if (motor) motor->drive(left, right);
}

void do_forward(Motor* motor, int speed)
{
    if (motor) motor->forward(speed);
}

void maybe_sleep_us(int sleep_us, bool sleep_enabled)
{
    if (sleep_enabled && sleep_us > 0) usleep((useconds_t)sleep_us);
}

int64_t no_target_step(LoopRobotState& robot,
                       Motor* motor,
                       const LiveLoopControlConfig& cfg,
                       ActionKind* action,
                       bool sleep_enabled)
{
    const bool had_target_lock =
        robot.status == LOOP_STATUS_TRACK ||
        robot.status == LOOP_STATUS_PRE_GRAB;
    robot.status = LOOP_STATUS_SEARCH;
    robot.grab_confirm_count = 0;
    reset_target_continuity(robot.target_continuity);
    robot.no_ball_count++;

    int64_t t0 = perf::monotonic_us();
    if (had_target_lock && cfg.lost_hold_frames > 0 &&
        robot.search_step_count == 0) {
        *action = ActionKind::HoldReacquire;
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    *action = ActionKind::SearchSweep;
    const int search_frame = ++robot.search_step_count;
    const int search_pulse_us =
        plan_progressive_search_pulse(cfg.search_pulse_us, search_frame);
    do_drive(motor, -cfg.search_speed, cfg.search_speed);
    maybe_sleep_us(search_pulse_us, sleep_enabled);
    do_standby(motor);
    return perf::monotonic_us() - t0;
}

int64_t execute_grab_sequence(Motor* motor,
                              ArmController* arm,
                              const LiveLoopControlConfig& cfg,
                              bool sleep_enabled)
{
    int64_t t0 = perf::monotonic_us();
    do_standby(motor);
    for (int i = 0; i < cfg.grab_left_turn_count; i++) {
        do_drive(motor, -cfg.grab_left_turn_speed, cfg.grab_left_turn_speed);
        maybe_sleep_us(cfg.grab_left_turn_us, sleep_enabled);
        do_standby(motor);
        maybe_sleep_us(100 * 1000, sleep_enabled);
    }
    if (arm && arm->is_connected()) {
        (void)arm->pick();
        (void)arm->move_origin();
    }
    do_standby(motor);
    maybe_sleep_us(cfg.post_grab_pause_us, sleep_enabled);
    return perf::monotonic_us() - t0;
}

int64_t run_control_step(LoopRobotState& robot,
                         const std::vector<detection>& dets,
                         const LiveLoopControlConfig& cfg,
                         int frame_idx,
                         Motor* motor,
                         ArmController* arm,
                         ActionKind* action,
                         float* best_confidence,
                         float* area_ratio_out,
                         int* ball_cx_out,
                         int* ball_bottom_y_out,
                         bool sleep_enabled)
{
    *best_confidence = max_detection_confidence(dets);
    *area_ratio_out = 0.0f;
    *ball_cx_out = -1;
    *ball_bottom_y_out = -1;

    if (frame_idx <= cfg.startup_warmup_frames) {
        *action = ActionKind::HoldWarmup;
        int64_t t0 = perf::monotonic_us();
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    if (dets.empty()) {
        return no_target_step(robot, motor, cfg, action, sleep_enabled);
    }

    const float img_area = (float)cfg.frame_width * (float)cfg.frame_height;
    auto candidate_area_ratio = [&](int i) {
        return (dets[i].bbox.w * dets[i].bbox.h) / img_area;
    };
    const int best = select_largest_valid_target(
        static_cast<int>(dets.size()),
        cfg.track_conf_thresh, cfg.track_min_area,
        [&](int i) { return dets[i].score; }, candidate_area_ratio);
    if (best < 0) {
        int largest_observed = best_detection_index(dets);
        *action = dets[largest_observed].score < cfg.track_conf_thresh
                      ? ActionKind::IgnoreLowConf
                      : ActionKind::IgnoreTiny;
        return no_target_step(robot, motor, cfg, action, sleep_enabled);
    }

    const box& b = dets[best].bbox;
    const float area_ratio = candidate_area_ratio(best);
    const int ball_cx = (int)b.x;
    const int ball_bottom_y = (int)(b.y + b.h * 0.5f);

    *area_ratio_out = area_ratio;
    *ball_cx_out = ball_cx;
    *ball_bottom_y_out = ball_bottom_y;

    robot.area_ratio = area_ratio;
    robot.ball_cx = ball_cx;

    const int track_aim_center = cfg.frame_width / 2;
    const int grab_aim_center = cfg.frame_width / 2 + cfg.camera_to_gripper_offset_px;
    const int track_offset = ball_cx - track_aim_center;
    const int grab_offset = ball_cx - grab_aim_center;
    const int abs_track_offset = std::abs(track_offset);
    const bool centered = abs_track_offset <= cfg.track_center_margin;
    const bool bottom_ready = ball_bottom_y >= cfg.grab_bottom_y;
    const bool action_confident = dets[best].score >= cfg.action_conf_thresh;
    const bool grab_centered = std::abs(grab_offset) <= cfg.grab_center_margin;
    const bool area_ready = area_ratio >= cfg.grab_area;
    const bool distance_ready = area_ready && bottom_ready;
    const bool near_zone = bottom_ready || area_ratio >= cfg.grab_area * 0.88f;
    const bool grab_ready = distance_ready && grab_centered && action_confident;

    robot.no_ball_count = 0;
    robot.search_step_count = 0;
    const int stable_detection_count = update_target_continuity(
        robot.target_continuity, ball_cx, area_ratio,
        cfg.track_center_margin);

    int64_t t0 = perf::monotonic_us();

    if (grab_ready) {
        robot.status = LOOP_STATUS_PRE_GRAB;
        robot.grab_confirm_count++;
        *action = ActionKind::PreGrabConfirm;
        do_standby(motor);
        if (robot.grab_confirm_count >= cfg.grab_confirm_threshold) {
            robot.status = LOOP_STATUS_GRAB;
            *action = ActionKind::Grab;
            int64_t act_us = execute_grab_sequence(motor, arm, cfg, sleep_enabled);
            robot.status = LOOP_STATUS_RECOVER;
            robot.grab_confirm_count = 0;
            robot.no_ball_count = cfg.lost_hold_frames;
            robot.search_step_count = 0;
            reset_target_continuity(robot.target_continuity);
            return act_us;
        }
        return perf::monotonic_us() - t0;
    }

    robot.grab_confirm_count = 0;

    if (distance_ready && !action_confident) {
        robot.status = LOOP_STATUS_PRE_GRAB;
        *action = ActionKind::PreGrabLowConfHold;
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    if (distance_ready && !grab_centered) {
        robot.status = LOOP_STATUS_PRE_GRAB;
        if (grab_offset < 0) {
            *action = ActionKind::CloseAlignLeft;
            do_drive(motor, -cfg.close_align_speed, cfg.close_align_speed);
        } else {
            *action = ActionKind::CloseAlignRight;
            do_drive(motor, cfg.close_align_speed, -cfg.close_align_speed);
        }
        maybe_sleep_us(cfg.close_align_pulse_us, sleep_enabled);
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    robot.status = LOOP_STATUS_TRACK;

    const int turn_pulse_us = std::max(cfg.turn_pulse_min_us,
                                       std::min(cfg.turn_pulse_max_us,
                                                (int)(cfg.k_turn_pulse * area_ratio * 1000.0f)));
    const float approach = ball_approach_ratio(area_ratio, cfg.grab_area);
    const MotionPulsePlan base_forward_plan = plan_centered_ball_approach(
        approach, cfg.chase_speed, cfg.forward_pulse_us,
        cfg.far_forward_pulse_us, cfg.close_align_speed,
        cfg.close_align_pulse_us);
    const MotionPulsePlan forward_plan =
        plan_stable_centered_ball_approach(
            approach, stable_detection_count,
            cfg.chase_speed, cfg.forward_pulse_us,
            cfg.far_forward_pulse_us, cfg.close_align_speed,
            base_forward_plan);

    if (near_zone) {
        if (grab_centered) {
            const int near_forward_speed = std::min(cfg.chase_speed, cfg.close_align_speed + 8);
            const int near_forward_pulse_us =
                std::min(cfg.forward_pulse_us, cfg.close_align_pulse_us + 18 * 1000);
            *action = ActionKind::NearForward;
            do_forward(motor, near_forward_speed);
            maybe_sleep_us(near_forward_pulse_us, sleep_enabled);
        } else if (grab_offset < 0) {
            *action = ActionKind::NearAlignLeft;
            do_drive(motor, -cfg.close_align_speed, cfg.close_align_speed);
            maybe_sleep_us(cfg.close_align_pulse_us, sleep_enabled);
        } else {
            *action = ActionKind::NearAlignRight;
            do_drive(motor, cfg.close_align_speed, -cfg.close_align_speed);
            maybe_sleep_us(cfg.close_align_pulse_us, sleep_enabled);
        }
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    if (centered) {
        *action = ActionKind::Forward;
        do_drive(motor, forward_plan.left_speed, forward_plan.right_speed);
        maybe_sleep_us(forward_plan.pulse_us, sleep_enabled);
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    if (abs_track_offset <= cfg.track_soft_margin) {
        if (approach < 0.40f) {
            const MotionPulsePlan arc = plan_far_ball_arc(
                track_offset, cfg.track_steer_kp,
                cfg.track_steer_min, cfg.track_steer_max,
                cfg.close_align_speed, base_forward_plan);
            *action = track_offset < 0
                          ? ActionKind::FarArcLeft
                          : ActionKind::FarArcRight;
            do_drive(motor, arc.left_speed, arc.right_speed);
            maybe_sleep_us(arc.pulse_us, sleep_enabled);
            do_standby(motor);
            return perf::monotonic_us() - t0;
        }
        int aim_turn_speed = (int)(cfg.turn_speed * (0.75f + 0.25f * (1.0f - approach)));
        int aim_turn_pulse_us = (int)(cfg.turn_pulse_min_us +
                                      (cfg.turn_pulse_max_us - cfg.turn_pulse_min_us) * (1.0f - approach));
        aim_turn_speed = std::max(cfg.close_align_speed, std::min(cfg.turn_speed, aim_turn_speed));
        aim_turn_pulse_us = std::max(cfg.turn_pulse_min_us,
                                     std::min(cfg.turn_pulse_max_us, aim_turn_pulse_us));
        if (track_offset < 0) {
            *action = ActionKind::AimLeft;
            do_drive(motor, -aim_turn_speed, aim_turn_speed);
        } else {
            *action = ActionKind::AimRight;
            do_drive(motor, aim_turn_speed, -aim_turn_speed);
        }
        maybe_sleep_us(aim_turn_pulse_us, sleep_enabled);
        do_standby(motor);
        return perf::monotonic_us() - t0;
    }

    if (track_offset < 0) {
        *action = ActionKind::TurnLeft;
        do_drive(motor, -cfg.turn_speed, cfg.turn_speed);
    } else {
        *action = ActionKind::TurnRight;
        do_drive(motor, cfg.turn_speed, -cfg.turn_speed);
    }
    maybe_sleep_us(turn_pulse_us, sleep_enabled);
    do_standby(motor);
    return perf::monotonic_us() - t0;
}

bool write_live_csv(const char* path, const std::vector<LiveBenchSample>& samples)
{
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "iteration,success,has_ball,frame_bytes,detection_count,max_confidence,"
               "area_ratio,ball_cx,ball_bottom_y,state_before,state_after,action,"
               "capture_wait_us,decode_preprocess_us,inputs_set_us,rknn_run_us,"
               "outputs_get_us,postprocess_us,decision_us,actuation_us,total_us\n");
    for (const auto& s : samples) {
        fprintf(f, "%d,%d,%d,%d,%d,%.6f,%.6f,%d,%d,%s,%s,%s,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld\n",
                s.iteration, s.success ? 1 : 0, s.has_ball ? 1 : 0, s.frame_bytes,
                s.detection_count, s.max_confidence, s.area_ratio, s.ball_cx, s.ball_bottom_y,
                loop_status_name(s.state_before), loop_status_name(s.state_after), action_name(s.action),
                (long long)s.capture_wait_us, (long long)s.decode_preprocess_us,
                (long long)s.detect.inputs_set_us, (long long)s.detect.run_us,
                (long long)s.detect.outputs_get_us, (long long)s.detect.postprocess_us,
                (long long)s.decision_us, (long long)s.actuation_us, (long long)s.total_us);
    }
    return fclose(f) == 0;
}

template <typename Getter>
std::vector<int64_t> successful_live_values(const std::vector<LiveBenchSample>& samples,
                                            Getter getter)
{
    std::vector<int64_t> values;
    values.reserve(samples.size());
    for (const auto& s : samples) {
        if (s.success) values.push_back(getter(s));
    }
    return values;
}

void print_live_summary(const std::vector<LiveBenchSample>& samples)
{
    int success = 0;
    int with_ball = 0;
    for (const auto& s : samples) {
        if (s.success) success++;
        if (s.has_ball) with_ball++;
    }

    printf("BENCH_LIVE_SUMMARY total=%zu success=%d failed=%zu has_ball=%d no_ball=%zu\n",
           samples.size(), success, samples.size() - success,
           with_ball, samples.size() - with_ball);

    perf::print_latency_stats(
        "capture_wait",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.capture_wait_us; }));
    perf::print_latency_stats(
        "decode_preprocess",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.decode_preprocess_us; }));
    perf::print_latency_stats(
        "rknn_inputs_set",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.detect.inputs_set_us; }));
    perf::print_latency_stats(
        "rknn_run",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.detect.run_us; }));
    perf::print_latency_stats(
        "rknn_outputs_get",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.detect.outputs_get_us; }));
    perf::print_latency_stats(
        "postprocess",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.detect.postprocess_us; }));
    perf::print_latency_stats(
        "decision",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.decision_us; }));
    perf::print_latency_stats(
        "actuation",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.actuation_us; }));
    perf::print_latency_stats(
        "loop_total",
        successful_live_values(samples, [](const LiveBenchSample& s) { return s.total_us; }));
}

void print_usage(const char* prog)
{
    LOGI("  %s bench-live <model.rknn> <motor_uart|none> <uvc_index> <arm_uart|none> [options]", prog);
    LOGI("      --warmup N             warm-up iterations (default: 5)");
    LOGI("      --repeat N             measured iterations (default: 100)");
    LOGI("      --timeout-ms N         frame wait timeout (default: 500)");
    LOGI("      --mode observe|drive   observe only or perform motor/arm actions");
    LOGI("      --require-ball on|off  require a valid ball target for success");
    LOGI("      --csv PATH             write per-iteration CSV");
    LOGI("      --infer-log on|off     print detect logs (default: off)");
    LOGI("      --output-mode fp32|fp16|auto");
    LOGI("      --npu-cores auto|0|1|2|0_1|0_1_2|all");
}

bool enter_live_priority(const char* label, int priority)
{
    if (priority < 0) return true;
    if (set_current_scheduler_priority(priority)) return true;
    LOGE("[bench-live:%s-sched] failed to enter priority %d", label, priority);
    return false;
}

bool restore_live_priority(const char* label, int priority)
{
    if (priority < 0) return true;
    if (set_current_scheduler_priority(0)) return true;
    LOGE("[bench-live:%s-sched] failed to restore SCHED_OTHER", label);
    return false;
}

} // namespace

int cmd_bench_live(const char* prog,
                   const char* model_path,
                   const char* motor_dev,
                   int uvc_index,
                   const char* arm_dev,
                   const LiveLoopControlConfig& control,
                   int option_argc,
                   char** option_argv)
{
    LivePerfConfig perf_config;
    if (!load_live_perf_config(&perf_config)) {
        return 1;
    }

    LiveBenchOptions options;
    options.core_mode = perf_config.npu_core_mode;
    if (!parse_options(option_argc, option_argv, &options)) {
        print_usage(prog);
        return 1;
    }
    printf("BENCH_LIVE_PERF mode=%s effective_npu_cores=%s perception_priority=%d "
           "motor_priority=%d\n",
           perf_config.mode,
           detect_npu_core_mode_name(options.core_mode),
           perf_config.perception_sched_priority,
           perf_config.motor_sched_priority);

    const bool drive_mode = options.mode == LiveBenchMode::Drive;
    const bool use_motor = drive_mode && motor_dev && strcmp(motor_dev, "none") != 0;
    const bool use_arm = drive_mode && arm_dev && strcmp(arm_dev, "none") != 0;

    Zp10sArmDriver arm_driver(use_arm ? arm_dev : "");
    ArmController arm(&arm_driver);
    std::unique_ptr<Motor> motor_guard;
    Motor* motor_ptr = nullptr;
    if (use_motor) {
        motor_guard.reset(new Motor(MotorDriverType::UART, motor_dev));
        motor_ptr = motor_guard.get();
        motor_ptr->standby();
        if (!motor_ptr->healthy()) {
            LOGE("bench-live: motor failed initial STOP check");
            return 1;
        }
    }
    if (use_arm) {
        (void)arm.connect();
    }

    UvcCapture capture;
    capture.setCallbackSchedPriority(perf_config.perception_sched_priority);
    if (capture.open(uvc_index, control.frame_width, control.frame_height, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        return 1;
    }

    rknn_app_context_t rknn_ctx;
    if (detect_init(model_path, &rknn_ctx, options.core_mode) != 0) {
        LOGE("Failed to load model: %s", model_path);
        capture.close();
        return 1;
    }

    const int model_w = rknn_ctx.model_width;
    const int model_h = rknn_ctx.model_height;
    LOGI("bench-live: mode=%s warmup=%d repeat=%d require_ball=%s timeout_ms=%d",
         live_mode_name(options.mode), options.warmup, options.repeat,
         options.require_ball ? "on" : "off", options.timeout_ms);

    std::vector<uint8_t> mjpeg_buf(1024 * 1024);
    std::vector<uint8_t> rgb_model((size_t)model_w * model_h * 3);
    MjpegDecoder mjpeg_decoder;
    std::vector<detection> dets;
    dets.reserve(32);
    std::vector<LiveBenchSample> samples;
    samples.reserve((size_t)options.repeat);
    LoopRobotState robot{};

    const int total_iters = options.warmup + options.repeat;
    int measured_idx = 0;
    for (int iter = 0; iter < total_iters; iter++) {
        LiveBenchSample sample{};
        sample.iteration = measured_idx + 1;

        const int64_t loop_t0 = perf::monotonic_us();

        const int64_t cap_t0 = perf::monotonic_us();
        int jpeg_len = capture.getFrame(mjpeg_buf.data(), mjpeg_buf.size(), options.timeout_ms);
        const int64_t cap_t1 = perf::monotonic_us();
        sample.capture_wait_us = cap_t1 - cap_t0;

        if (jpeg_len <= 0) {
            LOGE("bench-live: frame timeout/error at iter %d", iter + 1);
            sample.total_us = perf::monotonic_us() - loop_t0;
            if (iter >= options.warmup) {
                samples.push_back(sample);
                measured_idx++;
            }
            continue;
        }
        sample.frame_bytes = jpeg_len;

        int pad_x = 0;
        int pad_y = 0;
        float scale = 1.0f;
        const int64_t dec_t0 = perf::monotonic_us();
        int dec_ret = mjpeg_decoder.decodeLetterbox(
            mjpeg_buf.data(), (size_t)jpeg_len,
            rgb_model.data(), model_w, model_h,
            &pad_x, &pad_y, &scale);
        const int64_t dec_t1 = perf::monotonic_us();
        sample.decode_preprocess_us = dec_t1 - dec_t0;
        if (dec_ret != 0) {
            LOGE("bench-live: decode failed at iter %d", iter + 1);
            sample.total_us = perf::monotonic_us() - loop_t0;
            if (iter >= options.warmup) {
                samples.push_back(sample);
                measured_idx++;
            }
            continue;
        }

        dets.clear();
        int det_count = detect_run(&rknn_ctx, rgb_model.data(), model_w, model_h,
                                   control.frame_width, control.frame_height,
                                   pad_x, pad_y, scale,
                                   0.50f, 0.45f, dets,
                                   &sample.detect, options.infer_log, options.output_mode,
                                   perf_config.perception_sched_priority);
        sample.detection_count = det_count >= 0 ? det_count : 0;

        float best_conf = 0.0f;
        float area_ratio = 0.0f;
        int ball_cx = -1;
        int ball_bottom_y = -1;

        LoopRobotState shadow = robot;
        sample.state_before = shadow.status;
        const int64_t decision_t0 = perf::monotonic_us();
        run_control_step(shadow, dets, control, iter + 1,
                         nullptr, nullptr, &sample.action,
                         &best_conf, &area_ratio, &ball_cx, &ball_bottom_y,
                         false);
        sample.decision_us = perf::monotonic_us() - decision_t0;
        sample.state_after = shadow.status;
        sample.max_confidence = best_conf;
        sample.area_ratio = area_ratio;
        sample.ball_cx = ball_cx;
        sample.ball_bottom_y = ball_bottom_y;
        sample.has_ball = ball_cx >= 0 && area_ratio >= control.track_min_area &&
                          best_conf >= control.track_conf_thresh;

        if (drive_mode) {
            if (!enter_live_priority("motor",
                                     perf_config.motor_sched_priority)) {
                break;
            }
            sample.actuation_us = run_control_step(robot, dets, control, iter + 1,
                                                   motor_ptr, use_arm ? &arm : nullptr,
                                                   &sample.action, &best_conf,
                                                   &area_ratio, &ball_cx, &ball_bottom_y,
                                                   true);
            if (!restore_live_priority("motor",
                                       perf_config.motor_sched_priority)) {
                break;
            }
            if (motor_ptr && !motor_ptr->healthy()) {
                LOGE("bench-live: motor STOP failed; aborting drive benchmark");
                break;
            }
            if ((motor_ptr && action_moves_chassis(sample.action)) ||
                (use_arm && sample.action == ActionKind::Grab)) {
                capture.discardMotionFrames();
            }
            sample.state_after = robot.status;
        } else {
            sample.actuation_us = 0;
            robot = shadow;
        }

        sample.success = det_count >= 0 && (!options.require_ball || sample.has_ball);
        sample.total_us = perf::monotonic_us() - loop_t0;

        if (iter >= options.warmup) {
            samples.push_back(sample);
            measured_idx++;
        }
    }

    if (use_arm) arm.disconnect();
    if (motor_ptr) motor_ptr->standby();
    detect_deinit(&rknn_ctx);
    capture.close();

    print_live_summary(samples);
    if (!options.csv_path.empty()) {
        if (!write_live_csv(options.csv_path.c_str(), samples)) {
            LOGE("Failed to write CSV: %s", options.csv_path.c_str());
            return 1;
        }
        LOGI("CSV written to %s", options.csv_path.c_str());
    }
    return 0;
}
