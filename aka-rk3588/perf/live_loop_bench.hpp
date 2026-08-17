#ifndef PERF_LIVE_LOOP_BENCH_HPP
#define PERF_LIVE_LOOP_BENCH_HPP

#include "detect/options.hpp"

struct LiveLoopControlConfig {
    int frame_width = 640;
    int frame_height = 480;

    int camera_to_gripper_offset_px = 0;
    float grab_area = 0.50f;
    int grab_bottom_y = 445;
    float track_conf_thresh = 0.80f;
    float action_conf_thresh = 0.70f;
    float track_min_area = 0.01f;
    int track_center_margin = 70;
    int track_soft_margin = 180;
    int grab_center_margin = 80;

    int chase_speed = 44;
    int forward_pulse_us = 95 * 1000;
    int far_forward_pulse_us = 150 * 1000;
    float track_steer_kp = 0.16f;
    int track_steer_min = 7;
    int track_steer_max = 24;
    int turn_speed = 28;
    int turn_pulse_min_us = 35 * 1000;
    int turn_pulse_max_us = 85 * 1000;
    float k_turn_pulse = 260.0f;
    int search_speed = 28;
    int search_pulse_us = 130 * 1000;
    int close_align_speed = 14;
    int close_align_pulse_us = 38 * 1000;

    int grab_confirm_threshold = 2;
    int startup_warmup_frames = 5;
    int lost_hold_frames = 8;
    int no_ball_sleep_us = 40 * 1000;
    int post_grab_pause_us = 350 * 1000;
    int grab_left_turn_count = 0;
    int grab_left_turn_speed = 40;
    int grab_left_turn_us = 40 * 1000;
};

int cmd_bench_live(const char* prog,
                   const char* model_path,
                   const char* motor_dev,
                   int uvc_index,
                   const char* arm_dev,
                   const LiveLoopControlConfig& control,
                   int option_argc,
                   char** option_argv);

#endif // PERF_LIVE_LOOP_BENCH_HPP
