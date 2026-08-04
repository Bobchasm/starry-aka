#ifndef PERF_LIVE_DRIVE_TRACE_HPP
#define PERF_LIVE_DRIVE_TRACE_HPP

#include <stdint.h>
#include <stdio.h>

#include "motor/motor.hpp"

struct LiveDriveObservation {
    int frame_id = 0;
    int64_t frame_start_us = -1;
    const char* state_before = "unknown";
    const char* state_after = "unknown";
    int ball_cx = -1;
    int ball_bottom_y = -1;
    float area_ratio = 0.0f;
    float confidence = 0.0f;
};

// Executes live-drive actions with deadline compensation and an optional
// action-window scheduler priority. TENNIS_TRACE_CSV only controls diagnostic
// recording; the motor timing and scheduler behavior remain active without it.
class LiveDriveTrace {
public:
    explicit LiveDriveTrace(int motor_sched_priority = -1);
    ~LiveDriveTrace();

    bool enabled() const { return file_ != nullptr; }
    bool stop_requested() const { return stop_requested_; }
    int64_t frame_start_us() const;

    void run_pulse(Motor& motor,
                   const LiveDriveObservation& observation,
                   const char* action,
                   int left_command,
                   int right_command,
                   int requested_pulse_us);

    void run_stop(Motor& motor,
                  const LiveDriveObservation& observation,
                  const char* action);

private:
    bool enter_motor_scheduler();
    void leave_motor_scheduler();

    void write_row(const LiveDriveObservation& observation,
                   const char* action,
                   int left_command,
                   int right_command,
                   int requested_pulse_us,
                   int64_t drive_call_us,
                   int64_t actual_sleep_us,
                   int64_t stop_call_us,
                   int64_t action_start_us,
                   int64_t action_end_us,
                   const MotorIoTrace& io);
    void close_file();

    FILE* file_ = nullptr;
    long long action_id_ = 0;
    long long max_actions_ = -1;
    int rows_since_flush_ = 0;
    bool stop_after_max_ = false;
    bool stop_requested_ = false;
    int motor_sched_priority_ = -1;
};

#endif // PERF_LIVE_DRIVE_TRACE_HPP
