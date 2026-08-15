#ifndef PERF_LIVE_DRIVE_TRACE_HPP
#define PERF_LIVE_DRIVE_TRACE_HPP

#include <stdint.h>
#include <stdio.h>
#include <atomic>
#include <pthread.h>

#include "motor/motor.hpp"
#include "perf/timing.hpp"

struct LiveDriveObservation {
    int frame_id = 0;
    int64_t frame_start_us = -1;
    const char* state_before = "unknown";
    const char* state_after = "unknown";
    int ball_cx = -1;
    int ball_bottom_y = -1;
    float area_ratio = 0.0f;
    float confidence = 0.0f;
    int frame_bytes = 0;
    uint64_t uvc_sequence = 0;
    uint64_t uvc_overwritten_total = 0;
    int64_t uvc_callback_interval_us = -1;
    int64_t frame_arrival_us = -1;
    int64_t frame_age_at_read_us = -1;
    int64_t control_period_us = -1;
    int64_t capture_wait_us = -1;
    int64_t decode_preprocess_us = -1;
    int64_t perception_sched_enter_us = -1;
    perf::DetectStageTiming detect;
    int64_t perception_sched_leave_us = -1;
    int detect_result = -1;
    int detection_count = 0;
    int64_t decision_start_us = -1;
};

// 执行带截止时间补偿的实时底盘动作，并可只在动作窗口提升调度优先级。
// TENNIS_TRACE_CSV 只控制诊断数据记录；不记录 CSV 时，电机时序补偿和
// 动作窗口调度仍然生效。
class LiveDriveTrace {
public:
    explicit LiveDriveTrace(int motor_sched_priority = -1);
    ~LiveDriveTrace();

    bool enabled() const { return file_ != nullptr; }
    bool stop_requested() const { return stop_requested_.load(); }
    uint64_t motion_generation() const { return motion_generation_.load(); }
    bool continuous_active() const;
    int64_t frame_start_us() const;

    // Attach the only Motor instance used by live control and start the
    // independent lease watchdog. All later motor operations, including the
    // existing pulse/stop paths, are serialized with the watchdog through
    // this object so UART frames and ACKs cannot be interleaved by two threads.
    bool attach_motor(Motor& motor);
    void shutdown();

    // Keep the requested velocity active while perception works on the next
    // frame. The watchdog sends STOP when lease_us elapses without a refresh.
    void run_continuous(Motor& motor,
                        const LiveDriveObservation& observation,
                        const char* action,
                        int left_command,
                        int right_command,
                        int lease_us);

    void run_pulse(Motor& motor,
                   const LiveDriveObservation& observation,
                   const char* action,
                   int left_command,
                   int right_command,
                   int requested_pulse_us);

    // Cancel any live lease, actively lock both wheels for settle_us, then
    // return the controller to standby. Used only at continuous-to-pulse
    // boundaries where a coasting STOP would leave stale lateral velocity.
    void run_brake_settle(Motor& motor,
                          const LiveDriveObservation& observation,
                          const char* action,
                          int settle_us);

    void run_stop(Motor& motor,
                  const LiveDriveObservation& observation,
                  const char* action);

private:
    static void* lease_thread_entry(void* arg);
    void lease_thread_main();
    bool begin_serial_action(Motor& motor, bool* cancelled_continuous);
    void end_serial_action();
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
    std::atomic<bool> stop_requested_{false};
    std::atomic<uint64_t> motion_generation_{0};
    int motor_sched_priority_ = -1;

    Motor* motor_ = nullptr;
    pthread_t lease_thread_{};
    pthread_mutex_t lease_mutex_{};
    pthread_mutex_t serial_mutex_{};
    pthread_cond_t lease_cond_{};
    bool synchronization_ready_ = false;
    bool lease_thread_started_ = false;
    bool lease_shutdown_ = false;
    bool lease_active_ = false;
    int64_t lease_deadline_us_ = -1;
    int lease_left_command_ = 0;
    int lease_right_command_ = 0;
};

#endif // PERF_LIVE_DRIVE_TRACE_HPP
