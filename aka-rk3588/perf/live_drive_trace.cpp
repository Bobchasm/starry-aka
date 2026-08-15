#include "perf/live_drive_trace.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdlib>
#include <cstring>

#include <unistd.h>

#include "logger.hpp"
#include "perf/hardware_bench.hpp"
#include "perf/timing.hpp"

namespace {

bool command_write_error(const UartCommandTiming& timing)
{
    return timing.expected_bytes > 0 &&
           (timing.bytes_written != timing.expected_bytes ||
            timing.write_errno != 0 || timing.short_write);
}

int64_t active_time_us(const UartCommandTiming& set,
                       const UartCommandTiming& stop)
{
    if (set.tx_us < 0 || stop.tx_us < set.tx_us) return -1;
    return stop.tx_us - set.tx_us;
}

// Motor SET commands take effect before their ACKs are consumed. Count the
// requested pulse from the beginning of the drive call so UART wake latency is
// not unconditionally followed by another full requested sleep interval.
void sleep_to_pulse_deadline(int64_t action_start_us, int requested_pulse_us)
{
    const int64_t remaining_us = action_start_us + requested_pulse_us
                               - perf::monotonic_us();
    if (remaining_us > 0) {
        usleep(static_cast<useconds_t>(remaining_us));
    }
}

void write_command_fields(FILE* file, const UartCommandTiming& timing)
{
    fprintf(file, ",%lld,%lld,%ld,%d,%d,%d,%d,%d,%d,%d,%d,%d",
            static_cast<long long>(timing.tx_us),
            static_cast<long long>(timing.complete_us),
            timing.bytes_written,
            timing.expected_bytes,
            timing.write_errno,
            timing.read_errno,
            timing.short_write ? 1 : 0,
            timing.response_cmd,
            timing.ack_ok ? 1 : 0,
            timing.nack ? 1 : 0,
            timing.timeout ? 1 : 0,
            timing.checksum_error ? 1 : 0);
}

} // namespace

LiveDriveTrace::LiveDriveTrace(int motor_sched_priority)
    : motor_sched_priority_(motor_sched_priority)
{
    if (pthread_mutex_init(&lease_mutex_, nullptr) != 0) {
        LOGE("[motor-lease] failed to initialize pthread synchronization");
        stop_requested_ = true;
        return;
    }
    if (pthread_mutex_init(&serial_mutex_, nullptr) != 0) {
        pthread_mutex_destroy(&lease_mutex_);
        LOGE("[motor-lease] failed to initialize pthread synchronization");
        stop_requested_ = true;
        return;
    }
    if (pthread_cond_init(&lease_cond_, nullptr) != 0) {
        pthread_mutex_destroy(&serial_mutex_);
        pthread_mutex_destroy(&lease_mutex_);
        LOGE("[motor-lease] failed to initialize pthread synchronization");
        stop_requested_ = true;
        return;
    }
    synchronization_ready_ = true;

    const char* max_text = getenv("TENNIS_TRACE_MAX_ACTIONS");
    if (max_text && *max_text) {
        errno = 0;
        char* end = nullptr;
        long long parsed = strtoll(max_text, &end, 10);
        if (errno == 0 && end != max_text && *end == '\0' && parsed > 0) {
            max_actions_ = parsed;
        } else {
            LOGW("[live-trace] invalid TENNIS_TRACE_MAX_ACTIONS=%s; recording without a limit",
                 max_text);
        }
    }

    const char* stop_text = getenv("TENNIS_TRACE_STOP_AFTER_MAX");
    if (stop_text && *stop_text) {
        if (strcmp(stop_text, "1") == 0) {
            stop_after_max_ = true;
        } else if (strcmp(stop_text, "0") != 0) {
            LOGW("[live-trace] invalid TENNIS_TRACE_STOP_AFTER_MAX=%s; auto-stop disabled",
                 stop_text);
        }
    }

    if (stop_after_max_ && max_actions_ <= 0) {
        LOGW("[live-trace] TENNIS_TRACE_STOP_AFTER_MAX requires a valid TENNIS_TRACE_MAX_ACTIONS; auto-stop disabled");
        stop_after_max_ = false;
    }

    const char* path = getenv("TENNIS_TRACE_CSV");
    if (!path || !*path) {
        if (stop_after_max_) {
            LOGE("[live-trace] TENNIS_TRACE_CSV is required for automatic stop; refusing to run");
            stop_requested_ = true;
        }
        return;
    }

    file_ = fopen(path, "wb");
    if (!file_) {
        LOGE("[live-trace] failed to open %s: errno=%d", path, errno);
        if (stop_after_max_) {
            LOGE("[live-trace] automatic stop cannot count actions; refusing to run");
            stop_requested_ = true;
        }
        return;
    }

    fprintf(file_,
            "frame_id,action_id,action,state_before,state_after,ball_cx,ball_bottom_y,"
            "area_ratio,confidence,frame_bytes,uvc_sequence,uvc_overwritten_total,"
            "uvc_callback_interval_us,frame_age_at_read_us,vision_age_us,control_period_us,capture_wait_us,"
            "decode_preprocess_us,perception_sched_enter_us,rknn_inputs_set_us,"
            "rknn_run_us,rknn_outputs_get_us,postprocess_us,perception_sched_leave_us,"
            "detect_result,detection_count,decision_us,"
            "left_command,right_command,requested_pulse_us,"
            "drive_call_us,set_m1_us,set_m2_us,actual_sleep_us,pulse_overshoot_us,"
            "stop_call_us,stop_m1_us,stop_m2_us,m1_active_host_us,m2_active_host_us,"
            "set_m1_ok,set_m2_ok,stop_m1_ok,stop_m2_ok,write_error,"
            "actuation_total_us,frame_total_us,"
            "set_m1_tx_us,set_m1_complete_us,set_m1_bytes_written,set_m1_expected_bytes,"
            "set_m1_write_errno,set_m1_read_errno,set_m1_short_write,set_m1_response_cmd,set_m1_ack,set_m1_nack,set_m1_timeout,"
            "set_m1_checksum_error,"
            "set_m2_tx_us,set_m2_complete_us,set_m2_bytes_written,set_m2_expected_bytes,"
            "set_m2_write_errno,set_m2_read_errno,set_m2_short_write,set_m2_response_cmd,set_m2_ack,set_m2_nack,set_m2_timeout,"
            "set_m2_checksum_error,"
            "stop_m1_tx_us,stop_m1_complete_us,stop_m1_bytes_written,stop_m1_expected_bytes,"
            "stop_m1_write_errno,stop_m1_read_errno,stop_m1_short_write,stop_m1_response_cmd,stop_m1_ack,stop_m1_nack,stop_m1_timeout,"
            "stop_m1_checksum_error,"
            "stop_m2_tx_us,stop_m2_complete_us,stop_m2_bytes_written,stop_m2_expected_bytes,"
            "stop_m2_write_errno,stop_m2_read_errno,stop_m2_short_write,stop_m2_response_cmd,stop_m2_ack,stop_m2_nack,stop_m2_timeout,"
            "stop_m2_checksum_error\n");
    fflush(file_);
    LOGI("[live-trace] recording action timing to %s", path);
    if (stop_after_max_ && max_actions_ > 0) {
        LOGI("[live-trace] robot will stop after %lld recorded actions", max_actions_);
    }
}

LiveDriveTrace::~LiveDriveTrace()
{
    shutdown();
    close_file();
    if (synchronization_ready_) {
        pthread_cond_destroy(&lease_cond_);
        pthread_mutex_destroy(&serial_mutex_);
        pthread_mutex_destroy(&lease_mutex_);
    }
}

bool LiveDriveTrace::attach_motor(Motor& motor)
{
    if (!synchronization_ready_ || lease_thread_started_) return false;
    motor_ = &motor;
    lease_shutdown_ = false;
    const int rc = pthread_create(&lease_thread_, nullptr,
                                  &LiveDriveTrace::lease_thread_entry, this);
    if (rc != 0) {
        LOGE("[motor-lease] pthread_create failed: rc=%d", rc);
        motor_ = nullptr;
        stop_requested_ = true;
        return false;
    }
    lease_thread_started_ = true;
    LOGI("[motor-lease] watchdog started; clock=monotonic fail_closed=1");
    return true;
}

void LiveDriveTrace::shutdown()
{
    if (!synchronization_ready_ || !lease_thread_started_) return;

    // Stop through the same UART serialization path before asking the worker
    // to exit. This also cancels an outstanding continuous lease.
    if (motor_) {
        LiveDriveObservation observation;
        observation.state_before = "shutdown";
        observation.state_after = "shutdown";
        run_stop(*motor_, observation, "shutdown_stop");
    }

    pthread_mutex_lock(&lease_mutex_);
    lease_shutdown_ = true;
    lease_active_ = false;
    pthread_cond_broadcast(&lease_cond_);
    pthread_mutex_unlock(&lease_mutex_);
    pthread_join(lease_thread_, nullptr);
    lease_thread_started_ = false;
    motor_ = nullptr;
}

bool LiveDriveTrace::continuous_active() const
{
    if (!synchronization_ready_) return false;
    // pthread's C API does not expose a const mutex operation.
    pthread_mutex_t* mutex = const_cast<pthread_mutex_t*>(&lease_mutex_);
    pthread_mutex_lock(mutex);
    const bool active = lease_active_;
    pthread_mutex_unlock(mutex);
    return active;
}

void* LiveDriveTrace::lease_thread_entry(void* arg)
{
    static_cast<LiveDriveTrace*>(arg)->lease_thread_main();
    return nullptr;
}

void LiveDriveTrace::lease_thread_main()
{
    pthread_mutex_lock(&lease_mutex_);
    while (!lease_shutdown_) {
        while (!lease_shutdown_ && !lease_active_) {
            pthread_cond_wait(&lease_cond_, &lease_mutex_);
        }
        if (lease_shutdown_) break;

        const int64_t remaining_us = lease_deadline_us_ - perf::monotonic_us();
        if (remaining_us > 0) {
            struct timespec wake;
            clock_gettime(CLOCK_REALTIME, &wake);
            wake.tv_sec += remaining_us / 1000000;
            wake.tv_nsec += (remaining_us % 1000000) * 1000;
            if (wake.tv_nsec >= 1000000000L) {
                wake.tv_sec++;
                wake.tv_nsec -= 1000000000L;
            }
            pthread_cond_timedwait(&lease_cond_, &lease_mutex_, &wake);
            continue;
        }

        const int expired_left = lease_left_command_;
        const int expired_right = lease_right_command_;
        lease_active_ = false;

        // Keep lease_mutex_ held while acquiring the UART mutex. A refresh
        // follows the same lock order, so an expired STOP cannot race behind a
        // newly submitted velocity and accidentally stop the new command.
        pthread_mutex_lock(&serial_mutex_);
        const bool scheduler_ok = enter_motor_scheduler();
        // Failure to raise the watchdog thread's scheduling priority is not a
        // reason to skip the safety action.  STOP must still be attempted
        // immediately under the thread's current policy.
        if (motor_) {
            motor_->standby();
            motion_generation_.fetch_add(1);
            if (!motor_->healthy()) stop_requested_ = true;
        }
        if (scheduler_ok) leave_motor_scheduler();
        pthread_mutex_unlock(&serial_mutex_);

        LOGW("[motor-lease] expired; STOP left=%d right=%d",
             expired_left, expired_right);
    }
    pthread_mutex_unlock(&lease_mutex_);
}

bool LiveDriveTrace::begin_serial_action(Motor& motor,
                                         bool* cancelled_continuous)
{
    if (!synchronization_ready_ || (motor_ && motor_ != &motor)) {
        LOGE("[motor-lease] invalid or mismatched Motor instance");
        stop_requested_ = true;
        return false;
    }

    pthread_mutex_lock(&lease_mutex_);
    const bool was_active = lease_active_;
    lease_active_ = false;
    pthread_cond_broadcast(&lease_cond_);
    pthread_mutex_lock(&serial_mutex_);
    pthread_mutex_unlock(&lease_mutex_);
    if (cancelled_continuous) *cancelled_continuous = was_active;
    return true;
}

void LiveDriveTrace::end_serial_action()
{
    pthread_mutex_unlock(&serial_mutex_);
}

int64_t LiveDriveTrace::frame_start_us() const
{
    return enabled() ? perf::monotonic_us() : -1;
}

bool LiveDriveTrace::enter_motor_scheduler()
{
    if (motor_sched_priority_ < 0) return true;

    if (!set_current_scheduler_priority(motor_sched_priority_)) {
        LOGE("[motor-sched] failed to enter priority %d; stopping live drive",
             motor_sched_priority_);
        stop_requested_ = true;
        return false;
    }
    return true;
}

void LiveDriveTrace::leave_motor_scheduler()
{
    if (motor_sched_priority_ < 0) return;

    if (!set_current_scheduler_priority(0)) {
        LOGE("[motor-sched] failed to restore SCHED_OTHER; stopping live drive");
        stop_requested_ = true;
    }
}

void LiveDriveTrace::run_pulse(Motor& motor,
                               const LiveDriveObservation& observation,
                               const char* action,
                               int left_command,
                               int right_command,
                               int requested_pulse_us)
{
    if (stop_requested_) {
        bool cancelled_continuous = false;
        if (begin_serial_action(motor, &cancelled_continuous)) {
            motor.standby();
            end_serial_action();
            if (cancelled_continuous) motion_generation_.fetch_add(1);
        }
        return;
    }

    bool cancelled_continuous = false;
    if (!begin_serial_action(motor, &cancelled_continuous)) {
        motor.standby();
        return;
    }

    if (!enter_motor_scheduler()) {
        motor.standby();
        end_serial_action();
        if (cancelled_continuous) motion_generation_.fetch_add(1);
        return;
    }

    if (!enabled()) {
        const int64_t action_start_us = perf::monotonic_us();
        motor.drive(left_command, right_command);
        sleep_to_pulse_deadline(action_start_us, requested_pulse_us);
        motor.standby();
        motion_generation_++;
        if (!motor.healthy()) {
            LOGE("[motor] STOP failed; stopping live drive");
            stop_requested_ = true;
        }
        leave_motor_scheduler();
        end_serial_action();
        return;
    }

    motor.begin_io_trace();
    int64_t action_start_us = perf::monotonic_us();
    motor.drive(left_command, right_command);
    int64_t drive_return_us = perf::monotonic_us();
    int64_t sleep_start_us = perf::monotonic_us();
    sleep_to_pulse_deadline(action_start_us, requested_pulse_us);
    int64_t sleep_end_us = perf::monotonic_us();
    motor.standby();
    motion_generation_++;
    int64_t action_end_us = perf::monotonic_us();
    MotorIoTrace io = motor.end_io_trace();
    leave_motor_scheduler();
    end_serial_action();

    if (!motor.healthy()) {
        LOGE("[motor] STOP failed; stopping live drive");
        stop_requested_ = true;
    }

    write_row(observation, action, left_command, right_command,
              requested_pulse_us,
              drive_return_us - action_start_us,
              sleep_end_us - sleep_start_us,
              action_end_us - sleep_end_us,
              action_start_us, action_end_us, io);
}

void LiveDriveTrace::run_continuous(Motor& motor,
                                    const LiveDriveObservation& observation,
                                    const char* action,
                                    int left_command,
                                    int right_command,
                                    int lease_us)
{
    if (stop_requested_ || lease_us <= 0) {
        run_stop(motor, observation, "continuous_invalid_stop");
        return;
    }
    if (!synchronization_ready_ || (motor_ && motor_ != &motor)) {
        LOGE("[motor-lease] cannot submit continuous command");
        stop_requested_ = true;
        motor.standby();
        return;
    }

    pthread_mutex_lock(&lease_mutex_);
    pthread_mutex_lock(&serial_mutex_);
    if (lease_shutdown_) {
        pthread_mutex_unlock(&serial_mutex_);
        pthread_mutex_unlock(&lease_mutex_);
        stop_requested_ = true;
        return;
    }

    const bool replaced_active_lease = lease_active_;
    if (!enter_motor_scheduler()) {
        lease_active_ = false;
        pthread_cond_broadcast(&lease_cond_);
        motor.standby();
        if (replaced_active_lease) motion_generation_.fetch_add(1);
        pthread_mutex_unlock(&serial_mutex_);
        pthread_mutex_unlock(&lease_mutex_);
        return;
    }

    if (enabled()) motor.begin_io_trace();
    const int64_t action_start_us = perf::monotonic_us();
    motor.drive(left_command, right_command);
    int64_t action_end_us = perf::monotonic_us();

    if (motor.healthy()) {
        lease_left_command_ = left_command;
        lease_right_command_ = right_command;
        lease_deadline_us_ = action_start_us + lease_us;
        lease_active_ = lease_deadline_us_ > action_end_us;
        if (!lease_active_) {
            // A SET call that itself consumed the entire lease must not leave
            // its newly accepted velocity running without a watchdog owner.
            motor.standby();
            motion_generation_.fetch_add(1);
            action_end_us = perf::monotonic_us();
            LOGW("[motor-lease] SET completed after its lease; STOP applied");
        }
    } else {
        lease_active_ = false;
        stop_requested_ = true;
        motion_generation_.fetch_add(1);
    }
    pthread_cond_broadcast(&lease_cond_);

    MotorIoTrace io = enabled() ? motor.end_io_trace() : MotorIoTrace{};
    if (!motor.healthy()) stop_requested_ = true;

    leave_motor_scheduler();
    pthread_mutex_unlock(&serial_mutex_);
    pthread_mutex_unlock(&lease_mutex_);

    if (enabled()) {
        write_row(observation, action, left_command, right_command,
                  lease_us, action_end_us - action_start_us,
                  0, 0, action_start_us, action_end_us, io);
    }
}

void LiveDriveTrace::run_brake_settle(
    Motor& motor,
    const LiveDriveObservation& observation,
    const char* action,
    int settle_us)
{
    settle_us = std::max(0, std::min(500000, settle_us));
    if (!begin_serial_action(motor, nullptr)) {
        motor.brake();
        return;
    }

    // A scheduler transition failure requests shutdown, but must never skip
    // the physical brake at the exact point where continuous motion is being
    // cancelled.
    const bool scheduler_ok = enter_motor_scheduler();
    if (enabled()) motor.begin_io_trace();
    const int64_t action_start_us = perf::monotonic_us();
    motor.brake();
    const int64_t brake_return_us = perf::monotonic_us();
    sleep_to_pulse_deadline(brake_return_us, settle_us);
    const int64_t sleep_end_us = perf::monotonic_us();
    motor.standby();
    const int64_t action_end_us = perf::monotonic_us();
    const MotorIoTrace io = enabled() ? motor.end_io_trace() : MotorIoTrace{};
    motion_generation_.fetch_add(1);

    if (!motor.healthy()) {
        LOGE("[motor] BRAKE/STOP failed; stopping live drive");
        stop_requested_ = true;
    }
    if (scheduler_ok) leave_motor_scheduler();
    end_serial_action();

    if (enabled()) {
        write_row(observation, action, 0, 0, settle_us,
                  brake_return_us - action_start_us,
                  sleep_end_us - brake_return_us,
                  action_end_us - sleep_end_us,
                  action_start_us, action_end_us, io);
    }
}

void LiveDriveTrace::run_stop(Motor& motor,
                              const LiveDriveObservation& observation,
                              const char* action)
{
    bool cancelled_continuous = false;
    if (!begin_serial_action(motor, &cancelled_continuous)) {
        motor.standby();
        return;
    }

    if (!enter_motor_scheduler()) {
        motor.standby();
        end_serial_action();
        if (cancelled_continuous) motion_generation_.fetch_add(1);
        return;
    }

    if (!enabled()) {
        motor.standby();
        if (!motor.healthy()) {
            LOGE("[motor] STOP failed; stopping live drive");
            stop_requested_ = true;
        }
        leave_motor_scheduler();
        end_serial_action();
        if (cancelled_continuous) motion_generation_.fetch_add(1);
        return;
    }

    motor.begin_io_trace();
    int64_t action_start_us = perf::monotonic_us();
    motor.standby();
    int64_t action_end_us = perf::monotonic_us();
    MotorIoTrace io = motor.end_io_trace();
    leave_motor_scheduler();
    end_serial_action();

    if (cancelled_continuous) motion_generation_.fetch_add(1);

    if (!motor.healthy()) {
        LOGE("[motor] STOP failed; stopping live drive");
        stop_requested_ = true;
    }

    write_row(observation, action, 0, 0, 0,
              0, 0, action_end_us - action_start_us,
              action_start_us, action_end_us, io);
}

void LiveDriveTrace::write_row(const LiveDriveObservation& observation,
                               const char* action,
                               int left_command,
                               int right_command,
                               int requested_pulse_us,
                               int64_t drive_call_us,
                               int64_t actual_sleep_us,
                               int64_t stop_call_us,
                               int64_t action_start_us,
                               int64_t action_end_us,
                               const MotorIoTrace& io)
{
    if (!file_) return;

    action_id_++;
    int64_t m1_active_us = active_time_us(io.set_m1, io.stop_m1);
    int64_t m2_active_us = active_time_us(io.set_m2, io.stop_m2);
    int64_t longest_active_us = m1_active_us > m2_active_us ? m1_active_us : m2_active_us;
    int64_t pulse_overshoot_us = longest_active_us >= 0
                                     ? longest_active_us - requested_pulse_us
                                     : -1;
    int write_error = command_write_error(io.set_m1) ||
                      command_write_error(io.set_m2) ||
                      command_write_error(io.stop_m1) ||
                      command_write_error(io.stop_m2);
    int64_t frame_total_us = observation.frame_start_us >= 0
                                 ? action_end_us - observation.frame_start_us
                                 : -1;
    int64_t decision_us = observation.decision_start_us >= 0
                              ? action_start_us - observation.decision_start_us
                              : -1;
    int64_t vision_age_us = observation.frame_arrival_us >= 0
                                ? action_start_us - observation.frame_arrival_us
                                : -1;

    fprintf(file_,
            "%d,%lld,%s,%s,%s,%d,%d,%.6f,%.6f,%d,%llu,%llu,"
            "%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%d,%d,%lld,"
            "%d,%d,%d,"
            "%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%lld,"
            "%d,%d,%d,%d,%d,%lld,%lld",
            observation.frame_id,
            action_id_,
            action,
            observation.state_before,
            observation.state_after,
            observation.ball_cx,
            observation.ball_bottom_y,
            observation.area_ratio,
            observation.confidence,
            observation.frame_bytes,
            static_cast<unsigned long long>(observation.uvc_sequence),
            static_cast<unsigned long long>(observation.uvc_overwritten_total),
            static_cast<long long>(observation.uvc_callback_interval_us),
            static_cast<long long>(observation.frame_age_at_read_us),
            static_cast<long long>(vision_age_us),
            static_cast<long long>(observation.control_period_us),
            static_cast<long long>(observation.capture_wait_us),
            static_cast<long long>(observation.decode_preprocess_us),
            static_cast<long long>(observation.perception_sched_enter_us),
            static_cast<long long>(observation.detect.inputs_set_us),
            static_cast<long long>(observation.detect.run_us),
            static_cast<long long>(observation.detect.outputs_get_us),
            static_cast<long long>(observation.detect.postprocess_us),
            static_cast<long long>(observation.perception_sched_leave_us),
            observation.detect_result,
            observation.detection_count,
            static_cast<long long>(decision_us),
            left_command,
            right_command,
            requested_pulse_us,
            static_cast<long long>(drive_call_us),
            static_cast<long long>(io.set_m1.roundtrip_us),
            static_cast<long long>(io.set_m2.roundtrip_us),
            static_cast<long long>(actual_sleep_us),
            static_cast<long long>(pulse_overshoot_us),
            static_cast<long long>(stop_call_us),
            static_cast<long long>(io.stop_m1.roundtrip_us),
            static_cast<long long>(io.stop_m2.roundtrip_us),
            static_cast<long long>(m1_active_us),
            static_cast<long long>(m2_active_us),
            io.set_m1.ack_ok ? 1 : 0,
            io.set_m2.ack_ok ? 1 : 0,
            io.stop_m1.ack_ok ? 1 : 0,
            io.stop_m2.ack_ok ? 1 : 0,
            write_error,
            static_cast<long long>(action_end_us - action_start_us),
            static_cast<long long>(frame_total_us));

    write_command_fields(file_, io.set_m1);
    write_command_fields(file_, io.set_m2);
    write_command_fields(file_, io.stop_m1);
    write_command_fields(file_, io.stop_m2);
    fputc('\n', file_);

    rows_since_flush_++;
    if (rows_since_flush_ >= 10) {
        fflush(file_);
        rows_since_flush_ = 0;
    }

    if (max_actions_ > 0 && action_id_ >= max_actions_) {
        if (stop_after_max_) {
            stop_requested_ = true;
            LOGI("[live-trace] reached TENNIS_TRACE_MAX_ACTIONS=%lld; robot stopped, exiting main loop",
                 max_actions_);
        } else {
            LOGI("[live-trace] reached TENNIS_TRACE_MAX_ACTIONS=%lld; tracing disabled",
                 max_actions_);
        }
        close_file();
    }
}

void LiveDriveTrace::close_file()
{
    if (!file_) return;
    fflush(file_);
    fclose(file_);
    file_ = nullptr;
}
