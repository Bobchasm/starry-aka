#include "perf/live_drive_trace.hpp"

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
            "area_ratio,confidence,left_command,right_command,requested_pulse_us,"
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
    close_file();
}

int64_t LiveDriveTrace::frame_start_us() const
{
    return enabled() ? perf::monotonic_us() : -1;
}

bool LiveDriveTrace::enter_motor_scheduler()
{
    if (motor_sched_priority_ < 0) return true;

    int observed_policy = 0;
    int observed_priority = 0;
    if (!configure_current_scheduler(motor_sched_priority_,
                                     &observed_policy,
                                     &observed_priority)) {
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

    int observed_policy = 0;
    int observed_priority = 0;
    if (!configure_current_scheduler(0, &observed_policy, &observed_priority)) {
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
        motor.standby();
        return;
    }

    if (!enter_motor_scheduler()) {
        motor.standby();
        return;
    }

    if (!enabled()) {
        const int64_t action_start_us = perf::monotonic_us();
        motor.drive(left_command, right_command);
        sleep_to_pulse_deadline(action_start_us, requested_pulse_us);
        motor.standby();
        leave_motor_scheduler();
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
    int64_t action_end_us = perf::monotonic_us();
    MotorIoTrace io = motor.end_io_trace();
    leave_motor_scheduler();

    write_row(observation, action, left_command, right_command,
              requested_pulse_us,
              drive_return_us - action_start_us,
              sleep_end_us - sleep_start_us,
              action_end_us - sleep_end_us,
              action_start_us, action_end_us, io);
}

void LiveDriveTrace::run_stop(Motor& motor,
                              const LiveDriveObservation& observation,
                              const char* action)
{
    if (stop_requested_) {
        motor.standby();
        return;
    }

    if (!enter_motor_scheduler()) {
        motor.standby();
        return;
    }

    if (!enabled()) {
        motor.standby();
        leave_motor_scheduler();
        return;
    }

    motor.begin_io_trace();
    int64_t action_start_us = perf::monotonic_us();
    motor.standby();
    int64_t action_end_us = perf::monotonic_us();
    MotorIoTrace io = motor.end_io_trace();
    leave_motor_scheduler();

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

    fprintf(file_,
            "%d,%lld,%s,%s,%s,%d,%d,%.6f,%.6f,%d,%d,%d,"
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
