// Host-only timing test for the independent continuous-drive watchdog. The
// PWM backend points at a nonexistent directory, so no hardware is touched;
// this test exercises lease renewal/cancellation and watchdog expiry.

#include "motor/motor.hpp"
#include "perf/live_drive_trace.hpp"

#include <cstdio>
#include <unistd.h>

// live_drive_trace.cpp normally obtains this from hardware_bench.cpp. Tests
// disable realtime scheduling and provide the smallest faithful stub.
bool set_current_scheduler_priority(int)
{
    return true;
}

namespace {

bool expect(bool condition, const char* text)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", text);
    return false;
}

} // namespace

int main()
{
    bool ok = true;
    Motor motor(MotorDriverType::PWM, "/tmp/tennis-missing-pwm/");
    LiveDriveTrace trace(-1);
    ok &= expect(trace.attach_motor(motor),
                 "motor watchdog thread must start");

    LiveDriveObservation observation;
    const uint64_t initial_generation = trace.motion_generation();
    trace.run_continuous(motor, observation, "test_lease", 30, 30, 50000);
    ok &= expect(trace.continuous_active(),
                 "new continuous command must activate a lease");
    usleep(130000);
    ok &= expect(!trace.continuous_active(),
                 "expired lease must be cancelled by the watchdog");
    ok &= expect(trace.motion_generation() > initial_generation,
                 "watchdog STOP must invalidate cached motion frames");

    const uint64_t expired_generation = trace.motion_generation();
    trace.run_continuous(motor, observation, "test_renew", 25, 25, 80000);
    usleep(40000);
    trace.run_continuous(motor, observation, "test_renew", 25, 25, 80000);
    usleep(55000);
    ok &= expect(trace.continuous_active(),
                 "refresh must extend a continuous lease deadline");
    usleep(60000);
    ok &= expect(!trace.continuous_active(),
                 "renewed lease must still expire when refreshes stop");

    trace.run_continuous(motor, observation, "test_cancel", 25, 25, 300000);
    trace.run_stop(motor, observation, "test_cancel_stop");
    ok &= expect(!trace.continuous_active(),
                 "explicit STOP must cancel a live lease synchronously");
    ok &= expect(trace.motion_generation() > expired_generation,
                 "explicit cancellation must invalidate cached motion frames");

    const uint64_t stop_generation = trace.motion_generation();
    trace.run_continuous(motor, observation, "test_brake", 25, 25, 300000);
    trace.run_brake_settle(motor, observation, "test_brake_settle", 20000);
    ok &= expect(!trace.continuous_active(),
                 "active brake must cancel a continuous lease");
    ok &= expect(trace.motion_generation() > stop_generation,
                 "brake/settle transition must invalidate motion frames");

    trace.shutdown();
    if (!ok) return 1;
    std::puts("motor_lease_test: PASS");
    return 0;
}
