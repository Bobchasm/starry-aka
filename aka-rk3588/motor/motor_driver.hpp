#ifndef MOTOR_DRIVER_HPP
#define MOTOR_DRIVER_HPP

#include <stdint.h>

// Per-command UART diagnostics. Timestamps use CLOCK_MONOTONIC microseconds.
// Negative values mean that the corresponding event was not observed.
struct UartCommandTiming {
    int64_t tx_us = -1;
    int64_t complete_us = -1;
    int64_t roundtrip_us = -1;
    long bytes_written = -1;
    int expected_bytes = 0;
    int write_errno = 0;
    int read_errno = 0;
    int response_cmd = -1;
    bool ack_ok = false;
    bool nack = false;
    bool timeout = false;
    bool checksum_error = false;
    bool short_write = false;
};

struct MotorIoTrace {
    UartCommandTiming set_m1;
    UartCommandTiming set_m2;
    UartCommandTiming stop_m1;
    UartCommandTiming stop_m2;
};

// Abstract base class for motor driver backends.
// Concrete implementations: PwmMotorDriver, UartMotorDriver
class MotorDriver {
public:
    virtual ~MotorDriver() = default;

    // Differential drive: positive = forward, negative = backward, range [-100, 100]
    virtual void drive(int left_speed, int right_speed) = 0;

    // Both wheels locked (active brake)
    virtual void brake() = 0;

    // All outputs disabled (coast)
    virtual void standby() = 0;

    // False means a safety-critical motor command failed. Callers must stop
    // issuing movement commands and leave the live loop.
    virtual bool healthy() const { return true; }

    // Optional diagnostics. Backends that do not support command-level timing
    // keep the default no-op implementation.
    virtual void begin_io_trace() {}
    virtual MotorIoTrace end_io_trace() { return MotorIoTrace{}; }
};

#endif // MOTOR_DRIVER_HPP
