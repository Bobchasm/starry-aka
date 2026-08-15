#include "uart_motor_driver.hpp"

#include <cstdio>
#include <cstring>
#include <cstdint>
#include <algorithm>
#include <cerrno>
#include <cstdlib>

#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <sys/select.h>

#include "perf/timing.hpp"

// ── Protocol constants ────────────────────────────────────────────────────────
static const uint8_t FRAME_SOF0 = 0xAA;
static const uint8_t FRAME_SOF1 = 0x55;

static const uint8_t CMD_INIT       = 0x01;
static const uint8_t CMD_CONFIG     = 0x02;
static const uint8_t CMD_SET_SPEED  = 0x10;   // per-motor: [id, int16 BE]
static const uint8_t CMD_STOP       = 0x11;
static const uint8_t CMD_BRAKE      = 0x12;
// CMD_SET_SPEEDS (0x13) not supported by current firmware
static const uint8_t CMD_RESET      = 0xFF;

static const uint8_t RSP_ACK  = 0x80;
static const uint8_t RSP_NACK = 0x81;

// A SET frame is only a few bytes at 115200 baud. A controller that cannot
// acknowledge it within this bounded window is not safe to leave driving
// continuously. STOP keeps its retry-oriented path because both STOP frames
// are transmitted before the host waits for their ACKs.
static const int SET_ACK_TIMEOUT_MS = 100;

// ── Helpers ───────────────────────────────────────────────────────────────────
static uint8_t calc_checksum(uint8_t cmd, uint8_t len, const uint8_t* payload)
{
    uint8_t chk = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) chk ^= payload[i];
    return chk;
}

static void put_be16(uint8_t* buf, uint16_t v)
{
    buf[0] = (v >> 8) & 0xFF;
    buf[1] =  v       & 0xFF;
}

// ── Constructor / Destructor ──────────────────────────────────────────────────
UartMotorDriver::UartMotorDriver(const std::string& uart_dev,
                                 int speed_scale,
                                 uint16_t ppr,
                                 uint16_t pwm_freq)
    : fd_(-1), speed_scale_(speed_scale), ppr_(ppr), pwm_freq_(pwm_freq)
{
    const char* paired_value = getenv("TENNIS_MOTOR_PAIRED_IO");
    if (paired_value && strcmp(paired_value, "0") == 0) {
        paired_io_ = false;
    }
    printf("MOTOR_UART_IO mode=%s\n", paired_io_ ? "paired" : "sequential");

    if (!open_uart(uart_dev)) {
        fprintf(stderr, "[UartMotorDriver] Failed to open %s\n", uart_dev.c_str());
        return;
    }
    // Match tennis.cpp open_port: wait for ESP32 to settle then flush stale bytes
    usleep(100000);
    tcflush(fd_, TCIOFLUSH);
    cmd_init();
    cmd_config(ppr_, pwm_freq_);
}

UartMotorDriver::~UartMotorDriver()
{
    if (fd_ >= 0) {
        // Reset ESP32 controller: stops motors and returns to UNINIT state
        uint8_t no_payload = 0;
        send_frame(CMD_RESET, &no_payload, 0);
        close_uart();
    }
}

// ── UART open / close ─────────────────────────────────────────────────────────
bool UartMotorDriver::open_uart(const std::string& dev)
{
    fd_ = open(dev.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) return false;

    struct termios tty;
    memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) { close(fd_); fd_ = -1; return false; }

    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8-bit chars
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);          // no parity
    tty.c_cflag &= ~CSTOPB;                     // 1 stop bit
    tty.c_cflag &= ~CRTSCTS;                    // no HW flow control

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);

    tty.c_oflag &= ~OPOST;
    tty.c_lflag  = 0;

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    tcflush(fd_, TCIOFLUSH);
    if (tcsetattr(fd_, TCSANOW, &tty) != 0) { close(fd_); fd_ = -1; return false; }

    return true;
}

void UartMotorDriver::close_uart()
{
    if (fd_ >= 0) { close(fd_); fd_ = -1; }
}

// ── Frame send / recv ─────────────────────────────────────────────────────────
void UartMotorDriver::send_frame(uint8_t cmd, const uint8_t* payload, uint8_t len,
                                 UartCommandTiming* timing)
{
    if (timing) {
        *timing = UartCommandTiming{};
        timing->tx_us = perf::monotonic_us();
        timing->expected_bytes = 5 + len;
    }
    if (fd_ < 0) {
        if (timing) timing->write_errno = EBADF;
        return;
    }

    uint8_t buf[64];
    buf[0] = FRAME_SOF0;
    buf[1] = FRAME_SOF1;
    buf[2] = cmd;
    buf[3] = len;
    if (len > 0 && payload) memcpy(&buf[4], payload, len);
    buf[4 + len] = calc_checksum(cmd, len, payload ? payload : (const uint8_t*)"");
    errno = 0;
    ssize_t written = write(fd_, buf, 5 + len);
    if (timing) {
        timing->bytes_written = static_cast<long>(written);
        timing->short_write = written != static_cast<ssize_t>(5 + len);
        if (written < 0) timing->write_errno = errno;
    }
}

bool UartMotorDriver::recv_frame(uint8_t* cmd_out, uint8_t* payload_out,
                                  uint8_t* len_out, int timeout_ms,
                                  UartCommandTiming* timing)
{
    auto finish = [&](bool ok) -> bool {
        if (timing) {
            timing->complete_us = perf::monotonic_us();
            if (timing->tx_us >= 0) {
                timing->roundtrip_us = timing->complete_us - timing->tx_us;
            }
        }
        return ok;
    };

    if (fd_ < 0) {
        if (timing) timing->read_errno = EBADF;
        return finish(false);
    }

    // 1 = byte read, 0 = timeout, -1 = select/read error.
    int wait_errno = 0;
    auto wait_byte = [&](uint8_t* b, int ms) -> int {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd_, &fds);
        struct timeval tv = { ms / 1000, (ms % 1000) * 1000 };
        errno = 0;
        int ready = select(fd_ + 1, &fds, nullptr, nullptr, &tv);
        if (ready == 0) return 0;
        if (ready < 0) {
            wait_errno = errno;
            return -1;
        }
        errno = 0;
        ssize_t read_len = read(fd_, b, 1);
        if (read_len == 1) return 1;
        wait_errno = read_len < 0 ? errno : EIO;
        return -1;
    };

    auto fail_wait = [&](int result) -> bool {
        if (timing) {
            if (result == 0) timing->timeout = true;
            if (result < 0) timing->read_errno = wait_errno;
        }
        return finish(false);
    };

    // Wait for SOF
    uint8_t b;
    int deadline = timeout_ms;
    while (deadline > 0) {
        int result = wait_byte(&b, 10);
        if (result == 0) { deadline -= 10; continue; }
        if (result < 0) return fail_wait(result);
        if (b != FRAME_SOF0) continue;
        result = wait_byte(&b, 10);
        if (result != 1) return fail_wait(result);
        if (b == FRAME_SOF1) break;
    }
    if (deadline <= 0) return fail_wait(0);

    uint8_t cmd, len;
    int result = wait_byte(&cmd, 50);
    if (result != 1) return fail_wait(result);
    result = wait_byte(&len, 50);
    if (result != 1) return fail_wait(result);

    uint8_t payload[32] = {};
    for (uint8_t i = 0; i < len && i < sizeof(payload); i++) {
        result = wait_byte(&payload[i], 50);
        if (result != 1) return fail_wait(result);
    }

    uint8_t chk;
    result = wait_byte(&chk, 50);
    if (result != 1) return fail_wait(result);

    if (calc_checksum(cmd, len, payload) != chk) {
        if (timing) timing->checksum_error = true;
        return finish(false);
    }

    *cmd_out = cmd;
    *len_out = len;
    if (payload_out) memcpy(payload_out, payload, len);
    if (timing) {
        timing->response_cmd = cmd;
        timing->ack_ok = cmd == RSP_ACK;
        timing->nack = cmd == RSP_NACK;
    }
    return finish(true);
}

// ── Protocol commands ─────────────────────────────────────────────────────────
void UartMotorDriver::cmd_init()
{
    send_frame(CMD_INIT, nullptr, 0);
    uint8_t cmd, payload[8], len;
    recv_frame(&cmd, payload, &len, 500);
    // Expect RSP_ACK; ignore errors (best-effort init)
}

void UartMotorDriver::cmd_config(uint16_t ppr, uint16_t pwm_freq)
{
    uint8_t payload[4];
    put_be16(&payload[0], ppr);
    put_be16(&payload[2], pwm_freq);
    send_frame(CMD_CONFIG, payload, 4);
    uint8_t cmd, rsp[8], len;
    recv_frame(&cmd, rsp, &len, 500);
}

bool UartMotorDriver::cmd_set_speeds(int16_t m1_rpm, int16_t m2_rpm)
{
    // Firmware only supports CMD_SET_SPEED (0x10) per-motor:
    //   payload: [motor_id(1B)] [speed(int16 BE)]
    uint8_t p1[3] = { 0x00,
                      (uint8_t)((uint16_t)m1_rpm >> 8),
                      (uint8_t)((uint16_t)m1_rpm & 0xFF) };
    uint8_t p2[3] = { 0x01,
                      (uint8_t)((uint16_t)m2_rpm >> 8),
                      (uint8_t)((uint16_t)m2_rpm & 0xFF) };
    UartCommandTiming* set_m1 = io_trace_enabled_ ? &io_trace_.set_m1 : nullptr;
    UartCommandTiming* set_m2 = io_trace_enabled_ ? &io_trace_.set_m2 : nullptr;
    uint8_t cmd, rsp[8], len;
    bool m1_ok = false;
    bool m2_ok = false;
    if (paired_io_) {
        // Transmit both wheel commands before waiting for either ACK. This
        // bounds start skew by two short UART frames instead of by a delayed
        // userspace wakeup after the first ACK. Firmware replies in request
        // order, so attribute the two ACKs likewise.
        send_frame(CMD_SET_SPEED, p1, 3, set_m1);
        send_frame(CMD_SET_SPEED, p2, 3, set_m2);
        m1_ok = recv_frame(&cmd, rsp, &len, SET_ACK_TIMEOUT_MS, set_m1) &&
                cmd == RSP_ACK;
        m2_ok = recv_frame(&cmd, rsp, &len, SET_ACK_TIMEOUT_MS, set_m2) &&
                cmd == RSP_ACK;
    } else {
        // Runtime fallback for controller firmware that cannot accept two
        // framed commands before the first ACK is consumed.
        send_frame(CMD_SET_SPEED, p1, 3, set_m1);
        m1_ok = recv_frame(&cmd, rsp, &len, SET_ACK_TIMEOUT_MS, set_m1) &&
                cmd == RSP_ACK;
        send_frame(CMD_SET_SPEED, p2, 3, set_m2);
        m2_ok = recv_frame(&cmd, rsp, &len, SET_ACK_TIMEOUT_MS, set_m2) &&
                cmd == RSP_ACK;
    }
    return m1_ok && m2_ok;
}

bool UartMotorDriver::cmd_stop(uint8_t motor_id)
{
    UartCommandTiming* timing = nullptr;
    if (io_trace_enabled_) {
        timing = motor_id == 0 ? &io_trace_.stop_m1 : &io_trace_.stop_m2;
    }
    for (int attempt = 1; attempt <= 3; attempt++) {
        send_frame(CMD_STOP, &motor_id, 1, timing);
        uint8_t cmd = 0, rsp[8] = {}, len = 0;
        if (recv_frame(&cmd, rsp, &len, 500, timing) && cmd == RSP_ACK) {
            if (attempt > 1) {
                fprintf(stderr,
                        "[UartMotorDriver] STOP motor %u succeeded on retry %d\n",
                        motor_id, attempt);
            }
            return true;
        }
        fprintf(stderr,
                "[UartMotorDriver] STOP motor %u ACK failed (attempt %d/3)\n",
                motor_id, attempt);
    }
    return false;
}

bool UartMotorDriver::cmd_stop_both()
{
    const uint8_t m1 = 0;
    const uint8_t m2 = 1;
    UartCommandTiming* stop_m1 = io_trace_enabled_ ? &io_trace_.stop_m1 : nullptr;
    UartCommandTiming* stop_m2 = io_trace_enabled_ ? &io_trace_.stop_m2 : nullptr;

    for (int attempt = 1; attempt <= 3; attempt++) {
        // Send both STOP frames first. Even if reading an ACK is delayed by UVC
        // or NPU load, both stop requests have already reached the controller.
        send_frame(CMD_STOP, &m1, 1, stop_m1);
        send_frame(CMD_STOP, &m2, 1, stop_m2);

        uint8_t cmd1 = 0, cmd2 = 0, rsp[8] = {}, len = 0;
        const bool m1_ok = recv_frame(&cmd1, rsp, &len, 500, stop_m1) &&
                           cmd1 == RSP_ACK;
        const bool m2_ok = recv_frame(&cmd2, rsp, &len, 500, stop_m2) &&
                           cmd2 == RSP_ACK;
        if (m1_ok && m2_ok) {
            if (attempt > 1) {
                fprintf(stderr,
                        "[UartMotorDriver] paired STOP succeeded on retry %d\n",
                        attempt);
            }
            return true;
        }
        fprintf(stderr,
                "[UartMotorDriver] paired STOP ACK failed m1=%d m2=%d (attempt %d/3)\n",
                m1_ok ? 1 : 0, m2_ok ? 1 : 0, attempt);
    }
    return false;
}

bool UartMotorDriver::cmd_brake(uint8_t motor_id)
{
    send_frame(CMD_BRAKE, &motor_id, 1);
    uint8_t cmd = 0, rsp[8] = {}, len = 0;
    return recv_frame(&cmd, rsp, &len, 500) && cmd == RSP_ACK;
}

void UartMotorDriver::emergency_stop()
{
    if (fd_ < 0) return;

    // Fail closed: request active braking for both wheels and reset the motor
    // controller. We intentionally do not wait for ACKs here because this path
    // is entered precisely when the normal STOP/ACK exchange is unreliable.
    const uint8_t m1 = 0;
    const uint8_t m2 = 1;
    send_frame(CMD_BRAKE, &m1, 1);
    send_frame(CMD_BRAKE, &m2, 1);
    send_frame(CMD_RESET, nullptr, 0);
    (void)tcdrain(fd_);
}

// ── MotorDriver interface ─────────────────────────────────────────────────────

// Convert Motor [-100,100] to RPM
static int16_t to_rpm(int speed, int scale)
{
    // Clamp
    if (speed >  100) speed =  100;
    if (speed < -100) speed = -100;
    return static_cast<int16_t>(speed * scale / 100);
}

void UartMotorDriver::drive(int left_speed, int right_speed)
{
    if (!healthy()) {
        if (!drive_refusal_reported_) {
            fprintf(stderr,
                    "[UartMotorDriver] refusing drive command after motor I/O failure\n");
            drive_refusal_reported_ = true;
        }
        return;
    }
    if (!cmd_set_speeds(to_rpm(left_speed, speed_scale_),
                        to_rpm(right_speed, speed_scale_))) {
        fprintf(stderr,
                "[UartMotorDriver] FATAL: SET speed ACK failed; applying BRAKE+RESET and disabling drive\n");
        emergency_stop();
        command_healthy_ = false;
    }
}

void UartMotorDriver::brake()
{
    if (!healthy()) return;
    const bool m1_ok = cmd_brake(0);
    const bool m2_ok = cmd_brake(1);
    if (!m1_ok || !m2_ok) {
        fprintf(stderr,
                "[UartMotorDriver] FATAL: BRAKE not acknowledged m1=%d m2=%d; applying BRAKE+RESET and disabling drive\n",
                m1_ok ? 1 : 0, m2_ok ? 1 : 0);
        emergency_stop();
        command_healthy_ = false;
    }
}

void UartMotorDriver::standby()
{
    if (fd_ < 0 || !command_healthy_) return;

    bool stopped = false;
    if (paired_io_) {
        stopped = cmd_stop_both();
    } else {
        const bool m1_ok = cmd_stop(0);
        const bool m2_ok = cmd_stop(1);
        stopped = m1_ok && m2_ok;
    }
    if (!stopped) {
        fprintf(stderr,
                "[UartMotorDriver] FATAL: STOP not acknowledged; applying BRAKE+RESET and disabling drive\n");
        emergency_stop();
        command_healthy_ = false;
    }
}

bool UartMotorDriver::healthy() const
{
    return fd_ >= 0 && command_healthy_;
}

void UartMotorDriver::begin_io_trace()
{
    io_trace_ = MotorIoTrace{};
    io_trace_enabled_ = true;
}

MotorIoTrace UartMotorDriver::end_io_trace()
{
    io_trace_enabled_ = false;
    return io_trace_;
}
