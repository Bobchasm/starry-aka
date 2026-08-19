#include "perf/hardware_bench.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/select.h>
#include <sys/syscall.h>
#include <termios.h>
#include <unistd.h>

#include "arm/arm_controller.hpp"
#include "arm/zp10s_arm_driver.hpp"
#include "capture/uvc_capture.hpp"
#include "logger.hpp"
#include "perf/timing.hpp"

namespace {

struct CommonOptions {
    int warmup = 5;
    int repeat = 50;
    std::string csv_path;
};

bool parse_nonnegative_int(const char* text, int* value)
{
    if (!text || !*text) return false;
    char* end = nullptr;
    long parsed = strtol(text, &end, 10);
    if (*end != '\0' || parsed < 0 || parsed > 100000000L) return false;
    *value = (int)parsed;
    return true;
}

bool parse_int(const char* text, int* value)
{
    if (!text || !*text) return false;
    char* end = nullptr;
    long parsed = strtol(text, &end, 10);
    if (*end != '\0' || parsed < -100000000L || parsed > 100000000L) return false;
    *value = (int)parsed;
    return true;
}

bool parse_common_options(int argc, char** argv, CommonOptions* options)
{
    for (int i = 0; i < argc; i++) {
        const char* arg = argv[i];
        if (strcmp(arg, "--warmup") == 0 || strcmp(arg, "--repeat") == 0) {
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
            if (strcmp(arg, "--warmup") == 0) options->warmup = value;
            else options->repeat = value;
        } else if (strcmp(arg, "--csv") == 0) {
            if (++i >= argc || argv[i][0] == '\0') {
                LOGE("--csv requires a file path");
                return false;
            }
            options->csv_path = argv[i];
        } else {
            return false;
        }
    }
    return true;
}

struct UvcBenchOptions {
    CommonOptions common;
    int timeout_ms = 500;
};

struct UvcBenchSample {
    int iteration = 0;
    bool success = false;
    int frame_bytes = 0;
    int64_t wait_frame_us = 0;
    int64_t frame_interval_us = 0;
};

bool parse_uvc_options(int argc, char** argv, UvcBenchOptions* options)
{
    for (int i = 0; i < argc; i++) {
        const char* arg = argv[i];
        if (strcmp(arg, "--timeout-ms") == 0) {
            if (++i >= argc) {
                LOGE("--timeout-ms requires an integer value");
                return false;
            }
            if (!parse_nonnegative_int(argv[i], &options->timeout_ms) || options->timeout_ms == 0) {
                LOGE("Invalid value for --timeout-ms: %s", argv[i]);
                return false;
            }
        } else if (strcmp(arg, "--warmup") == 0 || strcmp(arg, "--repeat") == 0) {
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
            if (strcmp(arg, "--warmup") == 0) options->common.warmup = value;
            else options->common.repeat = value;
        } else if (strcmp(arg, "--csv") == 0) {
            if (++i >= argc || argv[i][0] == '\0') {
                LOGE("--csv requires a file path");
                return false;
            }
            options->common.csv_path = argv[i];
        } else {
            LOGE("Unknown bench-uvc option: %s", arg);
            return false;
        }
    }
    return true;
}

void print_uvc_usage(const char* prog)
{
    LOGI("  %s bench-uvc [uvc_index] [--warmup N] [--repeat N] [--timeout-ms N] [--csv PATH]", prog);
}

bool write_uvc_csv(const char* path, const std::vector<UvcBenchSample>& samples)
{
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "iteration,success,frame_bytes,wait_frame_us,frame_interval_us\n");
    for (const auto& s : samples) {
        fprintf(f, "%d,%d,%d,%lld,%lld\n",
                s.iteration, s.success ? 1 : 0, s.frame_bytes,
                (long long)s.wait_frame_us, (long long)s.frame_interval_us);
    }
    return fclose(f) == 0;
}

void print_uvc_summary(const std::vector<UvcBenchSample>& samples)
{
    std::vector<int64_t> waits;
    std::vector<int64_t> intervals;
    waits.reserve(samples.size());
    intervals.reserve(samples.size());
    int success = 0;
    for (const auto& s : samples) {
        if (!s.success) continue;
        success++;
        waits.push_back(s.wait_frame_us);
        if (s.frame_interval_us > 0) intervals.push_back(s.frame_interval_us);
    }
    printf("BENCH_UVC_SUMMARY total=%zu success=%d failed=%zu\n",
           samples.size(), success, samples.size() - success);
    perf::print_latency_stats("uvc_wait_frame", waits);
    perf::print_latency_stats("uvc_frame_interval", intervals);
}

int count_uvc_success(const std::vector<UvcBenchSample>& samples)
{
    int success = 0;
    for (const auto& s : samples) {
        if (s.success) success++;
    }
    return success;
}

// Motor raw UART helpers live here so the benchmark path stays independent from
// the ad-hoc test-motor sequence in tennis.cpp.
namespace raw_uart {

static uint8_t calc_chk(uint8_t cmd, uint8_t len, const uint8_t* p)
{
    uint8_t c = cmd ^ len;
    for (uint8_t i = 0; i < len; i++) c ^= p[i];
    return c;
}

static bool open_port(const char* dev, int& fd)
{
    fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return false;
    struct termios tty{};
    tcgetattr(fd, &tty);
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8 | CLOCAL | CREAD;
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK |
                     ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;
    tty.c_lflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    tcflush(fd, TCIOFLUSH);
    tcsetattr(fd, TCSANOW, &tty);
    return true;
}

static bool read_byte(int fd, uint8_t& b, int timeout_ms)
{
    fd_set fds;
    FD_ZERO(&fds);
    FD_SET(fd, &fds);
    struct timeval tv = { timeout_ms / 1000, (timeout_ms % 1000) * 1000 };
    if (select(fd + 1, &fds, nullptr, nullptr, &tv) <= 0) return false;
    return read(fd, &b, 1) == 1;
}

static void send_frame(int fd, uint8_t cmd, const uint8_t* payload = nullptr, uint8_t len = 0)
{
    uint8_t buf[64];
    buf[0] = 0xAA;
    buf[1] = 0x55;
    buf[2] = cmd;
    buf[3] = len;
    if (len && payload) memcpy(&buf[4], payload, len);
    buf[4 + len] = calc_chk(cmd, len, payload ? payload : (const uint8_t*)"");
    (void)write(fd, buf, 5 + len);
}

static bool recv_frame(int fd, uint8_t& cmd_out, uint8_t* payload_out, uint8_t& len_out,
                       int timeout_ms = 500)
{
    int deadline = timeout_ms;
    while (deadline > 0) {
        uint8_t b;
        if (!read_byte(fd, b, 20)) {
            deadline -= 20;
            continue;
        }
        if (b != 0xAA) continue;
        if (!read_byte(fd, b, 50)) return false;
        if (b == 0x55) break;
    }
    if (deadline <= 0) return false;

    uint8_t cmd = 0;
    uint8_t len = 0;
    if (!read_byte(fd, cmd, 100)) return false;
    if (!read_byte(fd, len, 100)) return false;
    uint8_t payload[32]{};
    for (uint8_t i = 0; i < len && i < 32; i++) {
        if (!read_byte(fd, payload[i], 100)) return false;
    }
    uint8_t chk = 0;
    if (!read_byte(fd, chk, 100)) return false;
    if (calc_chk(cmd, len, payload) != chk) return false;

    cmd_out = cmd;
    len_out = len;
    if (payload_out) memcpy(payload_out, payload, len);
    return true;
}

static bool do_cmd(int fd, uint8_t cmd, const uint8_t* payload, uint8_t len,
                   int timeout_ms, int64_t* roundtrip_us)
{
    int64_t t0 = perf::monotonic_us();
    send_frame(fd, cmd, payload, len);
    uint8_t rcmd = 0, rlen = 0, rbuf[32]{};
    bool ok = recv_frame(fd, rcmd, rbuf, rlen, timeout_ms);
    int64_t t1 = perf::monotonic_us();
    if (roundtrip_us) *roundtrip_us = t1 - t0;
    return ok && rcmd == 0x80;
}

} // namespace raw_uart

struct MotorBenchOptions {
    CommonOptions common;
    int left_rpm = 200;
    int right_rpm = 200;
    int dwell_ms = 50;
    int timeout_ms = 500;
    // -1 keeps the process's inherited policy unchanged. 0 explicitly selects
    // SCHED_OTHER; 1..99 selects SCHED_RR with that priority.
    int sched_priority = -1;
};

struct MotorBenchSample {
    int iteration = 0;
    bool success = false;
    int left_rpm = 0;
    int right_rpm = 0;
    int64_t init_us = 0;
    int64_t config_us = 0;
    int64_t set_m1_us = 0;
    int64_t set_m2_us = 0;
    int64_t stop_m1_us = 0;
    int64_t stop_m2_us = 0;
    int64_t cycle_us = 0;
    int sched_policy = SCHED_OTHER;
    int sched_priority = 0;
};

bool parse_motor_options(int argc, char** argv, MotorBenchOptions* options)
{
    for (int i = 0; i < argc; i++) {
        const char* arg = argv[i];
        if (strcmp(arg, "--left-rpm") == 0 || strcmp(arg, "--right-rpm") == 0) {
            if (++i >= argc) {
                LOGE("%s requires an integer value", arg);
                return false;
            }
            int value = 0;
            if (!parse_int(argv[i], &value)) {
                LOGE("Invalid value for %s: %s", arg, argv[i]);
                return false;
            }
            if (strcmp(arg, "--left-rpm") == 0) options->left_rpm = value;
            else options->right_rpm = value;
        } else if (strcmp(arg, "--dwell-ms") == 0 || strcmp(arg, "--timeout-ms") == 0) {
            if (++i >= argc) {
                LOGE("%s requires an integer value", arg);
                return false;
            }
            int value = 0;
            if (!parse_nonnegative_int(argv[i], &value)) {
                LOGE("Invalid value for %s: %s", arg, argv[i]);
                return false;
            }
            if (strcmp(arg, "--dwell-ms") == 0) options->dwell_ms = value;
            else options->timeout_ms = value;
        } else if (strcmp(arg, "--sched-priority") == 0) {
            if (++i >= argc) {
                LOGE("--sched-priority requires an integer value");
                return false;
            }
            int value = 0;
            if (!parse_nonnegative_int(argv[i], &value) || value > 99) {
                LOGE("Invalid value for --sched-priority: %s (expected 0..99)", argv[i]);
                return false;
            }
            options->sched_priority = value;
        } else if (strcmp(arg, "--warmup") == 0 || strcmp(arg, "--repeat") == 0) {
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
            if (strcmp(arg, "--warmup") == 0) options->common.warmup = value;
            else options->common.repeat = value;
        } else if (strcmp(arg, "--csv") == 0) {
            if (++i >= argc || argv[i][0] == '\0') {
                LOGE("--csv requires a file path");
                return false;
            }
            options->common.csv_path = argv[i];
        } else {
            LOGE("Unknown bench-motor option: %s", arg);
            return false;
        }
    }
    return true;
}

void print_motor_usage(const char* prog)
{
    LOGI("  %s bench-motor <uart_dev> [--left-rpm N] [--right-rpm N] [--dwell-ms N] [--sched-priority 0..99] [--warmup N] [--repeat N] [--csv PATH]", prog);
}

bool write_motor_csv(const char* path, const std::vector<MotorBenchSample>& samples)
{
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "iteration,success,left_rpm,right_rpm,init_us,config_us,set_m1_us,set_m2_us,stop_m1_us,stop_m2_us,cycle_us,sched_policy,sched_priority\n");
    for (const auto& s : samples) {
        fprintf(f, "%d,%d,%d,%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%d,%d\n",
                s.iteration, s.success ? 1 : 0, s.left_rpm, s.right_rpm,
                (long long)s.init_us, (long long)s.config_us,
                (long long)s.set_m1_us, (long long)s.set_m2_us,
                (long long)s.stop_m1_us, (long long)s.stop_m2_us,
                (long long)s.cycle_us, s.sched_policy, s.sched_priority);
    }
    return fclose(f) == 0;
}

void print_motor_summary(const std::vector<MotorBenchSample>& samples)
{
    std::vector<int64_t> init_v, cfg_v, set1_v, set2_v, stop1_v, stop2_v, cycle_v;
    int success = 0;
    for (const auto& s : samples) {
        if (!s.success) continue;
        success++;
        init_v.push_back(s.init_us);
        cfg_v.push_back(s.config_us);
        set1_v.push_back(s.set_m1_us);
        set2_v.push_back(s.set_m2_us);
        stop1_v.push_back(s.stop_m1_us);
        stop2_v.push_back(s.stop_m2_us);
        cycle_v.push_back(s.cycle_us);
    }
    printf("BENCH_MOTOR_SUMMARY total=%zu success=%d failed=%zu\n",
           samples.size(), success, samples.size() - success);
    perf::print_latency_stats("motor_init_ack", init_v);
    perf::print_latency_stats("motor_config_ack", cfg_v);
    perf::print_latency_stats("motor_set_m1_ack", set1_v);
    perf::print_latency_stats("motor_set_m2_ack", set2_v);
    perf::print_latency_stats("motor_stop_m1_ack", stop1_v);
    perf::print_latency_stats("motor_stop_m2_ack", stop2_v);
    perf::print_latency_stats("motor_cycle", cycle_v);
}

int count_motor_success(const std::vector<MotorBenchSample>& samples)
{
    int success = 0;
    for (const auto& s : samples) {
        if (s.success) success++;
    }
    return success;
}

struct ArmBenchOptions {
    CommonOptions common;
};

struct ArmBenchSample {
    int iteration = 0;
    bool success = false;
    int64_t connect_us = 0;
    int64_t action_us = 0;
    int64_t total_us = 0;
};

bool parse_arm_options(int argc, char** argv, ArmBenchOptions* options)
{
    if (!parse_common_options(argc, argv, &options->common)) {
        LOGE("Unknown bench-arm option");
        return false;
    }
    return true;
}

void print_arm_usage(const char* prog)
{
    LOGI("  %s bench-arm <arm_uart_dev> [origin|carry|search|pick|fast_pick|put|open_gripper|close_gripper] [--warmup N] [--repeat N] [--csv PATH]", prog);
}

bool run_arm_bench_action(ArmController& arm, const char* action)
{
    if (strcmp(action, "fast_pick") == 0) {
        return arm.pick_preopened();
    }
    return arm.execute_action_sequence(action);
}

bool write_arm_csv(const char* path, const std::vector<ArmBenchSample>& samples)
{
    FILE* f = fopen(path, "wb");
    if (!f) return false;
    fprintf(f, "iteration,success,connect_us,action_us,total_us\n");
    for (const auto& s : samples) {
        fprintf(f, "%d,%d,%lld,%lld,%lld\n",
                s.iteration, s.success ? 1 : 0,
                (long long)s.connect_us, (long long)s.action_us, (long long)s.total_us);
    }
    return fclose(f) == 0;
}

void print_arm_summary(const std::vector<ArmBenchSample>& samples)
{
    std::vector<int64_t> connect_v, action_v, total_v;
    int success = 0;
    for (const auto& s : samples) {
        if (!s.success) continue;
        success++;
        connect_v.push_back(s.connect_us);
        action_v.push_back(s.action_us);
        total_v.push_back(s.total_us);
    }
    printf("BENCH_ARM_SUMMARY total=%zu success=%d failed=%zu\n",
           samples.size(), success, samples.size() - success);
    perf::print_latency_stats("arm_connect", connect_v);
    perf::print_latency_stats("arm_action", action_v);
    perf::print_latency_stats("arm_total", total_v);
}

int count_arm_success(const std::vector<ArmBenchSample>& samples)
{
    int success = 0;
    for (const auto& s : samples) {
        if (s.success) success++;
    }
    return success;
}

} // namespace

bool set_current_scheduler_priority(int requested_priority)
{
    if (requested_priority < 0 || requested_priority > 99) return false;

    const int requested_policy = requested_priority == 0 ? SCHED_OTHER : SCHED_RR;
    struct sched_param param{};
    param.sched_priority = requested_priority;
    errno = 0;
    if (syscall(SYS_sched_setscheduler, 0, requested_policy, &param) != 0) {
        LOGE("sched_setscheduler(policy=%d priority=%d) failed: %s",
             requested_policy, requested_priority, strerror(errno));
        return false;
    }
    return true;
}

bool configure_current_scheduler(int requested_priority,
                                 int* observed_policy,
                                 int* observed_priority)
{
    if (requested_priority >= 0 &&
        !set_current_scheduler_priority(requested_priority)) return false;

    errno = 0;
    long policy = syscall(SYS_sched_getscheduler, 0);
    struct sched_param param{};
    if (policy < 0 || syscall(SYS_sched_getparam, 0, &param) != 0) {
        LOGE("scheduler readback failed: %s", strerror(errno));
        return false;
    }
    if (requested_priority >= 0) {
        const int requested_policy = requested_priority == 0 ? SCHED_OTHER : SCHED_RR;
        if (policy != requested_policy || param.sched_priority != requested_priority) {
            LOGE("scheduler readback mismatch: requested=(%d,%d) observed=(%ld,%d)",
                 requested_policy, requested_priority, policy, param.sched_priority);
            return false;
        }
    }

    *observed_policy = (int)policy;
    *observed_priority = param.sched_priority;
    return true;
}

int cmd_bench_uvc(const char* prog, int uvc_index, int option_argc, char** option_argv)
{
    UvcBenchOptions options;
    if (!parse_uvc_options(option_argc, option_argv, &options)) {
        print_uvc_usage(prog);
        return 1;
    }

    UvcCapture cap;
    if (cap.open(uvc_index, 640, 480, 30) != 0) {
        LOGE("Failed to open UVC device %d", uvc_index);
        return 1;
    }

    std::vector<uint8_t> frame(1 << 20);
    std::vector<UvcBenchSample> samples;
    samples.reserve(options.common.repeat);

    const int total_iterations = options.common.warmup + options.common.repeat;
    int64_t prev_frame_done_us = 0;
    for (int i = 0; i < total_iterations; i++) {
        UvcBenchSample sample;
        bool measured = i >= options.common.warmup;
        sample.iteration = measured ? (i - options.common.warmup + 1) : 0;

        int64_t t0 = perf::monotonic_us();
        int frame_bytes = cap.getFrame(frame.data(), frame.size(), options.timeout_ms);
        int64_t t1 = perf::monotonic_us();
        sample.success = frame_bytes > 0;
        sample.frame_bytes = frame_bytes > 0 ? frame_bytes : 0;
        sample.wait_frame_us = t1 - t0;
        sample.frame_interval_us = prev_frame_done_us > 0 ? (t1 - prev_frame_done_us) : 0;
        prev_frame_done_us = t1;

        if (measured) samples.push_back(sample);
    }

    print_uvc_summary(samples);
    int success_count = count_uvc_success(samples);
    if (!options.common.csv_path.empty()) {
        if (write_uvc_csv(options.common.csv_path.c_str(), samples)) {
            LOGI("Wrote UVC benchmark CSV: %s", options.common.csv_path.c_str());
        } else {
            LOGE("Failed to write UVC benchmark CSV: %s", options.common.csv_path.c_str());
            return 1;
        }
    }
    return success_count == (int)samples.size() ? 0 : 1;
}

int cmd_bench_motor(const char* prog, const char* uart_dev, int option_argc, char** option_argv)
{
    MotorBenchOptions options;
    if (!parse_motor_options(option_argc, option_argv, &options)) {
        print_motor_usage(prog);
        return 1;
    }

    int sched_policy = SCHED_OTHER;
    int sched_priority = 0;
    if (!configure_current_scheduler(options.sched_priority, &sched_policy, &sched_priority)) {
        return 1;
    }
    printf("BENCH_MOTOR_SCHED requested_priority=%d policy=%d priority=%d verified=1\n",
           options.sched_priority, sched_policy, sched_priority);

    int fd = -1;
    if (!raw_uart::open_port(uart_dev, fd)) {
        LOGE("Failed to open motor UART: %s", uart_dev);
        return 1;
    }
    usleep(100000);
    tcflush(fd, TCIOFLUSH);

    std::vector<MotorBenchSample> samples;
    samples.reserve(options.common.repeat);
    const int total_iterations = options.common.warmup + options.common.repeat;

    for (int i = 0; i < total_iterations; i++) {
        MotorBenchSample sample;
        bool measured = i >= options.common.warmup;
        sample.iteration = measured ? (i - options.common.warmup + 1) : 0;
        sample.left_rpm = options.left_rpm;
        sample.right_rpm = options.right_rpm;
        sample.sched_policy = sched_policy;
        sample.sched_priority = sched_priority;

        int64_t cycle_start = perf::monotonic_us();

        bool ok = raw_uart::do_cmd(fd, 0x01, nullptr, 0, options.timeout_ms, &sample.init_us);

        uint8_t cfg[4] = {0x12, 0x48, 0x4E, 0x20};
        ok = raw_uart::do_cmd(fd, 0x02, cfg, 4, options.timeout_ms, &sample.config_us) && ok;

        uint8_t p1[3] = {
            0x00,
            (uint8_t)((uint16_t)(int16_t)options.left_rpm >> 8),
            (uint8_t)((uint16_t)(int16_t)options.left_rpm & 0xFF),
        };
        uint8_t p2[3] = {
            0x01,
            (uint8_t)((uint16_t)(int16_t)options.right_rpm >> 8),
            (uint8_t)((uint16_t)(int16_t)options.right_rpm & 0xFF),
        };
        ok = raw_uart::do_cmd(fd, 0x10, p1, 3, options.timeout_ms, &sample.set_m1_us) && ok;
        ok = raw_uart::do_cmd(fd, 0x10, p2, 3, options.timeout_ms, &sample.set_m2_us) && ok;

        if (options.dwell_ms > 0) usleep(options.dwell_ms * 1000);

        static const uint8_t stop_m1[1] = {0x00};
        static const uint8_t stop_m2[1] = {0x01};
        ok = raw_uart::do_cmd(fd, 0x11, stop_m1, 1, options.timeout_ms, &sample.stop_m1_us) && ok;
        ok = raw_uart::do_cmd(fd, 0x11, stop_m2, 1, options.timeout_ms, &sample.stop_m2_us) && ok;

        sample.cycle_us = perf::monotonic_us() - cycle_start;
        sample.success = ok;
        if (measured) samples.push_back(sample);
    }

    close(fd);

    print_motor_summary(samples);
    int success_count = count_motor_success(samples);
    if (!options.common.csv_path.empty()) {
        if (write_motor_csv(options.common.csv_path.c_str(), samples)) {
            LOGI("Wrote motor benchmark CSV: %s", options.common.csv_path.c_str());
        } else {
            LOGE("Failed to write motor benchmark CSV: %s", options.common.csv_path.c_str());
            return 1;
        }
    }
    return success_count == (int)samples.size() ? 0 : 1;
}

int cmd_bench_arm(const char* prog, const char* arm_dev, const char* action,
                  int option_argc, char** option_argv)
{
    ArmBenchOptions options;
    if (!parse_arm_options(option_argc, option_argv, &options)) {
        print_arm_usage(prog);
        return 1;
    }

    std::vector<ArmBenchSample> samples;
    samples.reserve(options.common.repeat);
    const int total_iterations = options.common.warmup + options.common.repeat;

    for (int i = 0; i < total_iterations; i++) {
        ArmBenchSample sample;
        bool measured = i >= options.common.warmup;
        sample.iteration = measured ? (i - options.common.warmup + 1) : 0;

        Zp10sArmDriver arm_driver(arm_dev);
        ArmController arm(&arm_driver);

        int64_t t0 = perf::monotonic_us();
        int64_t c0 = perf::monotonic_us();
        bool ok = arm.connect();
        int64_t c1 = perf::monotonic_us();
        sample.connect_us = c1 - c0;
        // Prepare outside action_us so fast_pick measures the in-loop saving.
        if (ok && strcmp(action, "fast_pick") == 0) {
            ok = arm.move_search();
        }
        if (ok) {
            int64_t a0 = perf::monotonic_us();
            ok = run_arm_bench_action(arm, action);
            int64_t a1 = perf::monotonic_us();
            sample.action_us = a1 - a0;
        }
        arm.disconnect();
        sample.total_us = perf::monotonic_us() - t0;
        sample.success = ok;

        if (measured) samples.push_back(sample);
    }

    print_arm_summary(samples);
    int success_count = count_arm_success(samples);
    if (!options.common.csv_path.empty()) {
        if (write_arm_csv(options.common.csv_path.c_str(), samples)) {
            LOGI("Wrote arm benchmark CSV: %s", options.common.csv_path.c_str());
        } else {
            LOGE("Failed to write arm benchmark CSV: %s", options.common.csv_path.c_str());
            return 1;
        }
    }
    return success_count == (int)samples.size() ? 0 : 1;
}
