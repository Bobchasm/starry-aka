// Host-only pseudo-terminal test for the safety-critical UART ACK policy.
// It emulates the small ESP32 framing protocol and proves that paired SET/STOP
// succeeds with both ACKs, while one missing SET ACK disables future driving.

#include "motor/uart_motor_driver.hpp"

#include <atomic>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

#include <poll.h>
#include <pty.h>
#include <unistd.h>

namespace {

constexpr uint8_t SOF0 = 0xAA;
constexpr uint8_t SOF1 = 0x55;
constexpr uint8_t CMD_SET_SPEED = 0x10;
constexpr uint8_t RSP_ACK = 0x80;

struct FakeController {
    int master_fd = -1;
    bool drop_second_set_ack = false;
    std::atomic<bool> running{true};
    std::thread worker;

    FakeController(int fd, bool drop)
        : master_fd(fd), drop_second_set_ack(drop),
          worker(&FakeController::run, this)
    {
    }

    ~FakeController()
    {
        running = false;
        worker.join();
    }

    void send_ack()
    {
        const uint8_t response[] = {SOF0, SOF1, RSP_ACK, 0, RSP_ACK};
        const ssize_t written = write(master_fd, response, sizeof(response));
        assert(written == static_cast<ssize_t>(sizeof(response)));
    }

    void run()
    {
        std::vector<uint8_t> bytes;
        while (running.load()) {
            struct pollfd pfd{master_fd, POLLIN, 0};
            const int ready = poll(&pfd, 1, 20);
            if (ready <= 0 || !(pfd.revents & POLLIN)) continue;

            uint8_t chunk[128];
            const ssize_t count = read(master_fd, chunk, sizeof(chunk));
            if (count <= 0) continue;
            bytes.insert(bytes.end(), chunk, chunk + count);

            while (bytes.size() >= 5) {
                if (bytes[0] != SOF0 || bytes[1] != SOF1) {
                    bytes.erase(bytes.begin());
                    continue;
                }
                const size_t frame_size = 5 + bytes[3];
                if (bytes.size() < frame_size) break;

                const uint8_t command = bytes[2];
                const uint8_t payload_len = bytes[3];
                const uint8_t motor_id = payload_len > 0 ? bytes[4] : 0xff;
                const bool drop = drop_second_set_ack &&
                                  command == CMD_SET_SPEED && motor_id == 1;
                if (!drop) send_ack();
                bytes.erase(bytes.begin(), bytes.begin() + frame_size);
            }
        }
    }
};

bool expect(bool condition, const char* text)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", text);
    return false;
}

bool run_case(bool drop_second_set_ack)
{
    int master_fd = -1;
    int slave_fd = -1;
    char slave_name[128]{};
    if (openpty(&master_fd, &slave_fd, slave_name, nullptr, nullptr) != 0) {
        std::perror("openpty");
        return false;
    }

    bool ok = true;
    {
        FakeController controller(master_fd, drop_second_set_ack);
        UartMotorDriver driver(slave_name);
        ok &= expect(driver.healthy(), "UART driver must open the pseudo terminal");
        driver.drive(30, 30);
        if (drop_second_set_ack) {
            ok &= expect(!driver.healthy(),
                         "one missing SET ACK must disable the motor driver");
        } else {
            ok &= expect(driver.healthy(),
                         "paired SET must accept two ordered ACKs");
            driver.brake();
            ok &= expect(driver.healthy(),
                         "active BRAKE must receive both wheel ACKs");
            driver.standby();
            ok &= expect(driver.healthy(),
                         "paired STOP must accept two ordered ACKs");
        }
    }

    close(slave_fd);
    close(master_fd);
    return ok;
}

} // namespace

int main()
{
    bool ok = run_case(false);
    ok &= run_case(true);
    if (!ok) return 1;
    std::puts("uart_motor_ack_test: PASS");
    return 0;
}
