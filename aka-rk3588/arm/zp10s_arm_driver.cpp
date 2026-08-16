#include "zp10s_arm_driver.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

Zp10sArmDriver::Zp10sArmDriver(const std::string& uart_dev, int baudrate)
    : uart_dev_(uart_dev), baudrate_(baudrate), fd_(-1)
{
}

Zp10sArmDriver::~Zp10sArmDriver()
{
    disconnect();
}

bool Zp10sArmDriver::connect()
{
    if (fd_ >= 0) return true;

    fd_ = open(uart_dev_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd_ < 0) {
        std::fprintf(stderr, "[Zp10sArmDriver] Failed to open %s\n", uart_dev_.c_str());
        return false;
    }

    if (!configure_uart()) {
        std::fprintf(stderr, "[Zp10sArmDriver] Failed to configure %s\n", uart_dev_.c_str());
        disconnect();
        return false;
    }

    tcflush(fd_, TCIOFLUSH);
    return true;
}

void Zp10sArmDriver::disconnect()
{
    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }
}

bool Zp10sArmDriver::is_connected() const
{
    return fd_ >= 0;
}

bool Zp10sArmDriver::move_to_joint_positions(const std::vector<float>& positions,
                                             int duration_ms)
{
    if (positions.size() < 3) {
        std::fprintf(stderr, "[Zp10sArmDriver] Need 3 joint positions, got %zu\n",
                     positions.size());
        return false;
    }

    bool ok = true;
    for (int servo_id = 0; servo_id < 3; servo_id++) {
        ok = set_angle(servo_id, positions[servo_id], duration_ms) && ok;
    }
    return ok;
}

bool Zp10sArmDriver::set_angle(int servo_id, float angle, int duration_ms)
{
    if (servo_id < 0 || servo_id > 2) {
        std::fprintf(stderr, "[Zp10sArmDriver] Invalid servo id: %d\n", servo_id);
        return false;
    }
    if (!is_connected() && !connect()) return false;

    duration_ms = std::max(0, std::min(9999, duration_ms));
    int pulse = angle_to_pulse(angle);

    char cmd[32];
    std::snprintf(cmd, sizeof(cmd), "#%03dP%04dT%04d!", servo_id, pulse, duration_ms);
    return write_command(cmd);
}

void Zp10sArmDriver::stop()
{
    disconnect();
}

bool Zp10sArmDriver::configure_uart()
{
    struct termios tty;
    std::memset(&tty, 0, sizeof(tty));
    if (tcgetattr(fd_, &tty) != 0) return false;

    if (baudrate_ != 115200) {
        std::fprintf(stderr,
                     "[Zp10sArmDriver] Unsupported baudrate %d, using 115200\n",
                     baudrate_);
    }
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;
    tty.c_lflag = 0;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 5;

    return tcsetattr(fd_, TCSANOW, &tty) == 0;
}

int Zp10sArmDriver::angle_to_pulse(float angle) const
{
    float clamped = std::max(0.0f, std::min(270.0f, angle));
    int pulse = static_cast<int>(500.0f + (clamped / 270.0f) * 2000.0f);
    return std::max(500, std::min(2500, pulse));
}

bool Zp10sArmDriver::write_command(const std::string& cmd)
{
    if (fd_ < 0) return false;

    ssize_t written = write(fd_, cmd.data(), cmd.size());
    if (written != static_cast<ssize_t>(cmd.size())) {
        std::fprintf(stderr, "[Zp10sArmDriver] Short write: %zd/%zu\n",
                     written, cmd.size());
        return false;
    }

    tcdrain(fd_);
    return true;
}
