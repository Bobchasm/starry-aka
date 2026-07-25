#ifndef ZP10S_ARM_DRIVER_HPP
#define ZP10S_ARM_DRIVER_HPP

#include "arm_driver.hpp"

#include <string>

class Zp10sArmDriver : public ArmDriver {
public:
    explicit Zp10sArmDriver(const std::string& uart_dev = "/dev/ttyS3",
                            int baudrate = 115200);
    ~Zp10sArmDriver() override;

    bool connect() override;
    void disconnect() override;
    bool is_connected() const override;

    bool move_to_joint_positions(const std::vector<float>& positions,
                                 int duration_ms = 1000) override;
    bool set_angle(int servo_id, float angle, int duration_ms = 1000) override;
    void stop() override;

private:
    bool configure_uart();
    int angle_to_pulse(float angle) const;
    bool write_command(const std::string& cmd);

private:
    std::string uart_dev_;
    int baudrate_;
    int fd_;
};

#endif // ZP10S_ARM_DRIVER_HPP
