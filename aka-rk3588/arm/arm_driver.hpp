#ifndef ARM_DRIVER_HPP
#define ARM_DRIVER_HPP

#include <vector>

class ArmDriver {
public:
    virtual ~ArmDriver() = default;

    virtual bool connect() = 0;
    virtual void disconnect() = 0;
    virtual bool is_connected() const = 0;

    virtual bool move_to_joint_positions(const std::vector<float>& positions,
                                         int duration_ms = 1000) = 0;
    virtual bool set_angle(int servo_id, float angle, int duration_ms = 1000) = 0;
    virtual void stop() = 0;
};

#endif // ARM_DRIVER_HPP
