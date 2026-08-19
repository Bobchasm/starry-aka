#ifndef ARM_CONTROLLER_HPP
#define ARM_CONTROLLER_HPP

#include "arm_driver.hpp"

#include <map>
#include <string>
#include <vector>

enum class ArmStepType {
    Joint,
    Gripper,
    Delay,
};

struct ArmStep {
    ArmStepType type;
    std::vector<float> positions;
    float position;
    int duration_ms;
};

class ArmController {
public:
    explicit ArmController(ArmDriver* driver);

    bool connect();
    void disconnect();
    bool is_connected() const;

    bool execute_action_sequence(const std::string& action_name);
    bool move_origin();
    bool move_carry();
    bool move_search();
    bool pick();
    bool pick_preopened();
    bool put();
    bool open_gripper();
    bool close_gripper();

private:
    void load_default_sequences();
    bool execute_step(const ArmStep& step);

private:
    ArmDriver* driver_;
    std::map<std::string, std::vector<ArmStep>> sequences_;
    std::vector<float> current_positions_;
    bool gripper_preopened_ = false;
};

#endif // ARM_CONTROLLER_HPP
