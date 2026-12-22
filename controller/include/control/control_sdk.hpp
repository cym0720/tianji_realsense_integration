#pragma once
#include "control_executor.hpp"
namespace control {
// This wrapper must only be used by the existing shared SDK owner thread.
class SdkJointOps : public JointSdk {
public:
    bool clear_batch();
    bool set_limits(int arm, int speed_percent, int acceleration_percent);
    bool set_position_mode(int arm);
    bool set_joint_degrees(int arm, const double values[7]);
    bool send_batch();
};
} // namespace control
