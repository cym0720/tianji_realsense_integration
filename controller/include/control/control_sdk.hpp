#pragma once
#include "control_executor.hpp"
#include <utility>
namespace control {
// This wrapper must only be used by the existing shared SDK owner thread.
class SdkJointOps : public JointSdk {
public:
    explicit SdkJointOps(WriteFence fence) : fence_(std::move(fence)) {}
    bool clear_batch();
    bool set_limits(int arm, int speed_percent, int acceleration_percent);
    bool set_position_mode(int arm);
    bool set_joint_degrees(int arm, const double values[7]);
    bool send_batch() override { return submit_batch() == Submit::Accepted; }
    Submit submit_batch() override;
private:
    WriteFence fence_;
};
} // namespace control
