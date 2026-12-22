#pragma once
#include <cstdint>

namespace control {
// SDK adapter is invoked only from the controller's SDK-owning thread.
struct JointSdk {
    virtual ~JointSdk() {}
    virtual bool clear_batch() = 0;
    virtual bool set_limits(int arm, int speed_percent, int acceleration_percent) = 0;
    virtual bool set_position_mode(int arm) = 0;
    virtual bool set_joint_degrees(int arm, const double values[7]) = 0;
    virtual bool send_batch() = 0;
};
struct JointLimits {
    double lower_rad[2][7];
    double upper_rad[2][7];
    double max_velocity_rad_s[2][7];
    int speed_percent, acceleration_percent;
    bool valid() const;
};
enum class Submit { Accepted, Busy, RejectedBeforeSend, OutcomeUnknown };
class ControlExecutor {
public:
    ControlExecutor(JointSdk& sdk, const JointLimits& limits);
    bool valid() const { return valid_; }
    Submit configure_speed();
    Submit enter_position();
    // The caller supplies a fresh measured position to initialise velocity
    // checks; subsequent checks use the last accepted target and monotonic time.
    bool initialise(const double actual[2][7], std::uint64_t now_ms);
    bool validate(const double target[2][7], std::uint64_t now_ms) const;
    Submit send(const double target[2][7], std::uint64_t now_ms);
private:
    JointSdk& sdk_;
    JointLimits limits_;
    bool valid_, has_previous_;
    double previous_[2][7];
    std::uint64_t previous_ms_;
};
} // namespace control
