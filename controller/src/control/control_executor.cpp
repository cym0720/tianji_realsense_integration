#include "control_executor.hpp"
#include <cmath>
#include <cstring>
namespace control {
namespace { const double RAD_TO_DEG=180.0/3.14159265358979323846; }
bool JointLimits::valid() const {
    if (speed_percent<1 || speed_percent>100 || acceleration_percent<1 || acceleration_percent>100) return false;
    for(int a=0;a<2;++a) for(int j=0;j<7;++j)
        if (!std::isfinite(lower_rad[a][j]) || !std::isfinite(upper_rad[a][j]) || !std::isfinite(max_velocity_rad_s[a][j]) || lower_rad[a][j]>=upper_rad[a][j] || max_velocity_rad_s[a][j]<=0) return false;
    return true;
}
ControlExecutor::ControlExecutor(JointSdk& sdk,const JointLimits& limits)
    : sdk_(sdk),limits_(limits),valid_(limits.valid()),has_previous_(false),previous_(),previous_ms_(0) {}
Submit ControlExecutor::configure_speed() {
    if (!valid_) return Submit::RejectedBeforeSend;
    if (!sdk_.clear_batch()) return Submit::Busy;
    if (!sdk_.set_limits(0,limits_.speed_percent,limits_.acceleration_percent) || !sdk_.set_limits(1,limits_.speed_percent,limits_.acceleration_percent)) return Submit::RejectedBeforeSend;
    return sdk_.send_batch()?Submit::Accepted:Submit::OutcomeUnknown;
}
Submit ControlExecutor::enter_position() {
    if (!valid_) return Submit::RejectedBeforeSend;
    if (!sdk_.clear_batch()) return Submit::Busy;
    if (!sdk_.set_position_mode(0) || !sdk_.set_position_mode(1)) return Submit::RejectedBeforeSend;
    return sdk_.send_batch()?Submit::Accepted:Submit::OutcomeUnknown;
}
bool ControlExecutor::initialise(const double actual[2][7],std::uint64_t now) {
    if (!valid_) return false;
    for(int a=0;a<2;++a) for(int j=0;j<7;++j)
        if (!std::isfinite(actual[a][j]) || actual[a][j]<limits_.lower_rad[a][j] || actual[a][j]>limits_.upper_rad[a][j]) return false;
    std::memcpy(previous_,actual,sizeof(previous_)); previous_ms_=now; has_previous_=true; return true;
}
bool ControlExecutor::validate(const double target[2][7],std::uint64_t now,TargetViolation* violation) const {
    TargetViolation detail;
    if (!valid_ || !has_previous_) detail.reason=TargetViolation::NOT_INITIALIZED;
    else if (now<=previous_ms_) detail.reason=TargetViolation::CLOCK;
    if (detail.reason!=TargetViolation::NONE) {if(violation)*violation=detail;return false;}
    detail.elapsed_ms=now-previous_ms_;
    const double dt=static_cast<double>(detail.elapsed_ms)/1000.0;
    for(int a=0;a<2;++a) for(int j=0;j<7;++j) {
        const double x=target[a][j];
        detail.arm=a; detail.joint=j; detail.target_rad=x; detail.previous_rad=previous_[a][j];
        detail.lower_rad=limits_.lower_rad[a][j]; detail.upper_rad=limits_.upper_rad[a][j];
        detail.max_velocity_rad_s=limits_.max_velocity_rad_s[a][j];
        if(!std::isfinite(x)) detail.reason=TargetViolation::NONFINITE;
        else if(x<detail.lower_rad || x>detail.upper_rad) detail.reason=TargetViolation::POSITION;
        else {
            detail.velocity_rad_s=std::fabs(x-previous_[a][j])/dt;
            if(detail.velocity_rad_s>detail.max_velocity_rad_s) detail.reason=TargetViolation::VELOCITY;
        }
        if(detail.reason!=TargetViolation::NONE) {if(violation)*violation=detail;return false;}
    }
    if(violation)*violation=TargetViolation();
    return true;
}
Submit ControlExecutor::send(const double target[2][7],std::uint64_t now) {
    if (!validate(target,now)) return Submit::RejectedBeforeSend;
    if (!sdk_.clear_batch()) return Submit::Busy;
    double deg[2][7]; for(int a=0;a<2;++a) for(int j=0;j<7;++j) deg[a][j]=target[a][j]*RAD_TO_DEG;
    if (!sdk_.set_joint_degrees(0,deg[0]) || !sdk_.set_joint_degrees(1,deg[1])) return Submit::RejectedBeforeSend;
    if (!sdk_.send_batch()) return Submit::OutcomeUnknown;
    std::memcpy(previous_,target,sizeof(previous_)); previous_ms_=now; return Submit::Accepted;
}
} // namespace control
