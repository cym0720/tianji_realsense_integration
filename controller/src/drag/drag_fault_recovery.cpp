#include "drag_fault_recovery.hpp"
namespace drag_svc {
DragFaultRecovery::DragFaultRecovery() : state_(BLOCKED), arm_(-1), stable_since_(0), deadline_(0), last_ms_(0), samples_(0), serial_() { serial_[0]=serial_[1]=-1; }
void DragFaultRecovery::begin(int arm, bool mode_entry_failed, bool marker_owned) {
    arm_ = arm; stable_since_ = deadline_ = last_ms_ = 0; samples_ = 0; serial_[0]=serial_[1]=-1;
    state_ = (arm >= 0 && arm < 2 && mode_entry_failed && marker_owned) ? OBSERVING : BLOCKED;
}
DragFaultRecovery::State DragFaultRecovery::observe(std::uint64_t now, const RecoveryObservation (&arms)[2]) {
    if (state_ != OBSERVING && state_ != VERIFYING) return state_;
    if (last_ms_ && now <= last_ms_) { stable_since_ = 0; samples_ = 0; return state_; }
    last_ms_ = now;
    if (state_ == VERIFYING && now >= deadline_) return state_ = FAILED;
    for (int i=0; i<2; ++i) {
        const RecoveryObservation& a = arms[i];
        int delta = serial_[i] < 0 ? 1 : (a.serial - serial_[i] + 1000000) % 1000000;
        const bool healthy_other = i == arm_ || (a.error == 0 && a.mode == 0);
        const bool expected_target = i != arm_ || (state_ == OBSERVING ? (a.error == 6 && a.mode == 100) : (a.error == 0 && a.mode == 0));
        if (!a.fresh || !a.advancing || a.serial < 0 || a.serial >= 1000000 || delta <= 0 || delta >= 500000 || !a.button_released || !a.stationary || !a.queue_drained || !healthy_other || !expected_target) {
            stable_since_ = 0; samples_ = 0; serial_[0]=serial_[1]=-1; return state_;
        }
    }
    serial_[0]=arms[0].serial; serial_[1]=arms[1].serial;
    if (!samples_) stable_since_ = now;
    ++samples_;
    if (samples_ >= 5 && now - stable_since_ >= 500) state_ = state_ == OBSERVING ? READY_TO_RESET : RECOVERED;
    return state_;
}
bool DragFaultRecovery::reset_sent(bool submitted, std::uint64_t now) {
    if (state_ != READY_TO_RESET) return false;
    state_ = submitted ? VERIFYING : FAILED; deadline_ = now + 6000;
    stable_since_ = 0; samples_ = 0; last_ms_ = 0; serial_[0]=serial_[1]=-1;
    return submitted;
}
}
