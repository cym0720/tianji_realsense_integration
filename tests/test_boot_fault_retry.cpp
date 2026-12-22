#include "boot_fault_retry.hpp"

#include <cassert>

using namespace boot_fault_retry;

namespace {
ArmSnapshot healthy_arm() {
    ArmSnapshot arm = {};
    arm.fresh = true;
    arm.mode = 0;
    arm.arm_error = 0;
    for (unsigned int i = 0; i < kServoCount; ++i) arm.servos[i] = ServoReading{true, 0};
    return arm;
}

ArmSnapshot explicit_fault_arm() {
    ArmSnapshot arm = healthy_arm();
    arm.mode = 100;
    arm.arm_error = 2;
    arm.servos[3].code = kAllowedServoFault;
    return arm;
}

Snapshot healthy_snapshot() {
    Snapshot s = {healthy_arm(), healthy_arm()};
    return s;
}
}

int main() {
    Snapshot s = healthy_snapshot();
    Decision d = decide(s, 0);
    assert(d.action == Action::StopSuccess && d.reason == Reason::Healthy);
    assert(d.clear_arm_mask == 0 && d.delay_seconds == 0);

    s.left = explicit_fault_arm();
    d = decide(s, 0);
    assert(d.action == Action::ClearAndRetry && d.reason == Reason::ExplicitServoFault);
    assert(d.clear_arm_mask == kLeftArmMask && d.delay_seconds == 10);
    d = decide(s, 1);
    assert(d.action == Action::ClearAndRetry && d.clear_arm_mask == kLeftArmMask);
    assert(d.delay_seconds == 20);
    d = decide(s, 2);
    assert(d.action == Action::ClearAndRetry && d.delay_seconds == 30);
    d = decide(s, 3);
    assert(d.action == Action::StopExhausted && d.reason == Reason::RetryLimitReached);
    assert(d.clear_arm_mask == 0 && d.delay_seconds == 0);

    s.right = explicit_fault_arm();
    d = decide(s, 0);
    assert(d.action == Action::ClearAndRetry);
    assert(d.clear_arm_mask == (kLeftArmMask | kRightArmMask));

    s = healthy_snapshot();
    s.left = explicit_fault_arm();
    s.left.servos[0].code = 0x1234;
    d = decide(s, 0);
    assert(d.action == Action::StopInvalidSnapshot && d.reason == Reason::MixedOrUnknownFault);
    assert(d.clear_arm_mask == 0);

    s = healthy_snapshot();
    s.left = explicit_fault_arm();
    s.left.servos[0].read_ok = false;
    d = decide(s, 0);
    assert(d.action == Action::StopInvalidSnapshot && d.reason == Reason::ServoReadFailed);

    s = healthy_snapshot();
    s.right.fresh = false;
    d = decide(s, 0);
    assert(d.action == Action::StopInvalidSnapshot && d.reason == Reason::StaleFeedback);

    s = healthy_snapshot();
    s.left = explicit_fault_arm();
    s.left.arm_error = 3;
    d = decide(s, 0);
    assert(d.action == Action::StopInvalidSnapshot && d.reason == Reason::MixedOrUnknownFault);

    s = healthy_snapshot();
    s.right.mode = 42;
    d = decide(s, 0);
    assert(d.action == Action::StopInvalidSnapshot && d.reason == Reason::UnexpectedMode);
}
