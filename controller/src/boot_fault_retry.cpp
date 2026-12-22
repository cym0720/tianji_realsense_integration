#include "boot_fault_retry.hpp"

namespace boot_fault_retry {
namespace {
const unsigned int kRetryDelaysSeconds[] = {10, 20, 30};
const unsigned int kMaxRetries = sizeof(kRetryDelaysSeconds) / sizeof(kRetryDelaysSeconds[0]);

enum class ArmKind { Healthy, ExplicitFault, Invalid };

ArmKind classify_arm(const ArmSnapshot& arm, Reason& reason) {
    if (!arm.fresh) {
        reason = Reason::StaleFeedback;
        return ArmKind::Invalid;
    }
    bool has_allowed_servo_fault = false;
    for (unsigned int i = 0; i < kServoCount; ++i) {
        if (!arm.servos[i].read_ok) {
            reason = Reason::ServoReadFailed;
            return ArmKind::Invalid;
        }
        if (arm.servos[i].code == 0) continue;
        if (arm.servos[i].code != kAllowedServoFault) {
            reason = Reason::MixedOrUnknownFault;
            return ArmKind::Invalid;
        }
        has_allowed_servo_fault = true;
    }

    if (has_allowed_servo_fault && arm.arm_error == 2 && arm.mode == 100)
        return ArmKind::ExplicitFault;
    if (arm.arm_error == 0 && (arm.mode == 0 || arm.mode == 1) && !has_allowed_servo_fault)
        return ArmKind::Healthy;

    reason = (arm.mode != 0 && arm.mode != 1 && arm.mode != 100)
                 ? Reason::UnexpectedMode
                 : Reason::MixedOrUnknownFault;
    return ArmKind::Invalid;
}

Decision stop(Action action, Reason reason) {
    return Decision{action, reason, 0, 0};
}
}

Decision decide(const Snapshot& snapshot, unsigned int retry_count) {
    Reason left_reason = Reason::Healthy;
    Reason right_reason = Reason::Healthy;
    const ArmKind left = classify_arm(snapshot.left, left_reason);
    const ArmKind right = classify_arm(snapshot.right, right_reason);
    if (left == ArmKind::Invalid) return stop(Action::StopInvalidSnapshot, left_reason);
    if (right == ArmKind::Invalid) return stop(Action::StopInvalidSnapshot, right_reason);
    if (left == ArmKind::Healthy && right == ArmKind::Healthy)
        return stop(Action::StopSuccess, Reason::Healthy);
    if (retry_count >= kMaxRetries) return stop(Action::StopExhausted, Reason::RetryLimitReached);

    std::uint8_t mask = 0;
    if (left == ArmKind::ExplicitFault) mask |= kLeftArmMask;
    if (right == ArmKind::ExplicitFault) mask |= kRightArmMask;
    return Decision{Action::ClearAndRetry, Reason::ExplicitServoFault, mask,
                    kRetryDelaysSeconds[retry_count]};
}

}  // namespace boot_fault_retry
