#pragma once

#include <cstdint>

namespace boot_fault_retry {

static const unsigned int kServoCount = 7;
static const int kAllowedServoFault = 0xff51;
static const std::uint8_t kLeftArmMask = 0x1;
static const std::uint8_t kRightArmMask = 0x2;

struct ServoReading {
    bool read_ok;
    int code;
};

struct ArmSnapshot {
    bool fresh;
    int mode;
    int arm_error;
    ServoReading servos[kServoCount];
};

struct Snapshot {
    ArmSnapshot left;
    ArmSnapshot right;
};

enum class Action {
    StopSuccess,
    ClearAndRetry,
    StopInvalidSnapshot,
    StopExhausted
};

enum class Reason {
    Healthy,
    ExplicitServoFault,
    StaleFeedback,
    ServoReadFailed,
    UnexpectedMode,
    MixedOrUnknownFault,
    RetryLimitReached
};

struct Decision {
    Action action;
    Reason reason;
    std::uint8_t clear_arm_mask;
    unsigned int delay_seconds;
};

// retry_count is the number of retries already scheduled. A validated healthy
// snapshot stops successfully. Only the explicit 0xff51 case can request clear.
Decision decide(const Snapshot& snapshot, unsigned int retry_count);

}  // namespace boot_fault_retry
