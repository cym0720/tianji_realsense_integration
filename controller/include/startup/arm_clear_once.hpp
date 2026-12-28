#pragma once
#include <functional>

namespace arm_clear_once {
struct Arm {
    int serial, state, error, button, drag;
    float velocity;
};
struct Feedback { Arm left, right; };
enum class Status { NotAttempted, Ready, Cleared, FaultPresent, FaultReturned, UnexpectedState, FeedbackLost, WriteBlocked };
struct Attempt { bool attempted; long sdk_result; };
struct Result { Status status; Attempt left, right; };
struct Ops {
    std::function<bool(Feedback&)> read;
    // False means the guard prevented the SDK call; the return code alone
    // cannot tell whether a submitted reset reached the controller.
    std::function<bool(const char*, long&)> write;
    std::function<void(unsigned)> wait_ms;
};
Result run_both(const Ops& ops);
const char* status_name(Status status);
}
