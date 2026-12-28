#include "arm_clear_once.hpp"
#include <cmath>

namespace arm_clear_once {
namespace {
constexpr int modulus = 1000000;
constexpr unsigned interval_ms = 10;
constexpr unsigned observation_ticks = 200;
constexpr unsigned max_missing_ticks = 10;

bool valid(const Arm& a) {
    return a.serial >= 0 && a.serial < modulus && a.button == 0 && a.drag == 0 &&
           std::isfinite(a.velocity) && a.velocity >= 0 && a.velocity <= 0.5f;
}
bool idle(const Arm& a) { return a.state == 0 && a.error == 0; }
bool supported_fault(const Arm& a) { return a.state == 100 && a.error == 6; }
bool safe(const Feedback& f) {
    return valid(f.left) && valid(f.right) &&
           (idle(f.left) || supported_fault(f.left)) &&
           (idle(f.right) || supported_fault(f.right));
}
bool forward(int old, int current) {
    const int delta = (current - old + modulus) % modulus;
    return delta > 0 && delta < modulus / 2;
}
bool advanced(const Feedback& old, const Feedback& current) {
    return forward(old.left.serial, current.left.serial) && forward(old.right.serial, current.right.serial);
}
}

Result run_both(const Ops& ops) {
    Feedback last = Feedback();
    Feedback f = Feedback();
    bool have_last = false;
    unsigned good = 0;
    for (unsigned i = 0; i < 100 && good < 10; ++i) {
        ops.wait_ms(interval_ms);
        if (!ops.read(f) || !safe(f) || (!supported_fault(f.left) && !supported_fault(f.right))) {
            return {Status::NotAttempted, {}, {}};
        }
        if (!have_last || advanced(last, f)) {
            last = f;
            if (have_last) ++good;
            have_last = true;
        } else {
            good = 0;
        }
    }
    if (good != 10) return {Status::NotAttempted, {}, {}};
    if (!ops.write) return {Status::Ready, {}, {}};

    Attempt left{}, right{};
    auto result = [&](Status status) -> Result { return {status, left, right}; };
    // The SDK exposes per-arm writes, not an atomic dual-arm reset.
    // Never retry, including after a missing acknowledgement.
    left.attempted = ops.write("RESET0", left.sdk_result);
    if (!left.attempted) return result(Status::WriteBlocked);
    bool fresh = false;
    for (unsigned i = 0; i < max_missing_ticks; ++i) {
        ops.wait_ms(interval_ms);
        if (!ops.read(f)) continue;
        if (!safe(f)) return result(Status::UnexpectedState);
        if (advanced(last, f)) { fresh = true; break; }
    }
    if (!fresh) return result(Status::FeedbackLost);
    last = f;
    bool saw_left_idle = idle(f.left), saw_right_idle = idle(f.right);
    right.attempted = ops.write("RESET1", right.sdk_result);
    if (!right.attempted) return result(Status::WriteBlocked);

    unsigned missing = 0, idle_ticks = 0;
    for (unsigned i = 0; i < observation_ticks; ++i) {
        ops.wait_ms(interval_ms);
        if (!ops.read(f) || !advanced(last, f)) {
            idle_ticks = 0;
            if (++missing >= max_missing_ticks) return result(Status::FeedbackLost);
            continue;
        }
        missing = 0;
        last = f;
        if (!valid(f.left) || !valid(f.right)) return result(Status::UnexpectedState);
        if ((saw_left_idle && f.left.state == 100 && f.left.error != 0) ||
            (saw_right_idle && f.right.state == 100 && f.right.error != 0)) {
            return result(Status::FaultReturned);
        }
        if (!safe(f)) return result(Status::UnexpectedState);
        saw_left_idle |= idle(f.left);
        saw_right_idle |= idle(f.right);
        if (idle(f.left) && idle(f.right)) ++idle_ticks;
    }
    if (missing) return result(Status::FeedbackLost);
    if (!idle(f.left) || !idle(f.right)) return result(Status::FaultPresent);
    return result(idle_ticks >= 100 ? Status::Cleared : Status::FeedbackLost);
}

const char* status_name(Status status) {
    switch (status) {
    case Status::NotAttempted: return "not attempted: preconditions not met";
    case Status::Ready: return "precheck passed: no reset sent";
    case Status::Cleared: return "cleared: idle confirmed, no recurrence in observation";
    case Status::FaultPresent: return "fault persists on at least one arm";
    case Status::FaultReturned: return "fault returned after idle";
    case Status::UnexpectedState: return "unexpected state: lock retained; inspect on site";
    case Status::FeedbackLost: return "insufficient fresh idle feedback: reset outcome unknown";
    case Status::WriteBlocked: return "reset blocked: required drag lock not present";
    }
    return "unknown status";
}
}
