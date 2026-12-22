#include "boot_fault_orchestrator.hpp"

#include <ostream>

namespace boot_fault_orchestrator {
namespace {
using boot_fault_retry::Action;
using boot_fault_retry::Decision;
using boot_fault_retry::Reason;

const char* reason_text(Reason reason) {
    switch (reason) {
        case Reason::Healthy: return "both arms healthy";
        case Reason::ExplicitServoFault: return "explicit 0xff51 servo fault";
        case Reason::StaleFeedback: return "feedback is stale";
        case Reason::ServoReadFailed: return "servo status read failed";
        case Reason::UnexpectedMode: return "unexpected arm mode";
        case Reason::MixedOrUnknownFault: return "mixed or unknown fault";
        case Reason::RetryLimitReached: return "retry limit reached";
    }
    return "unrecognized decision reason";
}

Result stop_for(const Decision& d, unsigned int clears, std::ostream& log) {
    if (d.action == Action::StopSuccess) {
        log << "boot recovery success: " << reason_text(d.reason) << '\n';
        return Result{Status::Success, d.reason, clears};
    }
    if (d.action == Action::StopExhausted) {
        log << "ERROR stage=boot_recovery exhausted after " << clears << " clear attempt(s): "
            << reason_text(d.reason) << '\n';
        return Result{Status::Exhausted, d.reason, clears};
    }
    log << "ERROR stage=boot_recovery refused: " << reason_text(d.reason) << '\n';
    return Result{Status::InvalidSnapshot, d.reason, clears};
}
}  // namespace

Result run(const Ops& ops, std::ostream& log) {
    unsigned int clears = 0;
    unsigned int scheduled = 0;
    boot_fault_retry::Snapshot current = ops.snapshot();

    for (;;) {
        Decision decision = boot_fault_retry::decide(current, scheduled);
        if (decision.action != Action::ClearAndRetry)
            return stop_for(decision, clears, log);

        const unsigned int attempt = scheduled + 1;
        log << "recovery attempt " << attempt << ": waiting " << decision.delay_seconds
            << " seconds before recheck\n";
        ops.wait_seconds(decision.delay_seconds);
        current = ops.snapshot();
        log << "recovery attempt " << attempt << ": post-wait snapshot; ";
        decision = boot_fault_retry::decide(current, scheduled);
        if (decision.action != Action::ClearAndRetry) {
            if (decision.action == Action::StopSuccess)
                log << reason_text(decision.reason) << '\n';
            else
                log << "refused: " << reason_text(decision.reason) << '\n';
            return stop_for(decision, clears, log);
        }

        log << "clearing arm mask 0x" << std::hex
            << static_cast<unsigned int>(decision.clear_arm_mask) << std::dec << '\n';
        ++clears;
        if (!ops.clear(decision.clear_arm_mask)) {
            log << "ERROR stage=boot_recovery attempt=" << attempt
                << ": clear returned false; controller result is unknown, stopping without resend\n";
            return Result{Status::ClearResultUnknown, decision.reason, clears};
        }
        ++scheduled;
        log << "recovery attempt " << attempt << ": clear accepted; verifying with snapshot\n";
        current = ops.snapshot();
        log << "recovery attempt " << attempt << ": post-clear snapshot\n";
    }
}

}  // namespace boot_fault_orchestrator
