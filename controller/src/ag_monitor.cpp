#include "ag_monitor.hpp"

#include <algorithm>

AgMonitorSnapshot::AgMonitorSnapshot()
    : online(false), outcome_unknown(false), has_values(false), stale(true),
      initialization(AgInitKnowledge::UNKNOWN), init_state(0), grasp_state(0),
      position(0), received_at_ms(0) {}

AgMonitor::AgMonitor(const BusFactory& factory,
                     const QueueIsolationVerified& isolation,
                     Millis first_backoff_ms,
                     Millis max_backoff_ms,
                     Millis stale_after_ms)
    : factory_(factory), isolation_(isolation),
      first_backoff_(std::max<Millis>(1, first_backoff_ms)),
      max_backoff_(std::max(first_backoff_, max_backoff_ms)),
      stale_after_(std::max<Millis>(0, stale_after_ms)),
      next_retry_(0), failures_(0) {}

std::unique_ptr<AgRegisters> AgMonitor::make_bus() {
    try {
        return factory_ ? factory_() : std::unique_ptr<AgRegisters>();
    } catch (...) {
        return std::unique_ptr<AgRegisters>();
    }
}

void AgMonitor::fail(Millis now) {
    bus_.reset();
    state_.online = false;
    state_.outcome_unknown = true;
    state_.initialization = AgInitKnowledge::UNKNOWN;
    state_.stale = true;

    ++failures_;
    Millis delay = first_backoff_;
    for (unsigned int i = 1; i < failures_ && delay < max_backoff_; ++i) {
        delay = delay > max_backoff_ / 2 ? max_backoff_ : delay * 2;
    }
    next_retry_ = now + std::min(delay, max_backoff_);
}

void AgMonitor::tick(Millis now) {
    if (state_.has_values && now - state_.received_at_ms > stale_after_) {
        state_.stale = true;
    }

    if (state_.outcome_unknown) {
        if (now < next_retry_) return;
        bool isolated = false;
        try {
            isolated = isolation_ && isolation_();
        } catch (...) {
            isolated = false;
        }
        if (!isolated) {
            next_retry_ = now + max_backoff_;
            return;
        }
        bus_ = make_bus();
        if (!bus_) {
            next_retry_ = now + max_backoff_;
            return;
        }
        state_.outcome_unknown = false;
    } else if (!bus_) {
        bus_ = make_bus();
        if (!bus_) {
            fail(now);
            return;
        }
    }

    unsigned short init = 0;
    unsigned short grasp = 0;
    unsigned short position = 0;
    try {
        if (!bus_->read(0x0200, init) ||
            !bus_->read(0x0201, grasp) ||
            !bus_->read(0x0202, position)) {
            fail(now);
            return;
        }
    } catch (...) {
        fail(now);
        return;
    }

    state_.online = true;
    state_.outcome_unknown = false;
    state_.init_state = init;
    state_.grasp_state = grasp;
    state_.position = position;
    state_.received_at_ms = now;
    state_.has_values = true;
    state_.stale = false;
    state_.initialization = init == 1 ? AgInitKnowledge::INITIALIZED
        : (init == 0 ? AgInitKnowledge::NEEDS_INIT : AgInitKnowledge::UNKNOWN);
    failures_ = 0;
}
