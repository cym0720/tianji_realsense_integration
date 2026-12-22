#pragma once

#include "ag_startup.hpp"
#include <cstdint>
#include <functional>
#include <memory>

enum class AgInitKnowledge {
    UNKNOWN,
    INITIALIZED,
    NEEDS_INIT
};

struct AgMonitorSnapshot {
    bool online;
    bool outcome_unknown;
    bool has_values;
    bool stale;
    AgInitKnowledge initialization;
    unsigned short init_state;
    unsigned short grasp_state;
    unsigned short position;
    // Time supplied at the start of the sequential reads (conservative age).
    std::int64_t received_at_ms;

    AgMonitorSnapshot();
};

// Read-only prototype. Call tick serially from its owning thread.
class AgMonitor {
public:
    typedef std::int64_t Millis;
    typedef std::function<std::unique_ptr<AgRegisters>()> BusFactory;
    // True must mean receive-queue isolation was independently verified.
    typedef std::function<bool()> QueueIsolationVerified;

    AgMonitor(const BusFactory& factory,
              const QueueIsolationVerified& isolation,
              Millis first_backoff_ms = 100,
              Millis max_backoff_ms = 5000,
              Millis stale_after_ms = 1000);

    void tick(Millis monotonic_now_ms);
    const AgMonitorSnapshot& snapshot() const { return state_; }

private:
    void fail(Millis now);
    std::unique_ptr<AgRegisters> make_bus();

    BusFactory factory_;
    QueueIsolationVerified isolation_;
    std::unique_ptr<AgRegisters> bus_;
    AgMonitorSnapshot state_;
    Millis first_backoff_;
    Millis max_backoff_;
    Millis stale_after_;
    Millis next_retry_;
    unsigned int failures_;
};
