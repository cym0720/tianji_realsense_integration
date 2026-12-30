#pragma once
#include "FxRtCSDef.h"
#include "ag_monitor.hpp"
#include "telemetry_snapshot.hpp"

// Called by a single SDK-owning thread. Clock values must use the controller's
// CLOCK_MONOTONIC. Reset the object whenever the SDK session is replaced.
class TelemetryCapture {
public:
    // A nonzero continuity window requires two advancing samples after expiry.
    explicit TelemetryCapture(std::uint64_t continuity_ns = 0);
    void update_arms(const DCSS& feedback, std::uint64_t received_ns);
    TelemetrySnapshot snapshot(std::uint64_t sequence, std::uint64_t now_ns,
                               std::uint64_t max_age_ns,
                               const AgMonitorSnapshot& left,
                               const AgMonitorSnapshot& right) const;
private:
    // Retain the last accepted serial as an ordering baseline, not as
    // current healthy evidence after a malformed or contradictory read.
    ArmTelemetry arms_[2];
    bool invalid_current_[2], advanced_[2];
    const std::uint64_t continuity_ns_;
};
