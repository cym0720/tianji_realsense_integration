#pragma once
#include "FxRtCSDef.h"
#include "ag_monitor.hpp"
#include "telemetry_snapshot.hpp"

// Called by a single SDK-owning thread. Clock values must use the controller's
// CLOCK_MONOTONIC. Reset the object whenever the SDK session is replaced.
class TelemetryCapture {
public:
    TelemetryCapture();
    void update_arms(const DCSS& feedback, std::uint64_t received_ns);
    TelemetrySnapshot snapshot(std::uint64_t sequence, std::uint64_t now_ns,
                               std::uint64_t max_age_ns,
                               const AgMonitorSnapshot& left,
                               const AgMonitorSnapshot& right) const;
private:
    ArmTelemetry arms_[2];
};
