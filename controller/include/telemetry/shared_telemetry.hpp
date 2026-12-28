#pragma once
#include "ag_recovery.hpp"
#include "status_server.hpp"
#include "telemetry_capture.hpp"
#include <cstdint>
#include <string>

// Publishes cached gripper state and SDK arm feedback without issuing 485
// transactions. tick() is called only by the shared SDK-owning thread.
class SharedTelemetry {
public:
    SharedTelemetry(const std::string& listen, unsigned short port,
                    const AgRecovery& left, const AgRecovery& right,
                    unsigned int rate_hz = 20);
    void start();
    bool tick(std::uint64_t now_ms);
private:
    AgMonitorSnapshot gripper(const AgRecovery& device) const;
    StatusServer server_;
    TelemetryCapture capture_;
    const AgRecovery& left_;
    const AgRecovery& right_;
    const std::uint64_t period_ms_;
    std::uint64_t sequence_, next_ms_;
    std::int32_t serial_[2];
    bool seen_[2], advancing_[2];
};
