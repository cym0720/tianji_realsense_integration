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
    static constexpr unsigned int kDefaultRateHz = 500;
    SharedTelemetry(const std::string& listen, unsigned short port,
                    const AgRecovery& left, const AgRecovery& right,
                    unsigned int rate_hz = kDefaultRateHz);
    void start();
    void stop() { server_.stop(); }
    void set_trace(control::ScheduleTrace* trace) { trace_ = trace; server_.set_trace(trace); }
    std::uint16_t bound_port() const { return server_.bound_port(); }
    bool tick(std::uint64_t now_ms);
private:
    AgMonitorSnapshot gripper(const AgRecovery& device) const;
    StatusServer server_;
    TelemetryCapture capture_;
    const AgRecovery& left_;
    const AgRecovery& right_;
    const std::uint64_t period_ms_;
    std::uint64_t sequence_, next_ms_;
    control::ScheduleTrace* trace_ = nullptr;
};
