#include "shared_telemetry.hpp"
#include "MarvinSDK.h"
#include "schedule_trace.hpp"
#include <cstring>
#include <stdexcept>

namespace {
const std::uint64_t MAX_AGE_NS = 2000000000ULL;
unsigned int period_for(unsigned int rate_hz) {
    switch (rate_hz) {
    case 20: case 200: case 500: case 1000: return 1000 / rate_hz;
    default: throw std::invalid_argument("unsupported telemetry rate");
    }
}
}

SharedTelemetry::SharedTelemetry(const std::string& listen, unsigned short port,
                                 const AgRecovery& left, const AgRecovery& right,
                                 unsigned int rate_hz)
    : server_(listen, port), capture_(MAX_AGE_NS), left_(left), right_(right),
      period_ms_(period_for(rate_hz)), sequence_(0), next_ms_(0) {}

void SharedTelemetry::start() { server_.start(); }

AgMonitorSnapshot SharedTelemetry::gripper(const AgRecovery& device) const {
    AgMonitorSnapshot result;
    if (device.state() != AgRecovery::READY || !device.received_ms()) return result;
    result.online = true;
    result.has_values = true;
    result.stale = false;
    result.init_state = 1;
    result.grasp_state = device.grasp();
    result.position = device.position();
    result.received_at_ms = static_cast<AgMonitor::Millis>(device.received_ms());
    return result;
}

bool SharedTelemetry::tick(std::uint64_t now_ms) {
    if (now_ms < next_ms_) return true;
    // Skip missed periods rather than emitting a burst of duplicate samples.
    const auto skipped = next_ms_ ? (now_ms - next_ms_) / period_ms_ : 0;
    const auto sequence = ++sequence_;
    if (trace_ && skipped) trace_->record("status_periods_skipped", control::trace_us(), 0, 0, skipped, sequence);
    next_ms_ = next_ms_ ? next_ms_ + ((now_ms - next_ms_) / period_ms_ + 1) * period_ms_
                        : now_ms + period_ms_;
    const std::uint64_t now_ns = now_ms * 1000000ULL;
    DCSS data;
    std::memset(&data, 0, sizeof(data));
    bool read_ok;
    {
        control::TraceStep sdk(trace_, "status_sdk_read", 0, server_.trace_instance(), sequence);
        read_ok = OnGetBuf(&data);
    }
    if (read_ok) capture_.update_arms(data, now_ns);
    TelemetrySnapshot snapshot = capture_.snapshot(sequence, now_ns, MAX_AGE_NS,
                                                   gripper(left_), gripper(right_));
    if (trace_) trace_->record("status_snapshot", control::trace_us(), 0, 0, server_.trace_instance(), sequence);
    std::string json;
    {
        control::TraceStep encode(trace_, "status_encode", 0, server_.trace_instance(), sequence);
        if (!encode_telemetry(snapshot, json)) return false;
    }
    return server_.publish(json);
}
