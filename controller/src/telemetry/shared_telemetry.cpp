#include "shared_telemetry.hpp"
#include "MarvinSDK.h"
#include <cstring>
#include <stdexcept>

namespace {
const std::uint64_t MAX_AGE_NS = 2000000000ULL;
const int FRAME_MODULUS = 1000000;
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
    : server_(listen, port), left_(left), right_(right), period_ms_(period_for(rate_hz)),
      sequence_(0), next_ms_(0),
      serial_(), seen_(), advancing_() {}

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
    next_ms_ = next_ms_ ? next_ms_ + ((now_ms - next_ms_) / period_ms_ + 1) * period_ms_
                        : now_ms + period_ms_;
    const std::uint64_t now_ns = now_ms * 1000000ULL;
    DCSS data;
    std::memset(&data, 0, sizeof(data));
    if (OnGetBuf(&data)) {
        capture_.update_arms(data, now_ns);
        const TelemetrySnapshot checked = capture_.snapshot(
            0, now_ns, MAX_AGE_NS, AgMonitorSnapshot(), AgMonitorSnapshot());
        for (int arm = 0; arm < 2; ++arm) {
            if (!checked.arms[arm].valid) continue;
            const std::int32_t serial = checked.arms[arm].frame_serial;
            if (seen_[arm]) {
                const int delta = (serial - serial_[arm] + FRAME_MODULUS) % FRAME_MODULUS;
                if (delta > 0 && delta <= FRAME_MODULUS / 2) advancing_[arm] = true;
            }
            seen_[arm] = true;
            serial_[arm] = serial;
        }
    }
    TelemetrySnapshot snapshot = capture_.snapshot(++sequence_, now_ns, MAX_AGE_NS,
                                                   gripper(left_), gripper(right_));
    for (int arm = 0; arm < 2; ++arm)
        if (!advancing_[arm]) snapshot.arms[arm].valid = false;
    std::string json;
    return encode_telemetry(snapshot, json) && server_.publish(json);
}
