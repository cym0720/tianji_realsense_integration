#include "telemetry_service.hpp"
#include <cstring>
#include <stdexcept>

namespace {
const std::uint64_t GRIPPER_INTERVAL_NS = 500000000ULL;
const std::uint64_t DEVICE_MAX_AGE_NS = 2000000000ULL;
}
TelemetryService::TelemetryService(TelemetryReader& reader, TelemetryPublisher& publisher,
                                   const AgMonitor::BusFactory& left, const AgMonitor::BusFactory& right,
                                   const Clock& clock)
    : reader_(reader), publisher_(publisher), clock_(clock), capture_(DEVICE_MAX_AGE_NS),
      left_(left, AgMonitor::QueueIsolationVerified()),
      right_(right, AgMonitor::QueueIsolationVerified()), sequence_(0), next_gripper_ns_(0) {
    if (!clock_) throw std::invalid_argument("telemetry clock is required");
}

bool TelemetryService::tick() {
    DCSS data;
    std::memset(&data, 0, sizeof(data));
    if (reader_.read_arms(data)) capture_.update_arms(data, clock_());
    const std::uint64_t now = clock_();
    if (now >= next_gripper_ns_) {
        // Timestamp before each transaction: conservative if a read blocks.
        left_.tick(static_cast<AgMonitor::Millis>(clock_() / 1000000ULL));
        right_.tick(static_cast<AgMonitor::Millis>(clock_() / 1000000ULL));
        next_gripper_ns_ = clock_() + GRIPPER_INTERVAL_NS;
    }
    const std::uint64_t send_ns = clock_();
    TelemetrySnapshot snapshot = capture_.snapshot(++sequence_, send_ns, DEVICE_MAX_AGE_NS,
                                                     left_.snapshot(), right_.snapshot());
    std::string json;
    return encode_telemetry(snapshot, json) && publisher_.publish(json);
}
