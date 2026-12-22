#pragma once
#include "telemetry_capture.hpp"
#include <functional>
#include <iosfwd>
#include <string>

// The caller owns and serializes all SDK operations; this service never writes
// arm or gripper commands. Recreate it on SDK reconnect to invalidate caches.
struct TelemetryReader {
    virtual ~TelemetryReader() {}
    virtual bool read_arms(DCSS& feedback) = 0;
};
struct TelemetryPublisher {
    virtual ~TelemetryPublisher() {}
    virtual bool publish(const std::string& json) = 0;
};
class TelemetryService {
public:
    typedef std::function<std::uint64_t()> Clock;
    TelemetryService(TelemetryReader& reader, TelemetryPublisher& publisher,
                     const AgMonitor::BusFactory& left, const AgMonitor::BusFactory& right,
                     const Clock& clock);
    // One poll and publish cycle; SDK/serial reads may block. Caller schedules it.
    bool tick();
private:
    TelemetryReader& reader_;
    TelemetryPublisher& publisher_;
    Clock clock_;
    TelemetryCapture capture_;
    AgMonitor left_, right_;
    std::uint64_t sequence_, next_gripper_ns_;
    std::int32_t serial_[2];
    bool arm_seen_[2], arm_live_[2];
};
