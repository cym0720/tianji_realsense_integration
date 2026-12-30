#pragma once

#include "schedule_trace.hpp"
#include <array>
#include <cstdint>
#include <functional>

namespace control {

// Owner-thread facts. Endpoint availability is not hardware health and a
// positive admission snapshot is never a grant to write.
struct ServiceCapabilities {
    bool startup_passed = false;
    bool sdk_shared = false;
    bool passive_source = true;
    bool button_configured = false;
    bool telemetry_configured = false;
    bool control_configured = false;
    bool telemetry_available = false;
    bool control_available = false;
    std::array<bool, 2> passive_arm_fresh = {{false, false}};
    std::array<bool, 2> gripper_read_ready = {{false, false}};
    const char* startup_block = nullptr;
    const char* motion_block = nullptr;
    const char* drag_block = nullptr;
    // Cameras belong to the upper computer; this service must not infer
    // their health, nor make arm admission depend on them.
};

struct RuntimeHooks {
    using Time = std::uint64_t;
    ScheduleTrace* trace = nullptr;
    std::function<Time()> clock;
    std::function<bool()> stopping;
    std::function<int(int, bool)> poll_passive; // timeout ms, first poll in owner cycle
    std::function<void()> passive_source_failed;
    std::function<void(Time)> recover_startup, tick_grippers, tick_drag;
    std::function<void()> dispatch, consume_disconnect;
    std::function<void(Time)> tick_control;
    std::function<bool(Time)> observe_idle_motion;
    std::function<bool()> control_available;
    std::function<bool()> start_telemetry;
    std::function<bool(Time)> publish_telemetry;
    std::function<void()> stop_telemetry;
    std::function<void()> shutdown_control, stop_control;
    std::function<void(Time)> shutdown_drag;
    std::function<bool()> release_sdk;
    std::function<ServiceCapabilities(Time)> read_capabilities;
    std::function<void(const ServiceCapabilities&)> report_capabilities;
};

class ServiceRuntime {
public:
    explicit ServiceRuntime(RuntimeHooks hooks);
    int run(std::uint64_t duration_ms);

    ServiceCapabilities capabilities() const;
private:
    bool poll_feedback(int timeout_ms);
    void tick_telemetry(std::uint64_t now);
    void dispatch();
    void report_changes();
    ServiceCapabilities previous_;
    bool reported_ = false;
    RuntimeHooks hooks_;
    bool telemetry_available_ = false, passive_available_ = true;
    std::uint64_t next_telemetry_attempt_ = 0;
    bool started_ = false;
};
}
