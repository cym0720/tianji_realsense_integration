#include "service_runtime.hpp"
#include <utility>
#include <cstring>

namespace control {
namespace {
constexpr std::uint64_t kTelemetryRetryMs = 30000;
constexpr std::uint64_t kObserveIdleMs = 50;
constexpr int kDrainPackets = 256;
bool same_reason(const char* a, const char* b) {
    return a == b || (a && b && std::strcmp(a,b)==0);
}
}

ServiceRuntime::ServiceRuntime(RuntimeHooks hooks) : hooks_(std::move(hooks)) {}

ServiceCapabilities ServiceRuntime::capabilities() const {
    auto c = hooks_.read_capabilities(hooks_.clock());
    c.passive_source = passive_available_;
    c.telemetry_available = telemetry_available_;
    c.control_available = hooks_.control_available();
    if (!c.passive_source) c.motion_block = c.drag_block = "passive_source_unavailable";
    else if (c.startup_block) c.motion_block = c.drag_block = c.startup_block;
    else if (!c.passive_arm_fresh[0] || !c.passive_arm_fresh[1])
        c.motion_block = c.drag_block = "passive_feedback_unavailable";
    if (!c.control_available) c.motion_block = c.control_configured ? "control_unavailable" : "control_disabled";
    if (!c.button_configured) c.drag_block = "buttons_disabled";
    return c;
}

void ServiceRuntime::report_changes() {
    if (!hooks_.report_capabilities) return;
    const auto c = capabilities();
    if (!reported_ || c.passive_source != previous_.passive_source ||
        c.telemetry_available != previous_.telemetry_available || c.control_available != previous_.control_available ||
        c.passive_arm_fresh != previous_.passive_arm_fresh || c.gripper_read_ready != previous_.gripper_read_ready ||
        !same_reason(c.startup_block, previous_.startup_block) ||
        !same_reason(c.motion_block, previous_.motion_block) || !same_reason(c.drag_block, previous_.drag_block)) {
        hooks_.report_capabilities(c);
        previous_ = c;
        reported_ = true;
    }
}

void ServiceRuntime::tick_telemetry(std::uint64_t now) {
    if (!hooks_.start_telemetry) return;
    TraceStep phase(hooks_.trace, "telemetry_tick");
    if (!telemetry_available_ && now >= next_telemetry_attempt_) {
        next_telemetry_attempt_ = now + kTelemetryRetryMs;
        telemetry_available_ = hooks_.start_telemetry();
    }
    if (telemetry_available_ && !hooks_.publish_telemetry(now)) {
        hooks_.stop_telemetry();
        telemetry_available_ = false;
        next_telemetry_attempt_ = now + kTelemetryRetryMs;
    }
}

void ServiceRuntime::dispatch() {
    if (!hooks_.stopping() && hooks_.control_available()) {
        TraceStep phase(hooks_.trace, "control_dispatch");
        hooks_.dispatch();
    }
}

void ServiceRuntime::drain() {
    TraceStep phase(hooks_.trace, "drag_drain");
    dispatch();
    const auto now = hooks_.clock();
    hooks_.tick_grippers(now);
    tick_telemetry(now);
    for (int k = 0; k < kDrainPackets; ++k) {
        const int r = hooks_.poll_passive(0, false);
        if (r < 1 || hooks_.stopping()) break;
    }
    dispatch();
}

int ServiceRuntime::run(std::uint64_t duration_ms) {
    if (started_) return 1;
    started_ = true;
    const auto start = hooks_.clock();
    std::uint64_t next_observation = 0;
    while (!hooks_.stopping() && passive_available_) {
        const auto now = hooks_.clock();
        if (duration_ms && now - start >= duration_ms) break;
        TraceStep cycle(hooks_.trace, "owner_cycle");
        int r;
        {
            TraceStep phase(hooks_.trace, "passive_poll");
            r = hooks_.poll_passive((hooks_.control_available() || telemetry_available_) ? 1 : 100, true);
        }
        if (r < 0) { passive_available_ = false; break; }
        const auto updated_at = hooks_.clock();
        { TraceStep phase(hooks_.trace, "startup_recovery"); hooks_.recover_startup(updated_at); }
        { TraceStep phase(hooks_.trace, "gripper_tick"); hooks_.tick_grippers(updated_at); }
        tick_telemetry(hooks_.clock());
        if (hooks_.control_available()) {
            const auto observed_at = hooks_.clock();
            if (observed_at >= next_observation) {
                TraceStep phase(hooks_.trace, "motion_observe");
                if (hooks_.observe_idle_motion(observed_at)) next_observation = observed_at + kObserveIdleMs;
            }
            hooks_.consume_disconnect();
            if (!hooks_.stopping()) { TraceStep phase(hooks_.trace, "control_tick_pre"); hooks_.tick_control(hooks_.clock()); }
            dispatch();
            if (!hooks_.stopping()) { TraceStep phase(hooks_.trace, "control_tick_post"); hooks_.tick_control(hooks_.clock()); }
        }
        hooks_.tick_drag(hooks_.clock());
        report_changes();
    }
    if (!passive_available_) report_changes();
    hooks_.shutdown_control();
    hooks_.stop_control();
    hooks_.shutdown_drag(hooks_.clock());
    const bool released = hooks_.release_sdk();
    if (telemetry_available_) hooks_.stop_telemetry();
    telemetry_available_ = false;
    return released && passive_available_ ? 0 : 1;
}
}
