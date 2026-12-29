#include "service_runtime.hpp"
#include <cassert>
#include <cstring>
#include <string>
#include <vector>
using namespace control;

int main() {
    std::uint64_t now = 0;
    unsigned telemetry_starts = 0, telemetry_stops = 0, controls = 0, drag_ticks = 0, gripper_ticks = 0;
    bool stop = false;
    std::vector<ServiceCapabilities> reported;
    std::string order;
    RuntimeHooks h;
    h.clock = [&] { return now; };
    h.stopping = [&] { return stop; };
    h.poll_passive = [&](int timeout, bool recovery) {
        if (!recovery) { assert(timeout==0); return 0; }
        now += timeout;
        return now > 30200 ? -1 : 0;
    };
    h.start_telemetry = [&] { return ++telemetry_starts != 1; }; // bind failure
    h.publish_telemetry = [&](std::uint64_t t) { return t < 30110; };
    h.stop_telemetry = [&] { ++telemetry_stops; };
    h.control_available = [&] { return now < 1000; }; // listener becomes unavailable
    h.consume_disconnect = [&] { order += 'r'; };
    h.dispatch = [&] { order += 'd'; };
    h.tick_control = [&](std::uint64_t) { order += 'c'; ++controls; };
    h.observe_idle_motion = [](std::uint64_t) { return true; };
    h.recover_startup = [](std::uint64_t) {};
    h.tick_grippers = [&](std::uint64_t) { ++gripper_ticks; };
    h.tick_drag = [&](std::uint64_t) { ++drag_ticks; };
    h.read_capabilities = [&](std::uint64_t t) {
        ServiceCapabilities c;
        c.startup_passed = true;
        c.sdk_shared = true;
        c.control_configured = c.telemetry_configured = true;
        c.passive_arm_fresh = {{true, t < 500}}; // right freezes, left stays readable
        c.gripper_read_ready = {{true, t < 300}};
        return c;
    };
    h.report_capabilities = [&](const ServiceCapabilities& c) { reported.push_back(c); };
    h.shutdown_control = [&] { order += 'C'; };
    h.stop_control = [&] { order += 'S'; };
    h.shutdown_drag = [&](std::uint64_t) { order += 'D'; };
    h.release_sdk = [&] { order += 'R'; return true; };
    ServiceRuntime runtime(h);
    assert(runtime.run(0)==1); // fatal passive source, no replacement SDK session
    assert(runtime.run(0)==1); // one lifecycle, no second release
    assert(order.substr(0,4)=="rcdc" && order.substr(order.size()-4)=="CSDR");
    assert(controls && drag_ticks && gripper_ticks && telemetry_starts==2 && telemetry_stops==1);
    bool saw_telemetry_without_control = false, saw_stale_arm = false, saw_gripper_loss = false;
    for (const auto& c: reported) {
        assert(c.startup_passed && c.passive_arm_fresh[0] && c.gripper_read_ready[0]);
        assert(std::strcmp(c.drag_block,"buttons_disabled")==0);
        if (!c.telemetry_available && c.control_available && !c.passive_arm_fresh[1])
            saw_stale_arm = std::strcmp(c.motion_block,"passive_feedback_unavailable")==0;
        if (c.telemetry_available && !c.control_available)
            saw_telemetry_without_control = std::strcmp(c.motion_block,"control_unavailable")==0;
        if (!c.gripper_read_ready[1] && c.passive_arm_fresh[1] && c.control_available)
            saw_gripper_loss = !c.motion_block;
    }
    assert(saw_telemetry_without_control && saw_stale_arm && saw_gripper_loss);
    assert(!reported.back().passive_source);
}
