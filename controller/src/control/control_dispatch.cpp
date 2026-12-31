#include "control_dispatch.hpp"
#include "control_coordinator.hpp"
#include "control_server.hpp"
#include <ostream>

namespace control {
void dispatch_control(ControlServer& server, ControlCoordinator& coordinator,
                      const std::function<std::uint64_t()>& clock,
                      std::ostream& log) {
    std::uint64_t generation = 0;
    if (server.take_disconnect(generation)) coordinator.disconnect(generation);
    std::string line;
    auto* trace = server.trace();
    std::uint64_t received_ms = 0, trace_id = 0, started_ms = 0;
    for (int k = 0; k < 8 && server.try_pop(line, generation, &received_ms, &trace_id, &started_ms); ++k) {
        const std::uint64_t now = clock();
        const auto dequeued_at = trace ? trace_us() : 0;
        const auto age_us = trace && now >= received_ms ? (now - received_ms) * 1000 : 0;
        if (trace) trace->record("request_dequeued", dequeued_at, age_us, generation, trace_id);
        const char* failure = nullptr;
        control_protocol::Command command;
        if (now < received_ms || now - received_ms > 100) failure = "expired motion control message";
        else if (!control_protocol::parse_command(line, command)) failure = "invalid motion control message";
        else if (!server.matches_session(generation, command.session_id)) failure = "stale motion session identifier";
        if (failure) {
            if (trace) trace->record(now < received_ms ? "dispatch_clock_invalid" :
                now - received_ms > 100 ? "dispatch_expired" : "dispatch_invalid",
                trace_us(), age_us, generation, trace_id);
            log << "ERROR " << failure << " generation=" << generation << '\n';
            coordinator.disconnect(generation, true);
            server.disconnect_client(generation);
            break;
        }
        command.trace_id = trace_id;
        coordinator.request(command, generation, now, received_ms, started_ms);
        if (trace) {
            const auto end = trace_us();
            trace->record("owner_dispatch_return", end, end - dequeued_at, generation, trace_id, command.sequence);
        }
    }
}
}  // namespace control
