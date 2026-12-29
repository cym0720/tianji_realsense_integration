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
    std::uint64_t received_ms = 0;
    for (int k = 0; k < 8 && server.try_pop(line, generation, &received_ms); ++k) {
        const std::uint64_t now = clock();
        const char* failure = nullptr;
        control_protocol::Command command;
        if (now < received_ms || now - received_ms > 100) failure = "expired motion control message";
        else if (!control_protocol::parse_command(line, command)) failure = "invalid motion control message";
        else if (!server.matches_session(generation, command.session_id)) failure = "stale motion session identifier";
        if (failure) {
            log << "ERROR " << failure << " generation=" << generation << '\n';
            coordinator.disconnect(generation);
            server.disconnect_client(generation);
            break;
        }
        coordinator.request(command, generation, now, received_ms);
    }
}
}  // namespace control
