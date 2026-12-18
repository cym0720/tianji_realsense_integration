#include "ag_startup.hpp"
#include <ostream>

bool ensure_ag_initialized(AgRegisters& bus, std::ostream& log, unsigned int max_polls) {
    unsigned short state = 0;
    if (!bus.read(0x0200, state)) { log << "AG ERROR initial status read failed\n"; return false; }
    log << "AG initial_state=" << state << '\n';
    if (state == 1) { log << "AG already initialized; no command\n"; return true; }
    bool seen_busy = state == 2;
    if (state == 0) {
        // ACK loss does not prove the device did not move. Never retry.
        log << "AG issuing single-direction home\n";
        if (!bus.write(0x0100, 1)) { log << "AG ERROR home outcome unknown\n"; return false; }
    } else if (state != 2) { log << "AG ERROR unknown initialization state\n"; return false; }
    for (unsigned int i = 0; i < max_polls; ++i) {
        bus.pause_ms(100);
        if (!bus.read(0x0200, state)) { log << "AG ERROR status read failed\n"; return false; }
        if (state == 2) seen_busy = true;
        else if (state == 1 && seen_busy) { log << "AG initialization complete\n"; return true; }
        else if (state != 0 && state != 1) { log << "AG ERROR unknown initialization state\n"; return false; }
    }
    log << "AG ERROR initialization transition not confirmed\n";
    return false;
}
