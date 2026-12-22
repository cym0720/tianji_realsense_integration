#include "telemetry_snapshot.hpp"
#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
#include <string>
int main() {
    TelemetrySnapshot state;
    state.sequence = 5; state.send_ns = 100;
    state.arms[0].valid = true; state.arms[0].received_ns = 90;
    state.arms[0].positions_rad[0] = .5;
    state.grippers[1].valid = true; state.grippers[1].received_ns = 95;
    state.grippers[1].position_raw = 1000;
    std::string json;
    assert(encode_telemetry(state, json));
    assert(json.find("\"left\":null") != std::string::npos);
    assert(json.find("\"position_raw\":1000") != std::string::npos);
    std::cout << json << std::endl;  // consumed by the Python interoperability test
    state.arms[0].positions_rad[0] = std::numeric_limits<double>::quiet_NaN();
    assert(!encode_telemetry(state, json) && json.empty());
    state.arms[0].positions_rad[0] = 0;
    state.arms[0].received_ns = 101;
    assert(!encode_telemetry(state, json) && json.empty());
    state.arms[0].received_ns = 90;
    state.grippers[1].position_raw = 1001;
    assert(!encode_telemetry(state, json) && json.empty());
}
