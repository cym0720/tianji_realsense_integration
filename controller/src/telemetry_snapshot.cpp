#include "telemetry_snapshot.hpp"
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>

ArmTelemetry::ArmTelemetry() : valid(false), positions_rad(), velocities_rad_s(),
    frame_serial(0), mode(0), error_code(0), received_ns(0) {}
GripperTelemetry::GripperTelemetry() : valid(false), position_raw(0),
    initialization_state(0), grasp_state(0), received_ns(0) {}
TelemetrySnapshot::TelemetrySnapshot() : sequence(0), send_ns(0), arms(), grippers() {}

namespace {
bool arm_json(std::ostream& out, const ArmTelemetry& arm, std::uint64_t sent) {
    if (!arm.valid) { out << "null"; return true; }
    if (arm.frame_serial < 0 || arm.mode < 0 || arm.error_code < 0 || arm.received_ns > sent) return false;
    for (int i = 0; i < 7; ++i)
        if (!std::isfinite(arm.positions_rad[i]) || !std::isfinite(arm.velocities_rad_s[i])) return false;
    out << "{\"positions_rad\":[";
    for (int i = 0; i < 7; ++i) { if (i) out << ','; out << arm.positions_rad[i]; }
    out << "],\"velocities_rad_s\":[";
    for (int i = 0; i < 7; ++i) { if (i) out << ','; out << arm.velocities_rad_s[i]; }
    out << "],\"frame_serial\":" << arm.frame_serial << ",\"mode\":" << arm.mode
        << ",\"error_code\":" << arm.error_code << ",\"controller_receive_ns\":" << arm.received_ns << '}';
    return true;
}
bool gripper_json(std::ostream& out, const GripperTelemetry& grip, std::uint64_t sent) {
    if (!grip.valid) { out << "null"; return true; }
    if (grip.position_raw > 1000 || grip.received_ns > sent) return false;
    out << "{\"position_raw\":" << grip.position_raw
        << ",\"initialization_state\":" << grip.initialization_state
        << ",\"grasp_state\":" << grip.grasp_state
        << ",\"controller_receive_ns\":" << grip.received_ns << '}';
    return true;
}
}

bool encode_telemetry(const TelemetrySnapshot& s, std::string& json) {
    json.clear();
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << std::setprecision(17) << "{\"version\":1,\"type\":\"status\",\"sequence\":" << s.sequence
        << ",\"controller_send_ns\":" << s.send_ns << ",\"arms\":{\"left\":";
    if (!arm_json(out, s.arms[0], s.send_ns)) return false;
    out << ",\"right\":";
    if (!arm_json(out, s.arms[1], s.send_ns)) return false;
    out << "},\"grippers\":{\"left\":";
    if (!gripper_json(out, s.grippers[0], s.send_ns)) return false;
    out << ",\"right\":";
    if (!gripper_json(out, s.grippers[1], s.send_ns)) return false;
    out << "}}";
    if (!out) return false;
    json = out.str();
    return true;
}
