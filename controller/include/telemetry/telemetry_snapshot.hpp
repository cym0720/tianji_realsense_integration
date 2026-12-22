#pragma once
#include <cstdint>
#include <string>

// Timestamps are controller CLOCK_MONOTONIC receive times, not device sampling times.
struct ArmTelemetry {
    bool valid;
    double positions_rad[7];
    double velocities_rad_s[7];
    std::int32_t frame_serial, mode, error_code;
    std::uint64_t received_ns;
    ArmTelemetry();
};
struct GripperTelemetry {
    bool valid;
    unsigned position_raw, initialization_state, grasp_state;
    std::uint64_t received_ns;
    GripperTelemetry();
};
struct TelemetrySnapshot {
    std::uint64_t sequence, send_ns;
    ArmTelemetry arms[2];
    GripperTelemetry grippers[2];
    TelemetrySnapshot();
};

// Returns false on invalid values; no partial message is returned.
bool encode_telemetry(const TelemetrySnapshot& snapshot, std::string& json);
