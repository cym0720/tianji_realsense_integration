#include "telemetry_capture.hpp"
#include <cmath>

namespace {
const std::int32_t FRAME_MODULUS = 1000000;
const double DEG_TO_RAD = 3.14159265358979323846 / 180.0;

bool newer(std::int32_t old_serial, std::int32_t serial) {
    const std::int32_t delta = (serial - old_serial + FRAME_MODULUS) % FRAME_MODULUS;
    return delta > 0 && delta < FRAME_MODULUS / 2;
}

GripperTelemetry convert_gripper(const AgMonitorSnapshot& source,
                                 std::uint64_t now, std::uint64_t age) {
    GripperTelemetry result;
    if (!source.online || source.stale || source.outcome_unknown || !source.has_values ||
        source.received_at_ms < 0 || source.position > 1000) return result;
    const std::uint64_t ms = static_cast<std::uint64_t>(source.received_at_ms);
    if (ms > UINT64_MAX / 1000000ULL) return result;
    result.received_ns = ms * 1000000ULL;
    if (result.received_ns > now || now - result.received_ns > age) return GripperTelemetry();
    result.position_raw = source.position;
    result.initialization_state = source.init_state;
    result.grasp_state = source.grasp_state;
    result.valid = true;
    return result;
}
}

TelemetryCapture::TelemetryCapture() : arms_(), invalid_current_() {}

void TelemetryCapture::update_arms(const DCSS& feedback, std::uint64_t received_ns) {
    for (int arm = 0; arm < 2; ++arm) {
        const RT_OUT& out = feedback.m_Out[arm];
        const StateCtr& state = feedback.m_State[arm];
        if (out.m_OutFrameSerial < 0 || out.m_OutFrameSerial >= FRAME_MODULUS ||
            state.m_CurState < 0 || state.m_ERRCode < 0) {
            invalid_current_[arm] = true;
            continue;
        }
        if (arms_[arm].valid && (!newer(arms_[arm].frame_serial, out.m_OutFrameSerial) ||
                                  received_ns < arms_[arm].received_ns)) {
            if (state.m_CurState != arms_[arm].mode || state.m_ERRCode != arms_[arm].error_code)
                invalid_current_[arm] = true;
            continue;
        }
        ArmTelemetry next;
        bool finite = true;
        for (int j = 0; j < 7; ++j) {
            next.positions_rad[j] = static_cast<double>(out.m_FB_Joint_Pos[j]) * DEG_TO_RAD;
            next.velocities_rad_s[j] = static_cast<double>(out.m_FB_Joint_Vel[j]) * DEG_TO_RAD;
            finite = finite && std::isfinite(next.positions_rad[j]) && std::isfinite(next.velocities_rad_s[j]);
        }
        if (!finite) {
            invalid_current_[arm] = true;
            continue;
        }
        next.frame_serial = out.m_OutFrameSerial;
        next.mode = state.m_CurState;
        next.error_code = state.m_ERRCode;
        next.received_ns = received_ns;
        next.valid = true;
        arms_[arm] = next;
        invalid_current_[arm] = false;
    }
}

TelemetrySnapshot TelemetryCapture::snapshot(std::uint64_t sequence, std::uint64_t now_ns,
                                             std::uint64_t max_age_ns,
                                             const AgMonitorSnapshot& left,
                                             const AgMonitorSnapshot& right) const {
    TelemetrySnapshot result;
    result.sequence = sequence;
    result.send_ns = now_ns;
    for (int arm = 0; arm < 2; ++arm) {
        if (!invalid_current_[arm] && arms_[arm].valid && arms_[arm].received_ns <= now_ns &&
            now_ns - arms_[arm].received_ns <= max_age_ns) result.arms[arm] = arms_[arm];
    }
    result.grippers[0] = convert_gripper(left, now_ns, max_age_ns);
    result.grippers[1] = convert_gripper(right, now_ns, max_age_ns);
    return result;
}
