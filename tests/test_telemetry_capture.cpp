#include "telemetry_capture.hpp"
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
int main() {
    TelemetryCapture capture;
    DCSS feedback; std::memset(&feedback, 0, sizeof(feedback));
    feedback.m_Out[0].m_OutFrameSerial = 999999;
    feedback.m_Out[1].m_OutFrameSerial = 9;
    feedback.m_Out[0].m_FB_Joint_Pos[0] = 180;
    feedback.m_Out[0].m_FB_Joint_Vel[0] = 90;
    capture.update_arms(feedback, 1000000000);
    AgMonitorSnapshot left, right;
    left.online = left.has_values = true; left.stale = false;
    left.received_at_ms = 1000; left.position = 999;
    TelemetrySnapshot state = capture.snapshot(4, 1100000000, 200000000, left, right);
    assert(state.arms[0].valid && state.arms[1].valid && state.grippers[0].valid && !state.grippers[1].valid);
    assert(std::abs(state.arms[0].positions_rad[0] - 3.141592653589793) < 1e-8);
    assert(std::abs(state.arms[0].velocities_rad_s[0] - 1.5707963267948966) < 1e-8);
    feedback.m_Out[0].m_OutFrameSerial = 0; // wrapping is new
    feedback.m_Out[1].m_OutFrameSerial = 8; // older frame rejected
    capture.update_arms(feedback, 1150000000);
    state = capture.snapshot(5, 1200000000, 100000000, left, right);
    assert(state.arms[0].valid && !state.arms[1].valid && !state.grippers[0].valid);
    feedback.m_Out[0].m_OutFrameSerial = 1;
    feedback.m_Out[0].m_FB_Joint_Pos[0] = std::numeric_limits<float>::quiet_NaN();
    capture.update_arms(feedback, 1250000000);
    assert(!capture.snapshot(6, 1300000000, 100000000, left, right).arms[0].valid);
    // A half-turn is ambiguous, not evidence of forward progress.
    feedback.m_Out[0].m_FB_Joint_Pos[0] = 0;
    feedback.m_Out[0].m_OutFrameSerial = 500000;
    feedback.m_Out[1].m_OutFrameSerial = 1000000;
    capture.update_arms(feedback, 1350000000);
    state = capture.snapshot(7, 1350000000, 100000000, left, right);
    assert(!state.arms[0].valid && !state.arms[1].valid);
    feedback.m_Out[1].m_OutFrameSerial = 10;
    capture.update_arms(feedback, 1360000000);
    state = capture.snapshot(8, 1360000000, 100000000, left, right);
    assert(!state.arms[0].valid && state.arms[1].frame_serial == 10 && state.arms[1].valid);
    for (int arm = 0; arm < 2; ++arm) for (int kind = 0; kind < 6; ++kind) {
        TelemetryCapture probe;
        std::memset(&feedback, 0, sizeof(feedback));
        feedback.m_Out[0].m_OutFrameSerial = feedback.m_Out[1].m_OutFrameSerial = 101;
        probe.update_arms(feedback, 1000);
        feedback.m_Out[1-arm].m_OutFrameSerial = 102;
        if (kind == 1) feedback.m_Out[arm].m_FB_Joint_Pos[0] = std::numeric_limits<float>::quiet_NaN();
        if (kind == 2) feedback.m_Out[arm].m_FB_Joint_Vel[0] = std::numeric_limits<float>::infinity();
        if (kind == 3) feedback.m_Out[arm].m_FB_Joint_Pos[0] = 15;
        if (kind == 4) feedback.m_State[arm].m_CurState = 1;
        if (kind == 5) feedback.m_State[arm].m_ERRCode = 7;
        probe.update_arms(feedback, 1100);
        state = probe.snapshot(1, 1100, 1000, left, right);
        assert(state.arms[arm].valid == (kind == 0));
        if (kind == 0) assert(state.arms[arm].received_ns == 1000);
        assert(state.arms[1-arm].valid && state.arms[1-arm].frame_serial == 102);
    }
    for (int arm = 0; arm < 2; ++arm) {
        for (bool illegal_serial : {false, true}) {
            TelemetryCapture probe;
            std::memset(&feedback, 0, sizeof(feedback));
            feedback.m_Out[0].m_OutFrameSerial = feedback.m_Out[1].m_OutFrameSerial = 101;
            probe.update_arms(feedback, 1000);
            feedback.m_Out[arm].m_OutFrameSerial = illegal_serial ? 1000000 : 101;
            feedback.m_Out[1-arm].m_OutFrameSerial = 102;
            feedback.m_State[arm].m_ERRCode = 77;
            probe.update_arms(feedback, 1100);
            state = probe.snapshot(1, 1100, 1000, left, right);
            assert(!state.arms[arm].valid && state.arms[1-arm].valid && state.arms[1-arm].frame_serial == 102);
            feedback.m_Out[arm].m_OutFrameSerial = 101;
            feedback.m_State[arm].m_ERRCode = 0;
            probe.update_arms(feedback, 1200);
            assert(!probe.snapshot(2, 1200, 1000, left, right).arms[arm].valid);
            feedback.m_Out[arm].m_OutFrameSerial = 102;
            feedback.m_State[arm].m_ERRCode = 77;
            probe.update_arms(feedback, 1300);
            state = probe.snapshot(3, 1300, 1000, left, right);
            assert(state.arms[arm].valid && state.arms[arm].error_code == 77);
        }
    }
}
