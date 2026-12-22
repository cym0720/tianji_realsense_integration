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
}
