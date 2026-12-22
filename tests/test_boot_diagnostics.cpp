#include "diagnostics.hpp"

#include <cassert>
#include <cstring>
#include <sstream>
#include <string>

namespace {
DCSS frames[2];
int frame_call = 0;
bool fail_frame = false;
int failed_servo = -1;
long failed_servo_status = 0;
long servo_code[2][7] = {};

void reset() {
    std::memset(frames, 0, sizeof(frames));
    frame_call = 0;
    fail_frame = false;
    failed_servo = -1;
    failed_servo_status = 0;
    std::memset(servo_code, 0, sizeof(servo_code));
    frames[0].m_Out[0].m_OutFrameSerial = 10;
    frames[0].m_Out[1].m_OutFrameSerial = 20;
    frames[1].m_Out[0].m_OutFrameSerial = 11;
    frames[1].m_Out[1].m_OutFrameSerial = 21;
    for (int arm = 0; arm < 2; ++arm) {
        frames[1].m_State[arm].m_CurState = 0;
        frames[1].m_State[arm].m_ERRCode = 0;
        for (int joint = 0; joint < 7; ++joint) {
            frames[1].m_Out[arm].m_FB_Joint_Pos[joint] = 0.1f;
            frames[1].m_Out[arm].m_FB_Joint_Vel[joint] = 0.0f;
        }
    }
}
}

// SDK C++ declarations use these exact signatures (array parameters decay to char*).
bool OnGetBuf(DCSS* ret) {
    if (fail_frame) return false;
    const int index = frame_call < 2 ? frame_call : 1;
    *ret = frames[index];
    ++frame_call;
    return true;
}

long OnGetIntPara(char paraName[30], long* retValue) {
    int arm = -1, joint = -1;
    if (std::sscanf(paraName, "SERVO%dERR%d", &arm, &joint) != 2 ||
        arm < 0 || arm > 1 || joint < 0 || joint > 6) return -1;
    if (arm * 7 + joint == failed_servo) return failed_servo_status;
    *retValue = servo_code[arm][joint];
    return 0;
}

int main() {
    reset();
    for (int arm = 0; arm < 2; ++arm)
        for (int joint = 0; joint < 7; ++joint)
            servo_code[arm][joint] = 0x100 + arm * 10 + joint;
    std::ostringstream log;
    const boot_fault_retry::Snapshot faults = read_self_check(log);
    assert(faults.left.fresh && faults.right.fresh);
    const std::string fault_text = log.str();
    for (int joint = 1; joint <= 7; ++joint) {
        for (int arm = 0; arm < 2; ++arm) {
            const std::string expected = std::string("stage=servo arm=") +
                (arm == 0 ? "left/A" : "right/B") + " joint=" +
                std::to_string(joint) + " read_status=0 error_code=" +
                std::to_string(0x100 + arm * 10 + joint - 1);
            assert(fault_text.find(expected) != std::string::npos);
        }
    }

    reset();
    failed_servo = 2;
    failed_servo_status = 17;
    log.str(""); log.clear();
    const boot_fault_retry::Snapshot failed_read = read_self_check(log);
    assert(!failed_read.left.servos[2].read_ok);
    assert(log.str().find("arm=left/A joint=3 read_status=17 error_code=-1") != std::string::npos);

    reset();
    frames[1].m_Out[1].m_OutFrameSerial = frames[0].m_Out[1].m_OutFrameSerial;
    log.str(""); log.clear();
    const boot_fault_retry::Snapshot stale = read_self_check(log);
    assert(stale.left.fresh && !stale.right.fresh);

    reset();
    log.str(""); log.clear();
    assert(run_self_check(log));
    assert(log.str().find("CHECK passed") != std::string::npos);
}
