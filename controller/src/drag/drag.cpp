#include "drag.hpp"
#include "MarvinSDK.h"
#include <cmath>
#include <cstring>
#include <ostream>
#include <unistd.h>

namespace {
bool read(DCSS& d) { std::memset(&d, 0, sizeof(d)); return OnGetBuf(&d); }

}

// ---- Single-arm sequences (button-triggered drag service) ----
// The SDK batch is an 'FY' command list: only explicitly appended
// commands are transmitted (A arm ids 101/111/106, B arm 201/211/206),
// so a single-arm batch never touches the other arm.
namespace {
bool (*const kSetState[2])(int) = {&OnSetTargetState_A, &OnSetTargetState_B};
bool (*const kSetImp[2])(int) = {&OnSetImpType_A, &OnSetImpType_B};
bool (*const kSetDrag[2])(int) = {&OnSetDragSpace_A, &OnSetDragSpace_B};

bool valid_arm(int arm) { return arm == 0 || arm == 1; }
const char* arm_label(int arm) { return arm == 0 ? "left/A" : "right/B"; }

bool no_fault_at(const DCSS& d, int arm) {
    return d.m_State[arm].m_ERRCode == 0 && d.m_State[arm].m_CurState != 100;
}

// Wait until the arm reaches (mode, imp, drag) with a live serial.
// imp < 0 skips the impedance check; check_drag gates the drag check.
bool wait_single(int arm, int mode, int imp, int drag, bool check_drag) {
    int initial = -1; bool changed = false;
    for (int k = 0; k < 60; ++k) {
        DCSS d;
        if (!read(d) || !no_fault_at(d, arm)) return false;
        const int serial = d.m_Out[arm].m_OutFrameSerial;
        if (initial < 0) initial = serial;
        else if (initial != serial) changed = true;
        bool match = d.m_State[arm].m_CurState == mode;
        if (imp >= 0) match = match && d.m_In[arm].m_ImpType == imp;
        if (check_drag) match = match && d.m_In[arm].m_DragSpType == drag;
        if (match && changed) return true;
        usleep(100000);
    }
    return false;
}
}

bool enter_arm_position(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!send_arm_position(log, arm, fence)) return false;
    if (!wait_single(arm, 1, -1, -1, false)) {
        log << "ERROR position not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool enter_arm_mode(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!send_arm_mode(log, arm, fence)) return false;
    if (!wait_single(arm, 3, 1, -1, false)) {
        log << "ERROR mode not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool enter_arm_drag(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!send_arm_drag_on(log, arm, fence)) return false;
    if (!wait_single(arm, 3, 1, 1, true)) {
        log << "ERROR drag not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool exit_arm_drag(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!send_arm_drag_off(log, arm, fence)) return false;
    if (!wait_single(arm, 3, 1, 0, true)) {
        log << "ERROR drag exit not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool idle_arm(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    if (!send_arm_idle(log, arm, fence)) return false;
    if (!wait_single(arm, 0, -1, -1, false)) {
        log << "ERROR idle not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

// ---- Command-only submissions (confirmation happens elsewhere) ----

bool send_arm_position(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " position state 1" << std::endl;
    if (!OnClearSet() || !kSetState[arm](1) || control::submit_write(fence, [] { return OnSetSend(); }) != control::Submit::Accepted) {
        log << "ERROR position command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_mode(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " torque and joint impedance" << std::endl;
    if (!OnClearSet() || !kSetState[arm](3) || !kSetImp[arm](1) || control::submit_write(fence, [] { return OnSetSend(); }) != control::Submit::Accepted) {
        log << "ERROR mode command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_drag_on(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " joint drag on" << std::endl;
    if (!OnClearSet() || !kSetDrag[arm](1) || control::submit_write(fence, [] { return OnSetSend(); }) != control::Submit::Accepted) {
        log << "ERROR drag command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_drag_off(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " joint drag off" << std::endl;
    if (!OnClearSet() || !kSetDrag[arm](0) || control::submit_write(fence, [] { return OnSetSend(); }) != control::Submit::Accepted) {
        log << "ERROR drag exit command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_idle(std::ostream& log, int arm, const control::WriteFence& fence) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " idle state 0 (servo disabled)" << std::endl;
    if (!OnClearSet() || !kSetState[arm](0) || control::submit_write(fence, [] { return OnSetSend(); }) != control::Submit::Accepted) {
        log << "ERROR idle command failed; controller outcome unknown\n"; return false;
    }
    return true;
}
