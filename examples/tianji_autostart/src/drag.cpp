#include "drag.hpp"
#include "MarvinSDK.h"
#include <cmath>
#include <cstring>
#include <ostream>
#include <unistd.h>

namespace {
bool read(DCSS& d) { std::memset(&d, 0, sizeof(d)); return OnGetBuf(&d); }
bool no_fault(const DCSS& d) {
    for (int i = 0; i < 2; ++i)
        if (d.m_State[i].m_ERRCode != 0 || d.m_State[i].m_CurState == 100) return false;
    return true;
}
bool wait_for(int mode, int imp, int drag, bool check_drag) {
    int initial[2] = {-1, -1}; bool changed[2] = {false, false};
    for (int k = 0; k < 60; ++k) {
        DCSS d; if (!read(d) || !no_fault(d)) return false;
        bool match = true;
        for (int i = 0; i < 2; ++i) {
            int serial = d.m_Out[i].m_OutFrameSerial;
            if (initial[i] < 0) initial[i] = serial;
            else if (initial[i] != serial) changed[i] = true;
            match = match && d.m_State[i].m_CurState == mode && d.m_In[i].m_ImpType == imp;
            if (check_drag) match = match && d.m_In[i].m_DragSpType == drag;
        }
        if (match && changed[0] && changed[1]) return true;
        usleep(100000);
    }
    return false;
}
}

bool prepare_dual_drag(std::ostream& log) {
    // Independently recheck both arms before the first mode command.
    DCSS a, b;
    if (!read(a)) { log << "ERROR no initial feedback\n"; return false; }
    usleep(300000);
    if (!read(b) || !no_fault(b)) { log << "ERROR invalid feedback or fault\n"; return false; }
    for (int i = 0; i < 2; ++i) {
        if (a.m_Out[i].m_OutFrameSerial == b.m_Out[i].m_OutFrameSerial ||
            b.m_Out[i].m_TipDI != 0 || b.m_State[i].m_CurState != 1) {
            log << "ERROR arm " << (i == 0 ? "left/A" : "right/B") << " not ready\n"; return false;
        }
        for (int j = 0; j < 7; ++j) {
            float p = b.m_Out[i].m_FB_Joint_Pos[j], v = b.m_Out[i].m_FB_Joint_Vel[j];
            if (!std::isfinite(p) || !std::isfinite(v) || std::fabs(v) > 0.5) {
                log << "ERROR invalid joint feedback or arm moving\n"; return false;
            }
        }
    }
    log << "COMMAND both arms torque and joint impedance" << std::endl;
    if (!OnClearSet() || !OnSetTargetState_A(3) || !OnSetImpType_A(1) ||
        !OnSetTargetState_B(3) || !OnSetImpType_B(1) || !OnSetSend()) {
        log << "ERROR mode command failed; controller outcome unknown\n"; return false;
    }
    if (!wait_for(3, 1, 0, false)) { log << "ERROR mode not confirmed; controller state unknown\n"; return false; }
    if (!OnClearSet() || !OnSetDragSpace_A(1) || !OnSetDragSpace_B(1) || !OnSetSend()) {
        log << "ERROR drag command failed; controller outcome unknown\n"; return false;
    }
    if (!wait_for(3, 1, 1, true)) { log << "ERROR drag not confirmed; controller state unknown\n"; return false; }
    log << "READY both arms configured for drag" << std::endl;
    return true;
}

bool monitor_dual_drag(std::ostream& log, int seconds, const volatile std::sig_atomic_t& stopping) {
    int previous[2] = {-1, -1}, lastframe[2] = {-1, -1}, stale[2] = {0, 0};
    for (int k = 0; k < seconds * 10; ++k) {
        if (stopping) { log << "STOP requested" << std::endl; return true; }
        DCSS d;
        if (!read(d) || !no_fault(d)) { log << "ERROR feedback or fault; state unknown\n"; return false; }
        for (int i = 0; i < 2; ++i) {
            stale[i] = d.m_Out[i].m_OutFrameSerial == lastframe[i] ? stale[i] + 1 : 0;
            lastframe[i] = d.m_Out[i].m_OutFrameSerial;
            if (stale[i] > 10 || d.m_State[i].m_CurState != 3 || d.m_In[i].m_ImpType != 1 || d.m_In[i].m_DragSpType != 1) {
                log << "ERROR stale or unexpected state; controller outcome unknown\n"; return false;
            }
            int button = d.m_Out[i].m_TipDI;
            if (button != previous[i]) {
                log << "BUTTON arm=" << (i == 0 ? "left/A" : "right/B") << " value=" << button << std::endl;
                previous[i] = button;
            }
        }
        usleep(100000);
    }
    return true;
}

bool exit_dual_drag_to_idle(std::ostream& log) {
    DCSS first, state;
    if (!read(first)) { log << "ERROR exit feedback unavailable; state unknown\n"; return false; }
    usleep(300000);
    if (!read(state) || !no_fault(state)) { log << "ERROR exit fault or feedback unavailable\n"; return false; }
    for (int i = 0; i < 2; ++i) {
        if (first.m_Out[i].m_OutFrameSerial == state.m_Out[i].m_OutFrameSerial ||
            state.m_Out[i].m_TipDI != 0 || state.m_State[i].m_CurState != 3 ||
            state.m_In[i].m_ImpType != 1 || state.m_In[i].m_DragSpType != 1) {
            log << "ERROR exit preconditions not met; state unknown\n"; return false;
        }
        for (int j = 0; j < 7; ++j) {
            float velocity = state.m_Out[i].m_FB_Joint_Vel[j];
            if (!std::isfinite(velocity) || std::fabs(velocity) > 0.5) {
                log << "ERROR arm moving or invalid velocity; idle not requested\n"; return false;
            }
        }
    }
    log << "COMMAND exit dual drag" << std::endl;
    if (!OnClearSet() || !OnSetDragSpace_A(0) || !OnSetDragSpace_B(0) || !OnSetSend() ||
        !wait_for(3, 1, 0, true)) {
        log << "ERROR drag exit not confirmed; state unknown\n"; return false;
    }
    if (!read(state) || !no_fault(state) || state.m_Out[0].m_TipDI != 0 || state.m_Out[1].m_TipDI != 0) {
        log << "ERROR state changed after drag exit; idle not requested\n"; return false;
    }
    log << "COMMAND dual arms idle state 0 (servo disabled)" << std::endl;
    if (!OnClearSet() || !OnSetTargetState_A(0) || !OnSetTargetState_B(0) || !OnSetSend()) {
        log << "ERROR idle command failed; state unknown\n"; return false;
    }
    int first_serial[2] = {-1, -1}; bool advanced[2] = {false, false};
    for (int k = 0; k < 60; ++k) {
        if (!read(state) || !no_fault(state)) break;
        bool idle = true;
        for (int i = 0; i < 2; ++i) {
            int serial = state.m_Out[i].m_OutFrameSerial;
            if (first_serial[i] < 0) first_serial[i] = serial;
            else if (first_serial[i] != serial) advanced[i] = true;
            idle = idle && state.m_State[i].m_CurState == 0;
        }
        if (idle && advanced[0] && advanced[1]) { log << "IDLE confirmed both arms" << std::endl; return true; }
        usleep(100000);
    }
    log << "ERROR idle not confirmed; state unknown\n";
    return false;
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

bool enter_arm_position(std::ostream& log, int arm) {
    if (!send_arm_position(log, arm)) return false;
    if (!wait_single(arm, 1, -1, -1, false)) {
        log << "ERROR position not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool enter_arm_mode(std::ostream& log, int arm) {
    if (!send_arm_mode(log, arm)) return false;
    if (!wait_single(arm, 3, 1, -1, false)) {
        log << "ERROR mode not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool enter_arm_drag(std::ostream& log, int arm) {
    if (!send_arm_drag_on(log, arm)) return false;
    if (!wait_single(arm, 3, 1, 1, true)) {
        log << "ERROR drag not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool exit_arm_drag(std::ostream& log, int arm) {
    if (!send_arm_drag_off(log, arm)) return false;
    if (!wait_single(arm, 3, 1, 0, true)) {
        log << "ERROR drag exit not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

bool idle_arm(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    if (!send_arm_idle(log, arm)) return false;
    if (!wait_single(arm, 0, -1, -1, false)) {
        log << "ERROR idle not confirmed; controller state unknown\n"; return false;
    }
    return true;
}

// ---- Command-only submissions (confirmation happens elsewhere) ----

bool send_arm_position(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " position state 1" << std::endl;
    if (!OnClearSet() || !kSetState[arm](1) || !OnSetSend()) {
        log << "ERROR position command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_mode(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " torque and joint impedance" << std::endl;
    if (!OnClearSet() || !kSetState[arm](3) || !kSetImp[arm](1) || !OnSetSend()) {
        log << "ERROR mode command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_drag_on(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " joint drag on" << std::endl;
    if (!OnClearSet() || !kSetDrag[arm](1) || !OnSetSend()) {
        log << "ERROR drag command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_drag_off(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " joint drag off" << std::endl;
    if (!OnClearSet() || !kSetDrag[arm](0) || !OnSetSend()) {
        log << "ERROR drag exit command failed; controller outcome unknown\n"; return false;
    }
    return true;
}

bool send_arm_idle(std::ostream& log, int arm) {
    if (!valid_arm(arm)) return false;
    log << "COMMAND arm " << arm_label(arm) << " idle state 0 (servo disabled)" << std::endl;
    if (!OnClearSet() || !kSetState[arm](0) || !OnSetSend()) {
        log << "ERROR idle command failed; controller outcome unknown\n"; return false;
    }
    return true;
}
