#include "diagnostics.hpp"
#include <cmath>
#include <cstring>
#include <iomanip>
#include <ostream>
#include <unistd.h>

boot_fault_retry::Snapshot read_self_check(std::ostream& log) {
    boot_fault_retry::Snapshot snapshot = {};
    DCSS first, current;
    std::memset(&first, 0, sizeof(first));
    std::memset(&current, 0, sizeof(current));
    if (!OnGetBuf(&first)) { log << "ERROR stage=feedback reason=initial_unavailable\n"; return snapshot; }
    usleep(300000);
    if (!OnGetBuf(&current)) { log << "ERROR stage=feedback reason=unavailable\n"; return snapshot; }
    for (int i = 0; i < 2; ++i) {
        const RT_OUT& out = current.m_Out[i];
        const StateCtr& state = current.m_State[i];
        const bool fresh = first.m_Out[i].m_OutFrameSerial != out.m_OutFrameSerial;
        boot_fault_retry::ArmSnapshot& arm = i == 0 ? snapshot.left : snapshot.right;
        arm.fresh = fresh;
        arm.mode = state.m_CurState;
        arm.arm_error = state.m_ERRCode;
        log << "CHECK arm=" << (i == 0 ? "left/A" : "right/B")
            << " frame=" << out.m_OutFrameSerial << " fresh=" << fresh
            << " mode=" << state.m_CurState << " arm_error=" << state.m_ERRCode
            << " button=" << static_cast<int>(out.m_TipDI)
            << " impedance=" << current.m_In[i].m_ImpType
            << " drag=" << current.m_In[i].m_DragSpType << '\n';
        if (!fresh) {
            arm.fresh = false;
            log << "ERROR stage=feedback arm=" << (i == 0 ? "left/A" : "right/B")
                << " reason=stale_frame\n";
        }
        if (out.m_TipDI > 1) {
            arm.fresh = false;
            log << "ERROR stage=button arm=" << (i == 0 ? "left/A" : "right/B")
                << " raw=" << static_cast<int>(out.m_TipDI) << '\n';
        }
        if (state.m_ERRCode != 0 || state.m_CurState == 100)
            log << "ERROR stage=arm arm=" << (i == 0 ? "left/A" : "right/B")
                << " mode=" << state.m_CurState << " error_code=" << state.m_ERRCode << '\n';
        for (int j = 0; j < 7; ++j) {
            if (!std::isfinite(out.m_FB_Joint_Pos[j]) || !std::isfinite(out.m_FB_Joint_Vel[j])) {
                arm.fresh = false;
                log << "ERROR stage=feedback arm=" << (i == 0 ? "left/A" : "right/B")
                    << " joint=" << (j + 1) << " reason=nonfinite\n";
            }
            char name[30] = {0};
            std::snprintf(name, sizeof(name), "SERVO%dERR%d", i, j);
            long value = -1;
            long status = OnGetIntPara(name, &value);
            arm.servos[j].read_ok = status == 0;
            arm.servos[j].code = static_cast<int>(value);
            log << "CHECK servo=" << (i == 0 ? "left/A" : "right/B") << ':' << j
                << " status=" << status << " error=" << value << '\n';
            if (status != 0 || value != 0)
                log << "ERROR stage=servo arm=" << (i == 0 ? "left/A" : "right/B")
                    << " joint=" << (j + 1) << " read_status=" << status
                    << " error_code=" << value << '\n';
        }
    }
    return snapshot;
}

bool run_self_check(std::ostream& log) {
    const boot_fault_retry::Snapshot snapshot = read_self_check(log);
    const boot_fault_retry::ArmSnapshot* arms[] = {&snapshot.left, &snapshot.right};
    bool ok = true;
    for (int i = 0; i < 2; ++i) {
        const boot_fault_retry::ArmSnapshot& arm = *arms[i];
        if (!arm.fresh || arm.arm_error != 0 || arm.mode == 100) ok = false;
        for (unsigned int j = 0; j < boot_fault_retry::kServoCount; ++j)
            if (!arm.servos[j].read_ok || arm.servos[j].code != 0) ok = false;
    }
    log << (ok ? "CHECK passed" : "CHECK failed") << std::endl;
    return ok;
}
