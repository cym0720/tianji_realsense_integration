// Supervised, one-attempt-per-arm torque-mode fault reset. Does not restore drag.
#include "MarvinSDK.h"
#include "arm_clear_once.hpp"
#include <sys/stat.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>

namespace {
const char* const marker = "/mnt/cym-tianji-drag/etc/drag.pending";
bool locked() {
    struct stat st;
    return lstat(marker, &st) == 0 && S_ISREG(st.st_mode);
}
arm_clear_once::Arm read_arm(const DCSS& d, int i) {
    float velocity = 0;
    for (int j = 0; j < 7; ++j) {
        const float v = std::fabs(d.m_Out[i].m_FB_Joint_Vel[j]);
        if (!std::isfinite(v)) { velocity = v; break; }
        if (v > velocity) velocity = v;
    }
    return {d.m_Out[i].m_OutFrameSerial, d.m_State[i].m_CurState, d.m_State[i].m_ERRCode,
            d.m_Out[i].m_TipDI, d.m_In[i].m_DragSpType, velocity};
}
}

int main(int argc, char** argv) {
    using namespace arm_clear_once;
    const bool check = argc == 2 && std::strcmp(argv[1], "--check") == 0;
    const bool execute = argc == 2 && std::strcmp(argv[1], "--clear-once") == 0;
    if (!check && !execute) {
        std::fprintf(stderr, "usage: arm_clear --check | --clear-once\n"
                     "Fixed controller 192.168.1.190; at least one arm must report state=100 err=6.\n"
                     "Clear attempts left then right, at most once per arm, with a fresh safety check between them.\n"
                     "Requires on-site supervision; never retries, unlocks or restores drag.\n");
        return argc == 2 && std::strcmp(argv[1], "--help") == 0 ? 0 : 2;
    }
    if (!locked()) { std::fprintf(stderr, "ERROR drag lock missing; no reset sent\n"); return 1; }
    if (!OnLinkTo(192, 168, 1, 190)) {
        std::fprintf(stderr, "ERROR SDK link unavailable; no reset sent. Check exclusive UDP port 4730.\n");
        return 1;
    }
    Ops ops;
    ops.read = [](Feedback& f) {
        DCSS d;
        if (!OnGetBuf(&d)) return false;
        f = {read_arm(d, 0), read_arm(d, 1)};
        return true;
    };
    ops.wait_ms = [](unsigned ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); };
    if (execute) ops.write = [](const char* reset, long& reply) {
        if (!locked()) return false;
        char name[30]{};
        std::snprintf(name, sizeof(name), "%s", reset);
        std::fprintf(stderr, "Attempting %s-arm reset once\n", std::strcmp(name, "RESET0") == 0 ? "left" : "right");
        reply = OnSetIntPara(name, 0);
        return true;
    };
    const Result result = run_both(ops);
    const bool released = OnRelease();
    std::printf("%s; left_attempted=%d left_sdk_result=%ld right_attempted=%d right_sdk_result=%ld sdk_released=%d\n",
                status_name(result.status), result.left.attempted, result.left.sdk_result,
                result.right.attempted, result.right.sdk_result, released);
    return released && (result.status == Status::Ready || result.status == Status::Cleared) ? 0 : 1;
}
