// Connect, verify the feedback channel, clear arm/servo errors, report
// the resulting state, release.
//
//   arm_clear [ip]
//
// Clearing a fault never enables a servo and never commands motion: the
// arms stay in whatever state they were (100 -> 0, servo disabled) until
// something else asks for enable. Run it while the drag service is idle —
// the SDK connection is exclusive.
#include "MarvinSDK.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

namespace {
bool parse_ip(const char* text, unsigned char ip[4]) {
    unsigned int part[4];
    char tail;
    if (std::sscanf(text, "%u.%u.%u.%u%c", &part[0], &part[1], &part[2],
                    &part[3], &tail) != 4)
        return false;
    for (int i = 0; i < 4; ++i)
        if (part[i] > 255) return false;
    for (int i = 0; i < 4; ++i) ip[i] = static_cast<unsigned char>(part[i]);
    return true;
}

bool read_frame(DCSS& d) {
    std::memset(&d, 0, sizeof(d));
    return OnGetBuf(&d);
}

void print_state(const char* tag, const DCSS& d) {
    for (int i = 0; i < 2; ++i)
        std::printf("%s arm%d state=%d err=%d serial=%d\n", tag, i,
                    d.m_State[i].m_CurState, d.m_State[i].m_ERRCode,
                    d.m_Out[i].m_OutFrameSerial);
}
}  // namespace

int main(int argc, char** argv) {
    unsigned char ip[4] = {192, 168, 1, 190};
    if (argc > 2 || (argc == 2 && !parse_ip(argv[1], ip))) {
        std::fprintf(stderr, "usage: arm_clear [ip]\n");
        return 2;
    }
    if (!Connect(ip[0], ip[1], ip[2], ip[3], 0)) {
        std::fprintf(stderr, "ERROR connect failed\n");
        return 1;
    }

    // Verify the feedback channel before trusting any read (AI_GUIDE 7.1).
    long prev[2] = {-1, -1};
    bool adv[2] = {false, false};
    bool fresh = false;
    DCSS d;
    for (int k = 0; k < 50; ++k) {  // up to 5 s for both arms to stream
        if (read_frame(d)) {
            for (int i = 0; i < 2; ++i) {
                const long s = d.m_Out[i].m_OutFrameSerial;
                if (s > 0 && prev[i] > 0 && s != prev[i]) adv[i] = true;
                prev[i] = s;
            }
            if (adv[0] && adv[1]) {
                fresh = true;
                break;
            }
        }
        usleep(100000);
    }
    if (!fresh) {
        std::fprintf(stderr, "ERROR feedback not fresh; nothing sent\n");
        OnRelease();
        return 1;
    }

    print_state("before", d);

    // Simple API: each call checks and clears in one step; ClearErr is
    // the blanket both-arms clear. Return values are reported verbatim
    // because the header only documents them as bool.
    const bool arm_err = CheckArmError();
    const bool servo_err = CheckServoError();
    ClearErr();
    std::printf("clear: CheckArmError=%d CheckServoError=%d ClearErr done\n",
                arm_err ? 1 : 0, servo_err ? 1 : 0);

    // Read back for ~2 s: a hardware fault that is still active makes the
    // error reappear immediately, a cleared one settles at state 0.
    bool clean = false;
    for (int k = 0; k < 10; ++k) {
        usleep(200000);
        if (!read_frame(d)) continue;
        const bool ok = d.m_State[0].m_ERRCode == 0 &&
                        d.m_State[1].m_ERRCode == 0 &&
                        d.m_State[0].m_CurState != 100 &&
                        d.m_State[1].m_CurState != 100;
        if (k == 0 || k == 9 || ok) print_state(ok ? "after" : "retry", d);
        if (ok) {
            clean = true;
            break;
        }
    }

    if (!OnRelease()) std::fprintf(stderr, "WARNING SDK release failed\n");
    if (clean) {
        std::printf("RESULT cleared: both arms fault-free\n");
        return 0;
    }
    std::printf("RESULT not cleared: fault still present after clear "
                "(likely a live servo/hardware alarm; power cycle the arm "
                "or check the axis)\n");
    return 1;
}
