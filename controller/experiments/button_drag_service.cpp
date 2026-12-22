// Button-triggered drag service.
//
// Idle: passive AF_PACKET observation only (no SDK connection, no
// control datagrams), same channel as button_observer. A tracked press
// opens an on-demand SDK session: the held arm(s) switch into joint
// drag, releasing the button exits drag and disables that arm (state 0),
// and the session disconnects when no arm is dragged anymore.
//
// While a session is up this process holds the SDK connection (UDP 4730
// bound by OnLinkTo). Per vendor requirements do not run Platform or
// other SDK clients at the same time; control handoff is by on-demand
// take-over plus on-site agreement.
//
// Requires CAP_NET_RAW for the passive socket and runs against the
// controller SDK; deployment files live in deploy/cym-tianji-drag*.
#include "drag_service.hpp"
#include "drag.hpp"
#include "session_marker.hpp"
#include "ag_recovery.hpp"
#include "shared_telemetry.hpp"
#include "MarvinSDK.h"
#include "state.hpp"
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <poll.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>

namespace {
volatile sig_atomic_t done = 0;
void stop(int) { done = 1; }
uint64_t ms(clockid_t clock) { timespec t; clock_gettime(clock, &t); return uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000; }
bool number(const char* s, long low, long high, long& result) {
    errno = 0; char* end = NULL; long n = std::strtol(s, &end, 10);
    if (errno || !s[0] || !end || *end || n < low || n > high) return false;
    result = n; return true;
}

// Real SDK operations for the service core.
struct SdkDragArmOps : public drag_svc::DragArmOps {
    std::ostream& log;
    SessionMarker* marker;
    unsigned char ip[4];
    bool shared_session;
    SdkDragArmOps(std::ostream& l, const unsigned char addr[4], SessionMarker* m = NULL)
        : log(l), marker(m), shared_session(false) {
        for (int i = 0; i < 4; ++i) ip[i] = addr[i];
    }
    bool begin_session() { return marker && marker->begin(); }
    bool complete_session() { return marker && marker->complete(); }
    bool link() {
        if (shared_session) return true;
        int order = -1;
        if (CheckSDKTypeCompat(&order) < 0) {
            log << "ERROR SDK type compatibility=" << order << "\n";
            return false;
        }
        return OnLinkTo(ip[0], ip[1], ip[2], ip[3]);
    }
    bool release() { return shared_session || OnRelease(); }
    bool open_shared() {
        if (!link()) return false;
        shared_session = true;
        return true;
    }
    bool close_shared() {
        if (!shared_session) return true;
        shared_session = false;
        return OnRelease();
    }
    // Command-only: the service core confirms outcomes from passive
    // samples, never from the SDK receive path.
    bool send_position(int arm) { return send_arm_position(log, arm); }
    bool send_mode(int arm) { return send_arm_mode(log, arm); }
    bool send_drag_on(int arm) { return send_arm_drag_on(log, arm); }
    bool send_drag_off(int arm) { return send_arm_drag_off(log, arm); }
    bool send_idle(int arm) { return send_arm_idle(log, arm); }
    // Used only by --force-exit (runs right after link, receive is fresh).
    bool read(DCSS& d) { std::memset(&d, 0, sizeof(d)); return OnGetBuf(&d); }
};

// Passive packet source: decodes FX/DCSS frames from the controller and
// feeds button events into the service. One spin() call handles one poll
// window; result: -1 fatal, 0 nothing, 1 frame fed to the service,
// 2 packet consumed but not fed (junk or older than stale_ms). Drains
// must keep consuming on 2: on 'any' the stream is duplicated per
// interface and a single junk frame at the queue head would otherwise
// starve every later drain.
struct PassiveSource {
    int fd;
    uint32_t source;
    uint64_t stale_ms;
    tianji_passive::ButtonTracker trackers[2];

    PassiveSource(int socket_fd, uint32_t source_addr, uint64_t stale)
        : fd(socket_fd), source(source_addr), stale_ms(stale),
          trackers{tianji_passive::ButtonTracker(stale), tianji_passive::ButtonTracker(stale)} {}

    int spin(int timeout_ms, drag_svc::DragService& svc) {
        const uint64_t now = ms(CLOCK_MONOTONIC);
        for (int i = 0; i < 2; ++i) {
            const tianji_passive::Event e = trackers[i].expire(now);
            if (e != tianji_passive::NONE) svc.on_passive(i, e, now);
        }
        pollfd pfd = {fd, POLLIN, 0};
        const int rc = poll(&pfd, 1, timeout_ms);
        if (rc < 0) { if (errno == EINTR) return 0; std::perror("poll"); return -1; }
        if (rc == 0) return 0;
        if (!(pfd.revents & POLLIN)) { std::fprintf(stderr, "packet socket error\n"); return -1; }
        uint8_t bytes[65536]; char ancillary[CMSG_SPACE(sizeof(timespec))];
        iovec iov = {bytes, sizeof(bytes)}; msghdr msg; std::memset(&msg, 0, sizeof(msg));
        msg.msg_iov = &iov; msg.msg_iovlen = 1; msg.msg_control = ancillary; msg.msg_controllen = sizeof(ancillary);
        const ssize_t count = recvmsg(fd, &msg, 0);
        if (count < 0) { if (errno == EINTR) return 0; std::perror("recvmsg"); return -1; }
        if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) return 2;
        bool has_timestamp = false; uint64_t packet_ms = 0;
        for (cmsghdr* c = CMSG_FIRSTHDR(&msg); c; c = CMSG_NXTHDR(&msg, c)) {
            if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPNS &&
                c->cmsg_len >= CMSG_LEN(sizeof(timespec))) {
                timespec t; std::memcpy(&t, CMSG_DATA(c), sizeof(t));
                if (t.tv_sec >= 0 && t.tv_nsec >= 0 && t.tv_nsec < 1000000000) {
                    packet_ms = uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000;
                    has_timestamp = true;
                }
            }
        }
        const uint64_t realtime = ms(CLOCK_REALTIME);
        // Kernel receive timestamps discard stale buffered data; realtime jumps yield unknown.
        if (!has_timestamp || packet_ms > realtime || realtime - packet_ms > stale_ms) return 2;
        tianji_passive::Sample sample;
        if (!tianji_passive::decode_ethernet(bytes, static_cast<std::size_t>(count), source, sample)) return 2;
        const uint64_t event_ms = ms(CLOCK_MONOTONIC);
        for (int i = 0; i < 2; ++i) {
            // Every frame feeds the state truth, not just the edges.
            svc.on_passive_sample(i, sample.arms[i], event_ms);
            const tianji_passive::Event e = trackers[i].expire(event_ms);
            if (e != tianji_passive::NONE) svc.on_passive(i, e, event_ms);
            const tianji_passive::Event u = trackers[i].update(sample.arms[i], event_ms);
            if (u != tianji_passive::NONE) svc.on_passive(i, u, event_ms);
        }
        return 1;
    }
};
}

// Manual handling: pull arm(s) out of a stuck drag session (state 3 left
// behind when a fault abort could not complete its exit). Verifies fresh
// feedback first, exits drag where present, then requests state 0.
int run_force_exit(const char* which, const unsigned char ip[4]) {
    int arms[2] = {0, 0};
    if (std::strcmp(which, "left") == 0) arms[0] = 1;
    else if (std::strcmp(which, "right") == 0) arms[1] = 1;
    else if (std::strcmp(which, "both") == 0) { arms[0] = 1; arms[1] = 1; }
    else { std::fprintf(stderr, "--force-exit: expected left|right|both\n"); return 2; }

    SdkDragArmOps ops(std::cout, ip);
    if (!ops.link()) { std::fprintf(stderr, "ERROR SDK link failed\n"); return 1; }
    long prev[2] = {-1, -1};
    bool adv[2] = {false, false};
    bool fresh = false;
    for (int k = 0; k < 50; ++k) {  // up to 5 s for both arms to stream
        DCSS d;
        if (ops.read(d)) {
            for (int i = 0; i < 2; ++i) {
                const long s = d.m_Out[i].m_OutFrameSerial;
                if (s > 0 && prev[i] > 0 && s != prev[i]) adv[i] = true;
                prev[i] = s;
            }
            if (adv[0] && adv[1]) { fresh = true; break; }
        }
        usleep(100000);
    }
    if (!fresh) {
        std::cout << "ERROR force-exit: feedback not fresh; nothing sent\n";
        ops.release();
        return 1;
    }
    bool ok = true;
    for (int arm = 0; arm < 2; ++arm) {
        if (!arms[arm]) continue;
        DCSS a, b;
        if (!ops.read(a)) { ok = false; break; }
        usleep(300000);
        if (!ops.read(b)) { ok = false; break; }
        const int st = b.m_State[arm].m_CurState;
        const int drag = b.m_In[arm].m_DragSpType;
        std::cout << "force-exit arm=" << (arm ? "right/B" : "left/A")
                  << " state=" << st << " drag=" << drag
                  << " error=" << b.m_State[arm].m_ERRCode << std::endl;
        if (b.m_State[arm].m_ERRCode != 0 || st == 100) {
            std::cout << "ERROR arm has a fault; clear it before force-exit\n";
            ok = false;
        } else if (st == 3) {
            if (drag == 1 && !exit_arm_drag(std::cout, arm)) { ok = false; continue; }
            if (!idle_arm(std::cout, arm)) ok = false;
        } else if (st == 0 || st == 1) {
            std::cout << "arm already in state " << st << "; nothing to exit\n";
        } else {
            std::cout << "ERROR unexpected state; not sending anything\n";
            ok = false;
        }
    }
    if (!ops.release()) std::cout << "ERROR SDK release failed\n";
    return ok ? 0 : 1;
}

int main(int argc, char** argv) {
    // Line-flush stdout immediately: Upstart redirects it to a file and
    // std::endl in drag.cpp would otherwise be the only flush point.
    std::cout.setf(std::ios::unitbuf);
    const char* source = "192.168.1.190";
    const char* controller = "192.168.1.190";
    const char* iface = "any";
    const char* guard_path = "/mnt/cym-tianji-drag/etc/drag.pending";
    long stale_ms = 1000, duration_s = 0;
    bool manage_grippers = false;
    bool enable_telemetry = false;
    const char* force_exit = NULL;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--force-exit") && i + 1 < argc) force_exit = argv[++i];
        else if (!std::strcmp(argv[i], "--grippers")) manage_grippers = true;
        else if (!std::strcmp(argv[i], "--telemetry")) enable_telemetry = true;
        else if (!std::strcmp(argv[i], "--source") && i + 1 < argc) source = argv[++i];
        else if (!std::strcmp(argv[i], "--controller-ip") && i + 1 < argc) controller = argv[++i];
        else if (!std::strcmp(argv[i], "--interface") && i + 1 < argc) iface = argv[++i];
        else if (!std::strcmp(argv[i], "--guard-file") && i + 1 < argc) guard_path = argv[++i];
        else if (!std::strcmp(argv[i], "--stale-ms") && i + 1 < argc) { if (!number(argv[++i], 50, 60000, stale_ms)) return 2; }
        else if (!std::strcmp(argv[i], "--duration") && i + 1 < argc) { if (!number(argv[++i], 1, 86400, duration_s)) return 2; }
        else if (!std::strcmp(argv[i], "--help")) {
            std::puts("Usage: button_drag_service [--source IPv4] [--controller-ip IPv4] "
                      "[--interface any|NAME] [--stale-ms N] [--duration S] [--guard-file FILE] [--grippers] [--telemetry]\n"
                      "       button_drag_service --force-exit left|right|both "
                      "[--controller-ip IPv4]   (manual handling: pull an arm out of\n"
                      "                          a stuck drag session, then state 0)");
            return 0;
        } else { std::fprintf(stderr, "Invalid argument; use --help\n"); return 2; }
    }
    in_addr source_addr;
    if (inet_pton(AF_INET, source, &source_addr) != 1) { std::fprintf(stderr, "Invalid source IPv4\n"); return 2; }
    unsigned char controller_ip[4];
    if (inet_pton(AF_INET, controller, controller_ip) != 1) { std::fprintf(stderr, "Invalid controller IPv4\n"); return 2; }
    const uint32_t endian = 1;
    if (*reinterpret_cast<const uint8_t*>(&endian) != 1) { std::fprintf(stderr, "Unsupported byte order\n"); return 2; }

    if (force_exit) return run_force_exit(force_exit, controller_ip);
    if (enable_telemetry && !manage_grippers) {
        std::fprintf(stderr, "--telemetry requires --grippers and a trusted controller network\n");
        return 2;
    }

    const int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) { std::perror("socket (requires CAP_NET_RAW)"); return 1; }
    sockaddr_ll addr; std::memset(&addr, 0, sizeof(addr));
    addr.sll_family = AF_PACKET; addr.sll_protocol = htons(ETH_P_ALL);
    if (std::strcmp(iface, "any") != 0) {
        addr.sll_ifindex = if_nametoindex(iface);
        if (!addr.sll_ifindex) { std::fprintf(stderr, "Unknown interface\n"); close(fd); return 2; }
    }
    if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) { std::perror("bind"); close(fd); return 1; }
    int enabled = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPNS, &enabled, sizeof(enabled)) < 0) {
        std::perror("SO_TIMESTAMPNS"); close(fd); return 1;
    }
    // 'any' delivers the local stream once per interface (~2x); size the
    // queue so a blocking section inside the service cannot overflow it.
    int rcvbuf = 4 * 1024 * 1024;
    setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    ::signal(SIGINT, stop); ::signal(SIGTERM, stop);

    std::printf("button drag service: observing source=%s interface=%s stale_ms=%ld; SDK=%s\n",
                source, iface, stale_ms, manage_grippers ? "shared" : "on-demand");
    std::fflush(stdout);

    SessionMarker marker(guard_path);
    if (access(guard_path, F_OK) == 0)
        std::fprintf(stderr, "ERROR pending session marker exists; requests will be rejected: %s\n", guard_path);
    SdkDragArmOps ops(std::cout, controller_ip, &marker);
    std::unique_ptr<AgRecovery> left_gripper, right_gripper;
    std::unique_ptr<SharedTelemetry> telemetry;
    uint64_t next_telemetry_attempt = 0;
    if (manage_grippers) {
        if (!ops.open_shared()) { std::fprintf(stderr, "ERROR shared SDK link failed\n"); close(fd); return 1; }
        // Suppress the SDK's per-485-frame prints. Our state machine logs
        // connection, transaction failures, recovery and homing transitions.
        OnLocalLogOff();
        left_gripper.reset(new AgRecovery('A', std::cout, std::string(guard_path) + ".left-gripper"));
        right_gripper.reset(new AgRecovery('B', std::cout, std::string(guard_path) + ".right-gripper"));
        std::puts("shared SDK session active; gripper recovery enabled");
    }
    const auto update_telemetry = [&](uint64_t now) {
        if (!enable_telemetry) return;
        if (!telemetry && now >= next_telemetry_attempt) {
            next_telemetry_attempt = now + 30000;
            try {
                telemetry.reset(new SharedTelemetry(controller, 5761, *left_gripper, *right_gripper));
                telemetry->start();
                std::printf("read-only telemetry listening on %s:5761; trusted network only\n", controller);
            } catch (const std::exception& exc) {
                std::fprintf(stderr, "ERROR telemetry unavailable: %s\n", exc.what());
                telemetry.reset();
            }
        }
        if (telemetry && !telemetry->tick(now)) {
            std::fprintf(stderr, "ERROR telemetry publish failed; retrying later\n");
            telemetry.reset();
            next_telemetry_attempt = now + 30000;
        }
    };
    drag_svc::Options opt;
    drag_svc::DragService svc(ops, std::cout, opt);
    PassiveSource passive(fd, source_addr.s_addr, static_cast<uint64_t>(stale_ms));
    drag_svc::DragService* svc_ptr = &svc;
    // While the service blocks inside activation/exit, drain buffered
    // passive packets so a second press or release is not lost.
    svc.set_drain([&passive, svc_ptr, &left_gripper, &right_gripper, &update_telemetry]() {
        const uint64_t now = ms(CLOCK_MONOTONIC);
        if (left_gripper) left_gripper->tick(now);
        if (right_gripper) right_gripper->tick(now);
        update_telemetry(now);
        // Keep consuming through junk/expired frames (r == 2): the queue
        // must drain faster than the ~1.7k/s duplicated stream or aged
        // frames start failing the timestamp check and feeds freeze.
        for (int k = 0; k < 256; ++k) {
            const int r = passive.spin(0, *svc_ptr);
            if (r < 1) break;
            if (done) break;
        }
    });

    const uint64_t start = ms(CLOCK_MONOTONIC);
    while (!done) {
        const uint64_t now = ms(CLOCK_MONOTONIC);
        if (duration_s && now - start >= uint64_t(duration_s) * 1000) break;
        const int r = passive.spin(100, svc);
        if (r < 0) { svc.shutdown(ms(CLOCK_MONOTONIC)); ops.close_shared(); close(fd); return 1; }
        if (left_gripper) left_gripper->tick(now);
        if (right_gripper) right_gripper->tick(now);
        update_telemetry(now);
        svc.tick(ms(CLOCK_MONOTONIC));
    }
    svc.shutdown(ms(CLOCK_MONOTONIC));
    const bool released = ops.close_shared();
    close(fd);
    std::puts("button drag service stopped");
    return released ? 0 : 1;
}
