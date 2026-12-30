// Shared controller service: one SDK owner runs button-triggered drag,
// gripper recovery, telemetry, and optionally upper-computer motion control.
// A network worker queues requests; only this loop may issue SDK commands.
// Passive AF_PACKET feedback is used to guard mode transitions.
#include "drag_service.hpp"
#include "drag.hpp"
#include "session_marker.hpp"
#include "reboot_recovery.hpp"
#include "ag_recovery.hpp"
#include "shared_telemetry.hpp"
#include "control_server.hpp"
#include "control_protocol.hpp"
#include "control_coordinator.hpp"
#include "control_dispatch.hpp"
#include "control_motion_sdk.hpp"
#include "control_limits.hpp"
#include "service_runtime.hpp"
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
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <fstream>
#include <fcntl.h>
#include <sstream>
#include <memory>
#include <limits>

namespace {
bool matches_boot(const char* path, const std::string& boot) {
    std::ifstream input(path);
    std::string line;
    return !boot.empty() && std::getline(input, line) && line == boot && input.peek() == EOF;
}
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
    control::ControlArbiter* arbiter = nullptr;
    const drag_svc::DragService* service = nullptr;
    std::uint64_t drag_epoch = 0;
    SdkDragArmOps(std::ostream& l, const unsigned char addr[4], SessionMarker* m = NULL)
        : log(l), marker(m), shared_session(false) {
        for (int i = 0; i < 4; ++i) ip[i] = addr[i];
    }
    bool begin_session() {
        drag_epoch = arbiter ? arbiter->drag_write_epoch() : 0;
        return drag_epoch && marker && marker->begin();
    }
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
    control::WriteFence drag_fence(int arm, bool entry) {
        const auto epoch = drag_epoch;
        return [this, arm, entry, epoch](const control::SdkWrite& send) {
            using control::Submit;
            if (done || !epoch || !arbiter || epoch != arbiter->drag_write_epoch() ||
                !service || !service->permits_write(arm, entry, ms(CLOCK_MONOTONIC)))
                return Submit::RejectedBeforeSend;
            return send() ? Submit::Accepted : Submit::OutcomeUnknown;
        };
    }
    bool send_position(int arm) { return send_arm_position(log, arm, drag_fence(arm, true)); }
    bool send_mode(int arm) { return send_arm_mode(log, arm, drag_fence(arm, true)); }
    bool send_drag_on(int arm) { return send_arm_drag_on(log, arm, drag_fence(arm, true)); }
    bool send_drag_off(int arm) { return send_arm_drag_off(log, arm, drag_fence(arm, false)); }
    bool send_idle(int arm) { return send_arm_idle(log, arm, drag_fence(arm, false)); }
    // Recovery remains disabled: OnClearSet only resets the SDK send buffer;
    // it does not fence pending commands in the controller.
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

    int spin(int timeout_ms, drag_svc::DragService& svc, reboot_recovery::Gate* recovery = nullptr) {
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
        const uint64_t age_ms = realtime - packet_ms;
        if (age_ms > event_ms) return 2;
        const uint64_t sample_ms = event_ms - age_ms;
        for (int i = 0; i < 2; ++i) {
            // Every frame feeds the state truth, not just the edges.
            svc.on_passive_sample(i, sample.arms[i], sample_ms);
            const auto& a = sample.arms[i];
            if (recovery) recovery->observe(i, {a.serial, a.mode, a.error, a.button, a.drag, a.vel_max}, sample_ms);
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
    // Separate maintenance path; callers must arrange exclusive SDK access.
    const control::WriteFence maintenance = [](const control::SdkWrite& send) {
        if (done) return control::Submit::RejectedBeforeSend;
        return send() ? control::Submit::Accepted : control::Submit::OutcomeUnknown;
    };
    bool ok = true;
    for (int arm = 0; arm < 2; ++arm) {
        if (!arms[arm]) continue;
        DCSS a, b;
        if (!ops.read(a)) { ok = false; break; }
        usleep(300000);
        if (!ops.read(b)) { ok = false; break; }
        bool stationary = a.m_Out[arm].m_OutFrameSerial != b.m_Out[arm].m_OutFrameSerial &&
                          a.m_Out[arm].m_TipDI == 0 && b.m_Out[arm].m_TipDI == 0;
        for (int j = 0; j < 7; ++j) {
            const double va = a.m_Out[arm].m_FB_Joint_Vel[j];
            const double vb = b.m_Out[arm].m_FB_Joint_Vel[j];
            stationary = stationary && std::isfinite(va) && std::isfinite(vb) &&
                         std::fabs(va) <= 0.5 && std::fabs(vb) <= 0.5;
        }
        if (!stationary) {
            std::cout << "ERROR force-exit: button, motion or feedback precheck failed for arm=" << arm << "\n";
            ok = false; continue;
        }
        const int st = b.m_State[arm].m_CurState;
        const int drag = b.m_In[arm].m_DragSpType;
        std::cout << "force-exit arm=" << (arm ? "right/B" : "left/A")
                  << " state=" << st << " drag=" << drag
                  << " error=" << b.m_State[arm].m_ERRCode << std::endl;
        if (b.m_State[arm].m_ERRCode != 0 || st == 100) {
            std::cout << "ERROR arm has a fault; clear it before force-exit\n";
            ok = false;
        } else if (st == 3) {
            if (drag == 1 && !exit_arm_drag(std::cout, arm, maintenance)) { ok = false; continue; }
            if (!idle_arm(std::cout, arm, maintenance)) ok = false;
        } else if (st == 1) {
            // Recovery explicitly requests idle; mode 1 is not yet idle.
            if (!idle_arm(std::cout, arm, maintenance)) ok = false;
        } else if (st == 0) {
            std::cout << "arm already in state 0; nothing to exit\n";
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
    const char* trace_path = nullptr;
    long stale_ms = 1000, duration_s = 0, telemetry_hz = SharedTelemetry::kDefaultRateHz;
    const char* telemetry_rate_source = "binary-default";
    bool manage_grippers = false;
    bool allow_boot_home = false;
    bool enable_telemetry = false;
    bool enable_control = false;
    bool button_drag_enabled = true;
    const char* force_exit = NULL;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--force-exit") && i + 1 < argc) force_exit = argv[++i];
        else if (!std::strcmp(argv[i], "--grippers")) manage_grippers = true;
        else if (!std::strcmp(argv[i], "--allow-boot-gripper-home")) allow_boot_home = true;
        else if (!std::strcmp(argv[i], "--telemetry")) enable_telemetry = true;
        else if (!std::strcmp(argv[i], "--telemetry-hz") && i + 1 < argc) {
            if (!number(argv[++i], 20, 1000, telemetry_hz) ||
                (telemetry_hz != 20 && telemetry_hz != 200 && telemetry_hz != 500 && telemetry_hz != 1000)) {
                std::fprintf(stderr, "--telemetry-hz must be 20, 200, 500 or 1000\n"); return 2;
            }
            enable_telemetry = true;
            telemetry_rate_source = "argument";
        }
        else if (!std::strcmp(argv[i], "--control")) enable_control = true;
        else if (!std::strcmp(argv[i], "--no-button-drag")) button_drag_enabled = false;
        else if (!std::strcmp(argv[i], "--source") && i + 1 < argc) source = argv[++i];
        else if (!std::strcmp(argv[i], "--controller-ip") && i + 1 < argc) controller = argv[++i];
        else if (!std::strcmp(argv[i], "--interface") && i + 1 < argc) iface = argv[++i];
        else if (!std::strcmp(argv[i], "--guard-file") && i + 1 < argc) guard_path = argv[++i];
        else if (!std::strcmp(argv[i], "--stale-ms") && i + 1 < argc) { if (!number(argv[++i], 50, 60000, stale_ms)) return 2; }
        else if (!std::strcmp(argv[i], "--schedule-trace") && i + 1 < argc) trace_path = argv[++i];
        else if (!std::strcmp(argv[i], "--duration") && i + 1 < argc) { if (!number(argv[++i], 1, 86400, duration_s)) return 2; }
        else if (!std::strcmp(argv[i], "--help")) {
            std::puts("Usage: button_drag_service [--source IPv4] [--controller-ip IPv4] "
                      "[--interface any|NAME] [--stale-ms N] [--duration S] [--schedule-trace NEW_CSV] [--guard-file FILE] [--grippers] [--allow-boot-gripper-home] [--telemetry] [--telemetry-hz 20|200|500|1000] [--control] [--no-button-drag]\n"
                      "       button_drag_service --force-exit left|right|both "
                      "[--controller-ip IPv4]   (manual handling: pull an arm out of\n"
                      "                          a stuck drag session, then state 0)\n"
                      "Telemetry target defaults to 500 Hz when --telemetry is enabled; this is not a measured rate.");
            return 0;
        } else { std::fprintf(stderr, "Invalid argument; use --help\n"); return 2; }
    }
    in_addr source_addr;
    if (inet_pton(AF_INET, source, &source_addr) != 1) { std::fprintf(stderr, "Invalid source IPv4\n"); return 2; }
    unsigned char controller_ip[4];
    if (inet_pton(AF_INET, controller, controller_ip) != 1) { std::fprintf(stderr, "Invalid controller IPv4\n"); return 2; }
    const uint32_t endian = 1;
    if (*reinterpret_cast<const uint8_t*>(&endian) != 1) { std::fprintf(stderr, "Unsupported byte order\n"); return 2; }

    if (force_exit && !button_drag_enabled) {
        std::fprintf(stderr, "--no-button-drag cannot be combined with --force-exit\n");
        return 2;
    }
    if (force_exit && trace_path) {
        std::fprintf(stderr, "--schedule-trace cannot be combined with --force-exit\n");
        return 2;
    }
    if (allow_boot_home && (!manage_grippers || force_exit)) return 2;
    if (force_exit) return run_force_exit(force_exit, controller_ip);
    if ((enable_telemetry || enable_control) && !manage_grippers) {
        std::fprintf(stderr, "--telemetry/--control require --grippers and a trusted controller network\n");
        return 2;
    }

    std::unique_ptr<control::ScheduleTrace> trace;
    if (trace_path) trace.reset(new control::ScheduleTrace(65536));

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

    const std::string boot = SessionMarker::boot_id();
    const bool passed = matches_boot("/run/cym-tianji-startup.passed", boot);
    const std::string motion_marker_path = std::string(guard_path) + ".motion";
    SessionMarker marker(guard_path, boot, "drag");
    const auto drag_marker = SessionMarker::inspect(guard_path, boot, "drag");
    const auto move_marker = SessionMarker::inspect(motion_marker_path, boot, "move");
    // This independent evidence is not produced by startup or by the reset tool.
    const bool fenced = manage_grippers && matches_boot("/run/cym-tianji-reboot-fenced", boot);
    reboot_recovery::Gate recovery(passed, fenced, drag_marker, move_marker, [&](const char* kind) {
        const std::string path = std::strcmp(kind, "drag") == 0 ? guard_path : motion_marker_path;
        const bool archived = SessionMarker::archive_previous(path, boot, kind);
        std::fprintf(stderr, "startup_recovery kind=%s marker=%s archived=%d\n", kind, path.c_str(), archived);
        return archived;
    });
    if (manage_grippers && !passed) {
        std::fprintf(stderr, "ERROR startup_pass_missing; shared SDK not opened\n");
        close(fd); return 1;
    }
    SdkDragArmOps ops(std::cout, controller_ip, &marker);
    std::unique_ptr<AgRecovery> left_gripper, right_gripper;
    std::unique_ptr<SharedTelemetry> telemetry;
    if (manage_grippers) {
        if (!ops.open_shared()) { std::fprintf(stderr, "ERROR shared SDK link failed\n"); close(fd); return 1; }
        // Suppress the SDK's per-485-frame prints. Our state machine logs
        // connection, transaction failures, recovery and homing transitions.
        OnLocalLogOff();
        left_gripper.reset(new AgRecovery('A', std::cout, std::string(guard_path) + ".left-gripper",
                                           "/run/cym-tianji-gripper-A-home." + boot));
        right_gripper.reset(new AgRecovery('B', std::cout, std::string(guard_path) + ".right-gripper",
                                            "/run/cym-tianji-gripper-B-home." + boot));
        std::printf("shared SDK session active; gripper boot home permission=%d\n", allow_boot_home);

    }
    drag_svc::Options opt;
    opt.button_drag_enabled = button_drag_enabled;
    std::printf("button drag activation: %s\n", button_drag_enabled ? "enabled" : "disabled");
    control::ControlArbiter arbiter;
    drag_svc::DragService svc(arbiter, ops, std::cout, opt);
    svc.set_trace(trace.get());
    ops.arbiter = &arbiter;
    ops.service = &svc;
    svc.set_startup_block(!passed ? "startup_pass_missing" : recovery.reason());
    if (svc.startup_block())
        std::fprintf(stderr, "control_blocked reason=%s drag_marker=%d move_marker=%d\n",
                     svc.startup_block(), int(drag_marker), int(move_marker));
    std::unique_ptr<ControlServer> control_server;
    std::unique_ptr<control::SdkMotionOps> motion_ops;
    std::unique_ptr<control::ControlCoordinator> coordinator;
    if (enable_control) {
        control::JointLimits limits = {};
        std::string error;
        // Slow commissioning limit; values are taken from the installed model.
        if (!control::load_controller_limits("/mnt/FUSION/Config/cfg/robot.ini", 3, 2, limits, error)) {
            std::fprintf(stderr, "ERROR motion control unavailable: %s\n", error.c_str());
        } else {
            try {
                control_server.reset(new ControlServer(5762));
                control_server->set_trace(trace.get());
                control_server->start();
                motion_ops.reset(new control::SdkMotionOps(svc, arbiter,
                    [&control_server](std::uint64_t generation, const control::SdkWrite& send) {
                        return control_server->submit_for_connection(generation, send);
                    }, [] { return done ? std::numeric_limits<std::uint64_t>::max() : ms(CLOCK_MONOTONIC); }, limits, motion_marker_path, guard_path, std::cout,
                                                            left_gripper.get(), right_gripper.get(), boot));
                coordinator.reset(new control::ControlCoordinator(arbiter, *motion_ops,
                    [&control_server](const control_protocol::Result& result, std::uint64_t generation) {
                        std::string line;
                        if (!control_protocol::serialize_result(result,line)) {
                            std::fprintf(stderr, "ERROR control_result_encoding generation=%llu sequence=%llu\n",
                                         static_cast<unsigned long long>(generation), result.sequence);
                            control_server->disconnect_client(generation);
                            return false;
                        }
                        return control_server->send_result(line,generation,result.trace_id);
                    }, 6000, &std::cout, [&control_server](std::uint64_t generation) {
                        control_server->disconnect_client(generation);
                    }));
                coordinator->set_trace(trace.get());
                std::puts("motion control listening on 127.0.0.1:5762; SSH forwarding required");
            } catch (const std::exception& exc) {
                std::fprintf(stderr, "ERROR motion control unavailable: %s\n", exc.what());
                coordinator.reset(); motion_ops.reset(); control_server.reset();
            }
        }
    }
    PassiveSource passive(fd, source_addr.s_addr, static_cast<uint64_t>(stale_ms));
    control::RuntimeHooks hooks;
    hooks.trace = trace.get();
    hooks.clock = [] { return ms(CLOCK_MONOTONIC); };
    hooks.stopping = [] { return done != 0; };
    hooks.poll_passive = [&](int timeout, bool) { return passive.spin(timeout, svc, &recovery); };
    hooks.passive_source_failed = [&] { svc.passive_source_failed(); };
    hooks.recover_startup = [&](uint64_t updated_at) {
        if (passed && svc.startup_block()) {
            recovery.tick(updated_at);
            if (svc.startup_block() != recovery.reason()) {
                // Revoke before opening admission; a new session is required.
                if (!recovery.reason() && control_server) control_server->revoke_current_session();
                svc.set_startup_block(recovery.reason());
                std::fprintf(stderr, "startup_recovery result=%s\n", recovery.reason() ? recovery.reason() : "new_requests_only");
            }
        }
    };
    hooks.tick_grippers = [&](uint64_t now) {
        if (!left_gripper || !right_gripper) return;
        const auto active = [&] { return left_gripper->home_active() || right_gripper->home_active(); };
        const control::WriteFence permission = [&](const control::SdkWrite& write) {
            using control::Submit;
            // A late service start must not initiate unexpected boot movement.
            constexpr uint64_t kBootHomeWindowMs = 180000;
            if (!allow_boot_home || !passed || done || now >= kBootHomeWindowMs || active() || svc.admission_block() ||
                svc.phase() != drag_svc::OBSERVE || arbiter.state() != control::State::Idle ||
                (coordinator && coordinator->state() != control::State::Idle) ||
                left_gripper->home_uncertain() || right_gripper->home_uncertain())
                return Submit::RejectedBeforeSend;
            for (int i = 0; i < 2; ++i) {
                tianji_passive::ArmSample arm;
                if (!svc.passive_snapshot(i, now, arm, 200) || arm.mode || arm.error || arm.button || arm.drag ||
                    !std::isfinite(arm.vel_max) || arm.vel_max < 0 || arm.vel_max > 0.5)
                    return Submit::RejectedBeforeSend;
            }
            return write() ? Submit::Accepted : Submit::OutcomeUnknown;
        };
        const bool was_active = active();
        left_gripper->tick(now, permission);
        right_gripper->tick(now, permission);
        if (!was_active && active() && control_server) control_server->revoke_current_session();
        svc.set_gripper_home_active(active());
    };
    if (enable_telemetry) {
        hooks.start_telemetry = [&] {
            try {
                telemetry.reset(new SharedTelemetry(controller, 5761, *left_gripper, *right_gripper,
                                                    static_cast<unsigned int>(telemetry_hz)));
                telemetry->set_trace(trace.get());
                telemetry->start();
                std::printf("read-only telemetry listening on %s:5761; target_hz=%ld period_ms=%ld source=%s; trusted network only\n",
                            controller, telemetry_hz, 1000L / telemetry_hz, telemetry_rate_source);
                std::fflush(stdout);
                return true;
            } catch (const std::exception& exc) {
                std::fprintf(stderr, "ERROR telemetry unavailable: %s\n", exc.what());
                telemetry.reset();
                return false;
            }
        };
        hooks.publish_telemetry = [&](uint64_t now) {
            if (telemetry->tick(now)) return true;
            std::fprintf(stderr, "ERROR telemetry publish failed; retrying later\n");
            return false;
        };
        hooks.stop_telemetry = [&] { telemetry.reset(); };
    }
    hooks.control_available = [&] { return coordinator && control_server; };
    hooks.consume_disconnect = [&] {
        std::uint64_t generation = 0;
        if (control_server->take_disconnect(generation)) coordinator->disconnect(generation);
    };
    hooks.observe_idle_motion = [&](uint64_t now) {
        if (coordinator->state() != control::State::Idle) return false;
        motion_ops->observe(now);
        return true;
    };
    const auto control_clock = hooks.clock;
    hooks.dispatch = [&] { control::dispatch_control(*control_server, *coordinator, control_clock, std::cout); };
    hooks.tick_control = [&](uint64_t now) { coordinator->tick(now); };
    hooks.tick_drag = [&](uint64_t now) { svc.tick(now); };
    hooks.shutdown_control = [&] { if (coordinator) coordinator->shutdown(); };
    hooks.stop_control = [&] { if (control_server) control_server->stop(); };
    hooks.shutdown_drag = [&](uint64_t now) { svc.shutdown(now); };
    hooks.release_sdk = [&] { return ops.close_shared(); };
    hooks.read_capabilities = [&](uint64_t now) {
        control::ServiceCapabilities facts;
        facts.startup_passed = passed;
        facts.sdk_shared = ops.shared_session;
        facts.button_configured = button_drag_enabled;
        facts.telemetry_configured = enable_telemetry;
        facts.control_configured = enable_control;
        facts.startup_block = svc.startup_block();
        if (const auto* reason = svc.admission_block()) facts.motion_block = facts.drag_block = reason;
        for (int i = 0; i < 2; ++i) {
            tianji_passive::ArmSample sample;
            facts.passive_arm_fresh[i] = svc.passive_snapshot(i, now, sample, 200);
            if (facts.passive_arm_fresh[i] && sample.error) facts.motion_block = facts.drag_block = "arm_alarm";
        }
        const AgRecovery* grippers[] = {left_gripper.get(), right_gripper.get()};
        for (int i = 0; i < 2; ++i) {
            const auto* g = grippers[i];
            facts.gripper_read_ready[i] = g && g->state() == AgRecovery::READY && g->received_ms() &&
                now >= g->received_ms() && now - g->received_ms() <= 500;
        }
        if (arbiter.state() == control::State::FaultLatched) facts.motion_block = facts.drag_block = "fault_latched";
        else if (arbiter.state() != control::State::Idle && !facts.motion_block)
            facts.motion_block = facts.drag_block = "ownership_busy";
        return facts;
    };
    hooks.report_capabilities = [](const control::ServiceCapabilities& c) {
        std::printf("capabilities startup_passed=%d startup_block=%s sdk_shared=%d passive=%d left_fresh=%d right_fresh=%d "
                    "telemetry_configured=%d telemetry_available=%d control_configured=%d control_available=%d "
                    "left_gripper_ready=%d right_gripper_ready=%d motion_block=%s drag_block=%s\n",
                    c.startup_passed, c.startup_block ? c.startup_block : "none", c.sdk_shared, c.passive_source,
                    c.passive_arm_fresh[0], c.passive_arm_fresh[1], c.telemetry_configured, c.telemetry_available,
                    c.control_configured, c.control_available, c.gripper_read_ready[0], c.gripper_read_ready[1],
                    c.motion_block ? c.motion_block : "none_known", c.drag_block ? c.drag_block : "none_known");
    };
    control::ServiceRuntime runtime(std::move(hooks));

    const int result = runtime.run(uint64_t(duration_s) * 1000);
    close(fd);
    std::puts("button drag service stopped");
    if (trace) {
        // This is deliberately after shutdown/join and SDK release. Never
        // overwrite an existing file, including any recovery marker.
        const int output_fd = ::open(trace_path, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
        if (output_fd < 0) { std::perror("schedule trace output"); return 1; }
        FILE* output = ::fdopen(output_fd, "w");
        if (!output) { ::close(output_fd); std::perror("schedule trace output"); return 1; }
        std::ostringstream csv;
        trace->dump(csv);
        const auto bytes = csv.str();
        const bool written = std::fwrite(bytes.data(), 1, bytes.size(), output) == bytes.size();
        if (std::fclose(output) != 0 || !written) {
            std::fprintf(stderr, "ERROR incomplete schedule trace: %s\n", trace_path);
            return 1;
        }
    }
    return result;
}
