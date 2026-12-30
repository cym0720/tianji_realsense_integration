// Production Runtime + real TCP on 127.0.0.1. Only devices and, where
// declared, the admission clock are replaced. No vendor SDK is linked.
#include "control_coordinator.hpp"
#include "control_dispatch.hpp"
#include "control_server.hpp"
#include "drag_service.hpp"
#include "service_runtime.hpp"
#include "shared_telemetry.hpp"
#include "status_server.hpp"
#include "MarvinSDK.h"
#include <arpa/inet.h>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

// Hardware boundary only: the owner reads independently advancing arm counters.
static DCSS status_feedback;
bool OnGetBuf(DCSS* out) { *out = status_feedback; return true; }
extern "C" {
long OnGetChDataA(unsigned char*, long*) { assert(false); return 0; }
long OnGetChDataB(unsigned char*, long*) { assert(false); return 0; }
bool OnSetChDataA(unsigned char*, long, long) { assert(false); return false; }
bool OnSetChDataB(unsigned char*, long, long) { assert(false); return false; }
}

namespace {
using namespace control;
using namespace control_protocol;
using namespace drag_svc;
using namespace std::chrono;
using Time = std::uint64_t;

struct Peer {
    int fd = -1;
    std::string token;
    explicit Peer(ControlServer& server) {
        fd = socket(AF_INET, SOCK_STREAM, 0);
        assert(fd >= 0);
        timeval timeout = {2, 0};
        assert(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(server.bound_port());
        assert(connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        const auto hello = line();
        assert(hello.size() == 39 && hello.compare(0, 6, "HELLO ") == 0);
        token = hello.substr(6, 32);
    }
    ~Peer() { close_now(); }
    void close_now() { if (fd >= 0) { close(fd); fd = -1; } }
    bool readable() const { pollfd p = {fd, POLLIN, 0}; return poll(&p, 1, 0) > 0; }
    bool eof() const { char c; return recv(fd, &c, 1, 0) == 0; }
    std::string line() const {
        std::string s;
        for (char c = 0; c != '\n';) {
            assert(recv(fd, &c, 1, 0) == 1 && s.size() < 512);
            s.push_back(c);
        }
        return s;
    }
    void send_line(const std::string& s) const {
        assert(send(fd, s.data(), s.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(s.size()));
    }
    void begin() const { send_line("BEGIN " + token + "\n"); }
    void target() const { send_line("TARGET " + token + " 1 0 0 0 0 0 0 0 0 0 0 0 0 0 0\n"); }
    Result result() const {
        Result r;
        assert(parse_result(line(), r) && r.session_id == token);
        return r;
    }
};

struct Motion : MotionOps {
    ControlServer* server = nullptr;
    ControlArbiter* arbiter = nullptr;
    DragService* drag = nullptr;
    int preparations = 0, writes = 0, attempts = 0, stops = 0, gripper_writes = 0;
    int pending_gripper_arm = -1;
    Submit gripper_submission = Submit::Busy;
    Time write_deadline = 0;
    bool marker = false, busy = false, withdraw = false, gripper = false;
    bool losing_receipt = false;
    bool reached = true;
    Submit submit(const SdkWrite& write) { return server->submit_for_connection(arbiter->active_generation(), write); }
    Snapshot snapshot(Time t) override {
        Snapshot s;
        for (int side = 0; side < 2; ++side) {
            tianji_passive::ArmSample raw;
            auto& a = s.arms[side];
            if (!drag) a.feedback_fresh = a.error_free = a.button_released = a.stationary = a.state_available = true;
            else if (drag->passive_snapshot(side, t, raw, 200)) {
                a.feedback_fresh = true;
                a.error_free = raw.error == 0;
                a.button_released = raw.button == 0;
                a.stationary = raw.vel_max == 0;
                a.state_available = raw.drag == 0;
                a.passive_serial = a.sdk_serial = raw.serial;
                a.mode = raw.mode;
            }
        }
        return s;
    }
    bool begin_marker() override { assert(!marker); return marker = true; }
    bool complete_marker() override { assert(marker); marker = false; return true; }
    bool prepare_position() override { ++preparations; return true; }
    bool position_ready(Time) override { return true; }
    bool healthy(Time now) override {
        const auto s = snapshot(now);
        return s.arms[0].feedback_fresh && s.arms[1].feedback_fresh && s.arms[0].error_free && s.arms[1].error_free;
    }
    bool validate_target(const double[2][7], Time) override { return true; }
    Submit send_target(const double[2][7], Time t) override {
        ++attempts;
        assert(t < write_deadline);
        if (busy) return Submit::Busy;
        if (withdraw) server->revoke_current_session();
        return submit([&] { ++writes; return !losing_receipt; });
    }
    void set_write_deadline(Time t) override { write_deadline = t; }
    bool at_target(Time) override { return reached; }
    bool motion_may_have_started() const override { return preparations > 0; }
    void request_stop() override { ++stops; }
    bool stopped_queue_drained() override { return false; }
    bool queue_gripper(int arm, unsigned short, Time) override {
        pending_gripper_arm = arm;
        return gripper = true;
    }
    GripperResult poll_gripper(int) override { return GripperResult::Pending; }
    void tick_gripper() {
        if (!gripper) return;
        // The transport fence runs even before the owner consumes the EOF.
        gripper_submission = submit([&] { ++gripper_writes; return true; });
        gripper = false;
    }
};

struct Arms : DragArmOps {
    ControlArbiter* arbiter = nullptr;
    DragService* drag = nullptr;
    std::thread::id owner = std::this_thread::get_id();
    Time at = 0, epoch = 0;
    tianji_passive::ArmSample sample[2] = {};
    bool linked = false, marked = false;
    int positions[2] = {}, modes[2] = {}, ons[2] = {}, offs[2] = {}, idles[2] = {};
    int resets = 0, mode_fault = -1, frozen = -1;
    int writes() const {
        return positions[0] + positions[1] + modes[0] + modes[1] + ons[0] + ons[1] +
               offs[0] + offs[1] + idles[0] + idles[1] + resets;
    }
    bool begin_session() override { assert(!marked); return marked = true; }
    bool complete_session() override { assert(marked && !linked); marked = false; return true; }
    bool link() override { assert(marked && !linked); epoch = arbiter->drag_write_epoch(); return linked = true; }
    bool release() override { assert(linked); linked = false; return true; }
    void verify(int side, bool entry) const {
        assert(owner == std::this_thread::get_id() && linked && marked);
        assert(epoch && epoch == arbiter->drag_write_epoch() && drag->permits_write(side, entry, at));
    }
    bool send_position(int side) override { verify(side, true); ++positions[side]; sample[side].mode = 1; return true; }
    bool send_mode(int side) override {
        verify(side, true); ++modes[side];
        if (mode_fault == side) { sample[side].mode = 100; sample[side].error = 6; }
        else { sample[side].mode = 3; sample[side].imp = 1; }
        return true;
    }
    bool send_drag_on(int side) override { verify(side, true); ++ons[side]; sample[side].drag = 1; return true; }
    bool send_drag_off(int side) override { verify(side, false); ++offs[side]; sample[side].drag = 0; return true; }
    bool send_idle(int side) override { verify(side, false); ++idles[side]; sample[side].mode = 0; return true; }
    bool recovery_allowed() const override { return mode_fault >= 0; }
    bool recovery_queue_drained() override { return true; }
    bool submit_fault_reset(int side) override {
        assert(side == mode_fault && owner == std::this_thread::get_id() && linked && marked && !resets);
        ++resets; sample[side].mode = sample[side].error = 0; return true;
    }
    void feedback() {
        for (int side = 0; side < 2; ++side) {
            if (side != frozen) ++sample[side].serial;
            drag->on_passive_sample(side, sample[side], at);
        }
    }
};

struct Rig {
    std::atomic<Time> now{10000};
    const bool wall;
    ControlArbiter arbiter;
    Arms arms;
    Motion motion;
    std::ostringstream log;
    Options options;
    DragService drag{arbiter, arms, log, options};
    ScheduleTrace trace{200000};
    AgRecovery status_left{'A', log, ""}, status_right{'B', log, ""};
    std::unique_ptr<SharedTelemetry> status;
    std::unique_ptr<StatusServer> slow_status;
    const std::string large_status = "{\"test_payload\":\"" + std::string(768 * 1024, 'x') + "\"}";
    std::thread status_peer;
    unsigned complete_status = 0;
    static bool read_exact(int fd, char* bytes, std::size_t remaining) {
        while (remaining) {
            const auto n = recv(fd, bytes, remaining, 0);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) return false;
            bytes += n;
            remaining -= n;
        }
        return true;
    }
    ControlServer server;
    ControlCoordinator coordinator;
    bool done = false, read_error = false;
    bool drop_completion = false;
    unsigned completions = 0;
    unsigned disconnects = 0;
    std::function<void()> before, after;
    explicit Rig(bool real_clock = false)
        : wall(real_clock), server(0, "127.0.0.1", real_clock ? ControlServer::Clock() : [this] {return now.load();}),
          coordinator(arbiter, motion, [this](const Result& r, Time g) {
              if (r.status == ResultStatus::COMPLETED) {
                  assert(!motion.marker);
                  ++completions;
                  if (drop_completion) return false;
              }
              std::string wire;
              return serialize_result(r, wire) && server.send_result(wire, g, r.trace_id);
          }, 6000, &log, [this](Time g) { server.disconnect_client(g); }) {
        arms.arbiter = &arbiter; arms.drag = &drag;
        motion.server = &server; motion.arbiter = &arbiter; motion.drag = &drag;
        drag.set_clock([this] { return clock(); });
        drag.set_trace(&trace); coordinator.set_trace(&trace); server.set_trace(&trace);
        server.start();
    }
    Time clock() const { return wall ? trace_us() / 1000 : now.load(); }
    void button(int side, bool held, tianji_passive::Event event = tianji_passive::NONE) {
        arms.sample[side].button = held;
        arms.feedback();
        if (event == tianji_passive::NONE) event = held ? tianji_passive::PRESSED : tianji_passive::RELEASED;
        drag.on_passive(side, event, arms.at);
    }
    int run(Time max_ms = 12000) {
        RuntimeHooks h;
        h.trace = &trace;
        h.clock = [&] { return clock(); };
        h.stopping = [&] { return done; };
        h.poll_passive = [&](int, bool) {
            // Yield to the real transport thread even when the control clock
            // is accelerated; never use accelerated-clock results as latency.
            std::this_thread::sleep_for(milliseconds(1));
            if (!wall) now.fetch_add(5);
            arms.at = clock();
            if (before) before();
            if (read_error) return -1;
            arms.feedback();
            return 0;
        };
        h.passive_source_failed = [&] { drag.passive_source_failed(); };
        h.recover_startup = [](Time) {};
        h.tick_grippers = [&](Time) { motion.tick_gripper(); };
        if (wall) {
            h.start_telemetry = [&] {
                status.reset(new SharedTelemetry("127.0.0.1", 0, status_left, status_right));
                status->set_trace(&trace);
                status->start();
                const int fd = socket(AF_INET, SOCK_STREAM, 0);
                assert(fd >= 0);
                sockaddr_in addr = {};
                addr.sin_family = AF_INET;
                addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
                addr.sin_port = htons(status->bound_port());
                assert(connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
                status_peer = std::thread([&, fd] {
                    std::uint32_t size;
                    while (read_exact(fd, reinterpret_cast<char*>(&size), sizeof(size))) {
                        size = ntohl(size);
                        assert(size > 0 && size < 65536);
                        std::string msg(size, '\0');
                        if (!read_exact(fd, &msg[0], size)) break;
                        assert(msg.front() == '{' && msg.back() == '}');
                        ++complete_status;
                    }
                    close(fd);
                });
                return true;
            };
            h.publish_telemetry = [&](Time t) {
                if (slow_status) assert(slow_status->publish(large_status));
                status_feedback.m_Out[0].m_OutFrameSerial = t % 1000000;
                status_feedback.m_Out[1].m_OutFrameSerial = (t + 71) % 1000000;
                return status->tick(t);
            };
            h.stop_telemetry = [&] { status.reset(); status_peer.join(); };
        }
        h.control_available = [] { return true; };
        h.consume_disconnect = [&] {
            Time g;
            if (server.take_disconnect(g)) { ++disconnects; coordinator.disconnect(g); }
        };
        h.observe_idle_motion = [&](Time) { return arbiter.state() == State::Idle; };
        h.dispatch = [&] { dispatch_control(server, coordinator, h.clock, log); };
        h.tick_control = [&](Time t) { coordinator.tick(t); };
        h.tick_drag = [&](Time t) { arms.at = t; drag.tick(t); if (after) after(); };
        h.shutdown_control = [&] { coordinator.shutdown(); };
        h.stop_control = [&] { server.stop(); };
        h.shutdown_drag = [&](Time t) { drag.shutdown(t); };
        h.release_sdk = [] { return true; };
        h.read_capabilities = [](Time) { return ServiceCapabilities(); };
        ServiceRuntime runtime(h);
        const int code = runtime.run(max_ms);
        assert(done || read_error);
        return code;
    }
};

void age_boundaries() {
    for (const auto age : {99U, 100U, 101U}) {
        const Time rx = 1000, dispatch_at = rx + age;
        // TCP thread records rx from an independent constant clock. Dispatch
        // uses the exact boundary even if the OS schedules recv later.
        ControlServer server(0, "127.0.0.1", [=] { return rx; });
        server.start();
        Peer peer(server);
        ControlArbiter a;
        Motion m;
        m.arbiter = &a; m.server = &server;
        std::ostringstream log;
        ControlCoordinator c(a, m, [&](const Result& r, Time g) {
            std::string wire;
            return serialize_result(r, wire) && server.send_result(wire, g);
        }, 6000);
        peer.begin();
        const auto limit = steady_clock::now() + seconds(2);
        while (!peer.readable()) {
            assert(steady_clock::now() < limit);
            dispatch_control(server, c, [=] { return dispatch_at; }, log);
            c.tick(dispatch_at);
            std::this_thread::sleep_for(milliseconds(1));
        }
        if (age <= 100) assert(peer.result().status == ResultStatus::ACCEPTED && m.preparations == 1);
        else assert(peer.eof() && m.preparations == 0 && log.str().find("expired motion control message") != std::string::npos);
        assert(m.writes == 0);
        server.stop();

        // Bypass only the entrance rule to test the TARGET rule independently
        // in a live control session; exercise a Busy retry at the same boundary.
        for (bool retry : {false, true}) {
            ControlArbiter a2;
            Motion m2;
            ControlServer sdk_server(0);
            sdk_server.start();
            Peer sdk_peer(sdk_server);
            m2.server = &sdk_server; m2.arbiter = &a2;
            Result last;
            ControlCoordinator c2(a2, m2, [&](const Result& r, Time) { last = r; return true; }, 6000);
            Command cmd; cmd.kind = CommandKind::BEGIN; cmd.session_id = sdk_peer.token;
            c2.request(cmd, 1, rx - 20); c2.tick(rx - 10);
            assert(last.status == ResultStatus::ACCEPTED);
            cmd.kind = CommandKind::TARGET; cmd.sequence = 1;
            if (retry) {
                m2.busy = true;
                c2.request(cmd, 1, rx + 1, rx);
                assert(m2.writes == 0 && m2.attempts == 1);
                m2.busy = false;
                c2.tick(dispatch_at);
            } else c2.request(cmd, 1, dispatch_at, rx);
            if (age == 99) assert(last.status == ResultStatus::ACCEPTED && m2.writes == 1 && m2.stops == 0);
            else assert(last.status == ResultStatus::REJECTED && last.reason == "sdk_queue_timeout" && m2.writes == 0 && m2.stops == 1 && m2.marker);
        }
        std::cout << "boundaries age=" << age << " ingress=" << (age <= 100 ? "accepted" : "disconnect")
                  << " target_and_busy_retry=" << (age < 100 ? "submitted" : "rejected_before_write") << '\n';
    }
}

void drag_matrix(int first, bool dual, bool join, const char* trace_file = nullptr) {
    Rig rig(trace_file != nullptr);
    Peer peer(rig.server);
    unsigned step = 0;
    Time issued = 0;
    int replies = 0;
    bool join_pressed = false;
    const auto request = [&] { issued = rig.clock(); peer.begin(); };
    const auto rejected = [&] {
        if (!peer.readable()) return false;
        const auto r = peer.result();
        assert(r.status == ResultStatus::REJECTED && r.reason == "drag_or_motion_busy");
        assert(rig.motion.preparations == 0 && rig.motion.writes == 0);
        ++replies;
        if (rig.wall) std::cout << "conflict_rtt_ms=" << rig.clock() - issued << '\n';
        return true;
    };
    rig.before = [&] {
        if (step == 0) {
            rig.button(first, true);
            if (dual) rig.button(1-first, true);
            ++step;
        } else if (step == 3 && join && !join_pressed && rig.drag.phase() == ACTIVE) {
            rig.button(1-first, true);
            join_pressed = true;
        } else if (step == 6) {
            rig.button(first, false);
            if (dual || join) rig.button(1-first, false);
            ++step;
        }
    };
    rig.after = [&] {
        if (step == 1 && rig.drag.phase() == ACTIVATING) { request(); ++step; }
        else if (step == 2 && rejected()) ++step;
        else if (step == 3 && rig.drag.phase() == ACTIVE && !join) step = 6;
        else if (step == 3 && join_pressed && rig.drag.arm_state(1-first) == ARM_PRESSED) { request(); ++step; }
        else if (step == 4 && rejected()) ++step;
        else if (step == 5 && rig.drag.dragging(1-first)) ++step;
        else if (step == 7 && rig.drag.arm_state(first) == ARM_EXIT_PENDING) { request(); ++step; }
        else if (step == 8 && rejected()) ++step;
        else if (step == 9 && rig.arbiter.state() == State::Idle) {
            assert(!rig.arms.linked && !rig.arms.marked);
            ++step;
        } else if (step == 10 && rig.clock() > issued + 1) { peer.begin(); ++step; }
        else if (step == 11 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED && rig.motion.preparations == 1);
            peer.target(); ++step;
        } else if (step == 12 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED && rig.motion.writes == 1);
            peer.send_line("END " + peer.token + " 2\n"); ++step;
        } else if (step == 13 && peer.readable()) {
            assert(peer.result().status == ResultStatus::COMPLETED && !rig.motion.marker);
            assert(rig.arbiter.state() == State::Idle);
            rig.done = true;
        }
    };
    assert(rig.run() == 0);
    for (int side = 0; side < 2; ++side) {
        const int expected = side == first || dual || join ? 1 : 0;
        assert(rig.arms.positions[side] == expected && rig.arms.modes[side] == expected);
        assert(rig.arms.ons[side] == expected && rig.arms.offs[side] == expected && rig.arms.idles[side] == expected);
    }
    assert(replies == (join ? 3 : 2) && rig.motion.stops == 0);
    std::cout << "drag-handoff side=" << first << " dual=" << dual << " join=" << join << " OK\n";
    if (trace_file) {
        std::ostringstream evidence;
        rig.trace.dump(evidence);
        const auto csv = evidence.str();
        assert(rig.complete_status > 2);
        std::cout << "X1 complete_status=" << rig.complete_status << '\n';
        assert(csv.find("status_snapshot,") != std::string::npos);
        assert(csv.find("status_write_complete,") != std::string::npos);
        assert(csv.find("request_dequeued,") != std::string::npos);
        std::ofstream out(trace_file); out << csv; out.close(); assert(out);
    }
}

void test_fault_during_drag(int side, int phase, int fault) {
    Rig rig;
    Peer peer(rig.server);
    unsigned stage = 0;
    int writes_at_fault = -1;
    // phase: activation-after-link, add arm, exit, guarded mode recovery.
    if (phase == 3) rig.arms.mode_fault = side;
    rig.before = [&] {
        if (stage == 0) { rig.button(side, true); stage = 1; }
        if (stage == 1 && rig.drag.phase() == ACTIVE && phase == 1) { rig.button(1-side, true); stage = 2; }
        if (stage == 1 && rig.drag.phase() == ACTIVE && phase == 2) { rig.button(side, false); stage = 2; }
        if (phase == 3 && rig.arms.sample[side].error == 6 && rig.arms.sample[side].button)
            rig.button(side, false);
        if (stage == 3 && fault == 1) rig.arms.frozen = phase == 1 ? 1-side : side;
        if (stage == 3 && fault == 2) rig.read_error = true;
    };
    rig.after = [&] {
        if (stage <= 2 && ((phase == 0 && rig.arms.linked) ||
            (phase == 1 && stage == 2 && rig.drag.arm_state(1-side) == ARM_PRESSED) ||
            (phase == 2 && stage == 2 && rig.drag.arm_state(side) == ARM_EXIT_PENDING) ||
            (phase == 3 && rig.log.str().find("mode_confirmation_timeout") != std::string::npos))) {
            writes_at_fault = rig.arms.writes();
            stage = 3;
            if (fault == 0) peer.close_now();
            else if (fault == 3) peer.begin();
        }
        if (stage == 3 && fault == 0 && rig.disconnects) stage = 4;
        if (stage == 3 && fault == 3 && peer.readable()) {
            const auto r = peer.result();
            assert(r.status == ResultStatus::REJECTED && r.reason == "drag_or_motion_busy");
            stage = 4;
        }
        if (stage == 3 && fault == 1 && rig.arbiter.state() == State::FaultLatched) rig.done = true;
        if (stage == 4 && ((phase == 0 && rig.drag.phase() == ACTIVE) ||
            (phase == 1 && rig.drag.dragging(1-side)) ||
            ((phase == 2 || phase == 3) && rig.arbiter.state() == State::Idle))) {
            if (phase == 0 || phase == 1) {
                rig.button(0, false); rig.button(1, false);
                stage = 5;
            } else rig.done = true;
        }
        if (stage == 5 && rig.arbiter.state() == State::Idle) rig.done = true;
    };
    assert(rig.run(24000) == (fault == 2 ? 1 : 0));
    assert(writes_at_fault >= 0 && rig.motion.preparations == 0 && rig.motion.writes == 0);
    if (fault == 2) assert(rig.arbiter.state() == State::FaultLatched && rig.arms.marked && rig.arms.writes() == writes_at_fault);
    if (fault == 1) {
        assert(rig.arbiter.state() == State::FaultLatched && rig.arms.marked);
        assert(rig.arms.writes() == writes_at_fault);
    }
    if (fault == 0 || fault == 3) {
        assert(!rig.arms.marked && rig.arbiter.state() == State::Idle);
        if (phase == 3) assert(rig.arms.resets == 1 && rig.arms.ons[side] == 0);
    }
    std::cout << "drag-fault side=" << side << " phase=" << phase << " fault=" << fault << " OK\n";
}

void motion_to_drag_with_repress(int side) {
    Rig rig;
    Peer peer(rig.server);
    unsigned step = 0;
    rig.before = [&] {
        if (step == 3) {
            rig.button(side, true);
            peer.send_line("END " + peer.token + " 2\n");
            ++step;
        } else if (step == 5) { rig.button(side, false); ++step; }
        else if (step == 7) { rig.button(side, true); ++step; }
        else if (step == 9) { rig.button(side, false); ++step; }
        else if (step == 11) { rig.button(side, true); ++step; }
        else if (step == 13) { rig.button(side, false); ++step; }
    };
    rig.after = [&] {
        // The first passive sample has not established progression yet.
        if (step == 0 && rig.motion.snapshot(rig.clock()).safe_for_motion()) {
            peer.begin(); ++step;
        } else if (step == 1 && peer.readable()) {
            const auto result = peer.result();
            if (result.status != ResultStatus::ACCEPTED)
                std::cerr << "motion-drag BEGIN rejected: " << result.reason << '\n' << rig.log.str();
            assert(result.status == ResultStatus::ACCEPTED);
            peer.target(); ++step;
        } else if (step == 2 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED); ++step;
        } else if (step == 4 && peer.readable()) {
            assert(peer.result().status == ResultStatus::COMPLETED && !rig.motion.marker);
            assert(rig.arbiter.state() == State::Motion && rig.arms.writes() == 0);
            assert(rig.arbiter.rejected_button_events() == 1); ++step;
        } else if (step == 6 && rig.arbiter.state() == State::Idle) {
            assert(rig.arms.writes() == 0); ++step;
        } else if (step == 8 && rig.drag.phase() == ACTIVE) ++step;
        else if (step == 10 && rig.drag.arm_state(side) == ARM_EXIT_PENDING) ++step;
        else if (step == 12 && rig.drag.dragging(side)) {
            assert(rig.arms.offs[side] == 0 && rig.arms.ons[side] == 1); ++step;
        } else if (step == 14 && rig.arbiter.state() == State::Idle) {
            assert(rig.arms.offs[side] == 1 && rig.arms.idles[side] == 1 && !rig.arms.marked);
            rig.done = true;
        }
    };
    assert(rig.run() == 0 && rig.motion.writes == 1 && rig.motion.stops == 0);
    std::cout << "motion-drag-repress side=" << side << " OK\n";
}

void motion_fault(int variant) {
    Rig rig;
    Peer peer(rig.server);
    int step = 0;
    rig.after = [&] {
        if (!step && rig.arms.sample[0].serial > 3) { peer.begin(); ++step; }
        else if (step == 1 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            rig.motion.withdraw = variant == 0;
            rig.motion.losing_receipt = variant == 1;
            peer.target(); ++step;
        } else if (step == 2 && peer.readable()) {
            if (variant == 0) { assert(peer.eof()); rig.done = true; return; }
            const auto r = peer.result();
            if (variant == 1) { assert(r.status == ResultStatus::OUTCOME_UNKNOWN); rig.done = true; return; }
            assert(r.status == ResultStatus::ACCEPTED);
            peer.send_line("GRIPPER " + peer.token + " 2 A 400\n"); ++step;
        } else if (step == 3 && rig.motion.gripper) {
            rig.server.revoke_current_session();
            rig.button(0, true); ++step;
        } else if (step == 4 && rig.disconnects) rig.done = true;
    };
    assert(rig.run() == 0 && rig.motion.marker && rig.motion.stops == 1 && rig.arbiter.state() == State::FaultLatched);
    assert(rig.motion.writes == (variant == 0 ? 0 : 1) && rig.motion.gripper_writes == 0 && rig.arms.writes() == 0);
}
// A real loopback FIN is observed by the transport while the write is still
// queued; the owner has not yet consumed the disconnect when the button arrives.
void gripper_fin_then_press(int side) {
    Rig rig;
    Peer peer(rig.server);
    int step = 0;
    rig.after = [&] {
        if (step == 0 && rig.arms.sample[0].serial > 3) { peer.begin(); ++step; }
        else if (step == 1 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            peer.target(); ++step;
        } else if (step == 2 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            peer.send_line("GRIPPER " + peer.token + " 2 " + (side == 0 ? "A" : "B") + " 400\n");
            ++step;
        } else if (step == 3 && rig.motion.gripper) {
            assert(rig.motion.pending_gripper_arm == side && rig.motion.gripper_writes == 0);
            const Time generation = rig.arbiter.active_generation();
            assert(rig.server.matches_session(generation, peer.token));
            assert(::shutdown(peer.fd, SHUT_WR) == 0);
            const auto limit = steady_clock::now() + seconds(1);
            while (rig.server.matches_session(generation, peer.token)) {
                assert(steady_clock::now() < limit);
                std::this_thread::sleep_for(milliseconds(1));
            }
            assert(rig.disconnects == 0);
            rig.button(side, true); ++step;
        } else if (step == 4 && rig.disconnects) {
            assert(rig.motion.gripper_submission == Submit::RejectedBeforeSend);
            assert(rig.arbiter.state() == State::FaultLatched && rig.motion.marker);
            rig.button(side, false); ++step;
        } else if (step == 5) { rig.button(side, true); ++step; }
        else if (step == 6) { rig.done = true; }
    };
    assert(rig.run() == 0 && rig.arbiter.state() == State::FaultLatched);
    assert(rig.motion.writes == 1 && rig.motion.stops == 1 && rig.motion.marker);
    assert(rig.motion.gripper_writes == 0 && rig.arms.writes() == 0 && peer.eof());
    std::cout << "X2 side=" << side << " fin=observed gripper=not_sent writes=0 stop=1 repress=blocked\n";
}

void lost_end_while_button_held(int side) {
    Rig rig;
    Peer peer(rig.server);
    int step = 0;
    rig.drop_completion = true;
    rig.after = [&] {
        if (step == 0 && rig.arms.sample[0].serial > 3) { peer.begin(); ++step; }
        else if (step == 1 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            peer.target(); ++step;
        } else if (step == 2 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            rig.button(side, true);
            peer.send_line("END " + peer.token + " 2\n"); ++step;
        } else if (step == 3 && rig.disconnects) {
            assert(rig.completions == 1 && !rig.motion.marker && rig.arbiter.state() == State::Motion);
            assert(peer.eof());
            rig.done = true;
        }
    };
    assert(rig.run() == 0 && !rig.motion.marker && rig.motion.stops == 0 && rig.arms.writes() == 0);
    assert(rig.motion.writes == 1 && rig.completions == 1);
    assert(rig.log.str().find("awaiting_button_release=1") != std::string::npos);
    assert(rig.log.str().find("control_reply_failed") != std::string::npos);
    // New service instance, same controller boot: old token cannot be replayed;
    // an END from the old connection cannot reach the new coordinator.
    Rig replacement;
    Peer new_peer(replacement.server);
    assert(new_peer.token != peer.token);
    new_peer.send_line("END " + peer.token + " 2\n");
    replacement.after = [&] {
        if (new_peer.readable()) { assert(new_peer.eof()); replacement.done = true; }
    };
    assert(replacement.run() == 0);
    assert(replacement.log.str().find("stale motion session identifier") != std::string::npos);
    assert(replacement.motion.writes == 0 && replacement.arms.writes() == 0);
    std::cout << "X3 side=" << side << " completed=1 reply=lost marker=complete stop=0 drag_writes=0 old_END_rejected=1\n";
}

void end_wait_right_feedback_freezes(bool wall = false, bool slow = false) {
    Rig rig(wall);
    int unread_peer = -1;
    if (slow) {
        rig.slow_status.reset(new StatusServer("127.0.0.1", 0));
        rig.slow_status->set_trace(&rig.trace);
        rig.slow_status->start();
        unread_peer = socket(AF_INET, SOCK_STREAM, 0);
        const int small_buffer = 4096;
        assert(unread_peer >= 0);
        assert(setsockopt(unread_peer, SOL_SOCKET, SO_RCVBUF, &small_buffer, sizeof(small_buffer)) == 0);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(rig.slow_status->bound_port());
        assert(connect(unread_peer, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    }
    Peer peer(rig.server);
    int step = 0, right_serial = -1, left_serial = -1;
    Time end_at = 0, frozen_at = 0, protected_at = 0;
    rig.motion.reached = false;
    rig.after = [&] {
        if (step == 0 && rig.arms.sample[0].serial > 3) { peer.begin(); ++step; }
        else if (step == 1 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            peer.target(); ++step;
        } else if (step == 2 && peer.readable()) {
            assert(peer.result().status == ResultStatus::ACCEPTED);
            peer.send_line("END " + peer.token + " 2\n");
            end_at = rig.clock(); ++step;
        } else if (step == 3 && rig.clock() >= end_at + 50) {
            assert(!peer.readable() && rig.motion.marker && rig.arbiter.state() == State::Motion);
            right_serial = rig.arms.sample[1].serial;
            left_serial = rig.arms.sample[0].serial;
            frozen_at = rig.clock();
            rig.arms.frozen = 1; rig.button(1, true); ++step;
        } else if (step == 4 && peer.readable()) {
            const auto result = peer.result();
            assert(result.sequence == 2 && result.status == ResultStatus::OUTCOME_UNKNOWN);
            assert(result.reason == "feedback_or_timeout");
            assert(rig.clock() - end_at < 1000); // feedback loss, not the 6000 ms END timeout
            assert(rig.arms.sample[1].serial == right_serial && rig.arms.sample[0].serial > left_serial);
            protected_at = rig.clock();
            // 200 ms feedback age plus a 100 ms fixture budget, not a field SLA.
            assert(protected_at - frozen_at <= 300);
            rig.button(1, false); ++step;
        } else if (step == 5) {
            peer.begin(); ++step;
        } else if (step == 6 && peer.readable()) {
            const auto result = peer.result();
            assert(result.status == ResultStatus::REJECTED && result.reason == "fault_latched");
            std::cout << "X4 right_frozen_serial=" << right_serial
                      << " left_advanced=" << rig.arms.sample[0].serial-left_serial
                      << (wall ? " real_ms_freeze_to_unknown=" : " fake_ms_freeze_to_unknown=") << protected_at-frozen_at
                      << " end=outcome_unknown stop=1 marker=retained begin=fault_latched\n";
            rig.done = true;
        }
    };
    assert(rig.run() == 0 && rig.motion.marker && rig.arbiter.state() == State::FaultLatched);
    assert(rig.completions == 0 && rig.motion.writes == 1 && rig.motion.stops == 1 && rig.arms.writes() == 0);
    if (wall) assert(rig.complete_status > 2);
    if (slow) {
        std::this_thread::sleep_for(milliseconds(520));
        const auto instance = rig.slow_status->trace_instance();
        rig.slow_status->stop();
        close(unread_peer);
        std::ostringstream csv;
        rig.trace.dump(csv);
        std::istringstream lines(csv.str());
        bool overlapped = false;
        for (std::string line; std::getline(lines, line);) {
            unsigned long long at, span, gen, id, seq;
            if (std::sscanf(line.c_str(), "status_write_failed,%llu,%llu,%llu,%llu,%llu",
                            &at, &span, &gen, &id, &seq) == 5 && id == instance && span >= 500000 &&
                at - span < frozen_at * 1000 && at >= protected_at * 1000) overlapped = true;
        }
        assert(overlapped);
        std::cout << "X5 unread status write timeout overlapped X4 freeze; real_ms_freeze_to_unknown="
                  << protected_at-frozen_at << '\n';
    }
}
} // namespace

int main(int argc, char** argv) {
    if (argc == 2) { drag_matrix(0, false, true, argv[1]); return 0; }
    age_boundaries();
    drag_matrix(0, false, false); drag_matrix(1, false, false);
    drag_matrix(0, true, false);
    drag_matrix(0, false, true); drag_matrix(1, false, true);
    for (int side : {0, 1}) {
        for (int phase : {0, 1, 2, 3}) {
            for (int fault : {0, 1, 2}) test_fault_during_drag(side, phase, fault);
        }
        test_fault_during_drag(side, 3, 3);
        motion_to_drag_with_repress(side);
        gripper_fin_then_press(side);
        lost_end_while_button_held(side);
    }
    for (int variant : {0, 1, 2}) motion_fault(variant);
    end_wait_right_feedback_freezes();
    end_wait_right_feedback_freezes(true);
    end_wait_right_feedback_freezes(true, true);
    std::cout << "D3 Runtime regressions passed\n";
}
