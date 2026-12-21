// Host unit tests for the button-triggered drag service core
// (examples/tianji_autostart/src/drag_service.cpp).
//
// The service observes state ONLY through passive samples and uses the
// SDK ONLY to send commands, so the fake here is a simulated controller
// whose state changes when commands are applied and whose samples are
// fed into the service — no SDK, no robot, no root.
#include "drag_service.hpp"
#include "state.hpp"
#include <cstring>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using drag_svc::DragService;

namespace {

struct Sim : public drag_svc::DragArmOps {
    int32_t serial[2];
    int mode[2], error[2], button[2], imp[2], drag[2];
    float vel[2];
    bool advancing;       // serial increments on every sample feed
    bool link_ok;
    int link_count, release_count;
    std::vector<std::string> calls;
    std::set<std::string> fail_calls;        // persistent failures
    std::map<std::string, int> fail_times;   // fail N times then succeed

    Sim() {
        for (int i = 0; i < 2; ++i) {
            serial[i] = 100 + i; mode[i] = 1; error[i] = 0; button[i] = 0;
            imp[i] = 0; drag[i] = 0; vel[i] = 0.f;
        }
        advancing = true; link_ok = true;
        link_count = release_count = 0;
    }

    bool do_call(const char* name, int arm, const std::function<bool()>& effect) {
        const std::string key = std::string(name) + "#" + (arm == 0 ? "0" : "1");
        calls.push_back(key);
        std::map<std::string, int>::iterator it = fail_times.find(key);
        if (it != fail_times.end() && it->second > 0) { --it->second; return false; }
        if (fail_calls.count(key) || fail_calls.count(name)) return false;
        return effect();
    }

    bool link() { calls.push_back("link"); ++link_count; return link_ok; }
    bool release() { calls.push_back("release"); ++release_count; return true; }

    bool send_position(int a) {
        return do_call("send_position", a, [&]() {
            if (mode[a] != 0) return false;
            mode[a] = 1; return true;
        });
    }
    bool send_mode(int a) {
        return do_call("send_mode", a, [&]() {
            if (mode[a] != 1) return false;
            mode[a] = 3; imp[a] = 1; return true;
        });
    }
    bool send_drag_on(int a) {
        return do_call("send_drag_on", a, [&]() {
            if (mode[a] != 3 || imp[a] != 1) return false;
            drag[a] = 1; return true;
        });
    }
    bool send_drag_off(int a) {
        return do_call("send_drag_off", a, [&]() {
            if (drag[a] != 1) return false;
            drag[a] = 0; return true;
        });
    }
    bool send_idle(int a) {
        return do_call("send_idle", a, [&]() {
            if (drag[a] == 1) return false;
            mode[a] = 0; imp[a] = 0; return true;
        });
    }

    void feed(DragService& svc, uint64_t now) {
        if (advancing) { serial[0] += 1; serial[1] += 1; }
        for (int i = 0; i < 2; ++i) {
            tianji_passive::ArmSample s;
            s.serial = serial[i]; s.mode = mode[i]; s.error = error[i];
            s.button = static_cast<uint8_t>(button[i]);
            s.imp = imp[i]; s.drag = drag[i]; s.vel_max = vel[i];
            svc.on_passive_sample(i, s, now);
        }
    }
};

uint64_t g_clock;

struct Harness {
    Sim sim;
    std::ostringstream log;
    drag_svc::Options opt;
    std::unique_ptr<DragService> svc;
    std::function<void()> on_drain;   // hook for mid-wait state flips
    bool feed_enabled;

    Harness() : feed_enabled(true) {
        opt.gather_ms = 300;
        opt.precheck_gap_ms = 0;
        opt.passive_stale_ms = 1000;
        opt.drag_stale_ticks = 3;
        opt.confirm_timeout_ms = 200;
        g_clock = 1000;
        svc.reset(new DragService(sim, log, opt));
        svc->set_drain([this]() {
            if (on_drain) on_drain();
            if (feed_enabled) { g_clock += 20; sim.feed(*svc, g_clock); }
        });
        sim.feed(*svc, g_clock);
    }

    void step() {  // one main-loop iteration
        g_clock += 100;
        if (feed_enabled) sim.feed(*svc, g_clock);
        svc->tick(g_clock);
    }
    void step_nofeed() {  // time passes but no frames arrive
        g_clock += 100;
        svc->tick(g_clock);
    }
    void press(int arm) { svc->on_passive(arm, tianji_passive::PRESSED, g_clock); }
    void release_event(int arm) { svc->on_passive(arm, tianji_passive::RELEASED, g_clock); }
    void to_active() {  // press and step past the gather window
        press(0);
        for (int k = 0; k < 4 && svc->phase() != DragService::ACTIVE; ++k) step();
    }
};

bool has(const std::vector<std::string>& calls, const std::string& key) {
    for (size_t i = 0; i < calls.size(); ++i)
        if (calls[i] == key) return true;
    return false;
}

#define CHECK(x) do { if (!(x)) { \
    std::cerr << "FAIL line " << __LINE__ << ": " << #x \
              << "\n--- log ---\n" << h.log.str() << "--- calls ---\n"; \
    for (size_t i = 0; i < h.sim.calls.size(); ++i) std::cerr << h.sim.calls[i] << " "; \
    std::cerr << std::endl; std::abort(); } } while (0)

// Press and hold: one-arm session, commands in order, state via samples.
void test_press_activates_single_arm() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->linked());
    CHECK(h.svc->dragging(0));
    CHECK(!h.svc->dragging(1));
    CHECK(h.sim.link_count == 1);
    CHECK(has(h.sim.calls, "send_mode#0"));
    CHECK(has(h.sim.calls, "send_drag_on#0"));
    CHECK(!has(h.sim.calls, "send_mode#1"));
    CHECK(!has(h.sim.calls, "send_position#0"));  // already state 1
    CHECK(h.sim.mode[0] == 3 && h.sim.drag[0] == 1);
}

// Release: exit drag, disable the arm, disconnect — all confirmed from
// samples even though the service never reads the SDK.
void test_release_exits_and_disconnects() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    h.sim.button[0] = 0;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(!h.svc->linked());
    CHECK(!h.svc->dragging(0));
    CHECK(has(h.sim.calls, "send_drag_off#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.mode[0] == 0);
}

// Both arms pressed in the same window: both enter, both exit, one disconnect.
void test_dual_press_session() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.press(0); h.press(1);
    h.step();  // both in set -> activate immediately
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->dragging(0) && h.svc->dragging(1));
    h.sim.button[0] = 0; h.sim.button[1] = 0;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(has(h.sim.calls, "send_drag_off#0") && has(h.sim.calls, "send_drag_off#1"));
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.mode[0] == 0 && h.sim.mode[1] == 0);
}

// A second press during the gather window joins the same activation.
void test_second_press_during_gather() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.press(0);
    g_clock += 100;
    h.svc->on_passive(1, tianji_passive::PRESSED, g_clock);
    for (int k = 0; k < 4 && h.svc->phase() != DragService::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->dragging(0) && h.svc->dragging(1));
}

// Button already held at startup never triggers an activation.
void test_held_at_start_ignored() {
    Harness h;
    h.svc->on_passive(0, tianji_passive::HELD_AT_START, g_clock);
    for (int k = 0; k < 6; ++k) h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 0);
}

// Press then release inside the gather window: no SDK connection at all.
void test_tap_cancels_before_link() {
    Harness h;
    h.sim.button[0] = 1;
    h.press(0);
    h.release_event(0);
    CHECK(h.svc->phase() == DragService::OBSERVE);
    for (int k = 0; k < 6; ++k) h.step();
    CHECK(h.sim.link_count == 0);
    CHECK(h.sim.release_count == 0);
}

// Released before the precheck reads (event lost): quiet cancel, no link.
void test_tap_before_precheck_cancels() {
    Harness h;  // button never actually down in the samples
    h.press(0);
    for (int k = 0; k < 5 && h.svc->phase() != DragService::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.log.str().find("press released before entry") != std::string::npos);
}

// The other arm held without a tracked press aborts activation before
// any SDK connection is made.
void test_untracked_hold_aborts() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.press(0);  // only the left press is tracked; right is simply held
    for (int k = 0; k < 5 && h.svc->phase() != DragService::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.sim.release_count == 0);
    CHECK(h.log.str().find("held without a tracked press") != std::string::npos);
}

// SDK link failure keeps the service observing without a release call.
void test_link_failure_stays_observing() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.link_ok = false;
    h.to_active();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 0);
}

// No fresh samples: activation refuses before even linking.
void test_stale_passive_aborts_before_link() {
    Harness h;
    h.sim.button[0] = 1;
    h.press(0);
    g_clock = 5000;  // over a second passes with no frames at all
    h.step_nofeed();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.log.str().find("passive feedback not fresh") != std::string::npos);
}

// Arm fault during drag: exit refused by precheck, connection dropped,
// reconnect retry attempted, manual-handling reported — automatic path.
void test_fault_during_drag_auto_recovery() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    h.sim.error[0] = 3;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.release_count >= 1);
    CHECK(!has(h.sim.calls, "send_drag_off#0"));  // precheck refuses on fault
    CHECK(h.log.str().find("not idle") != std::string::npos);
    CHECK(h.log.str().find("recovery: reconnecting") != std::string::npos);
    CHECK(h.sim.link_count == 2);  // recovery reconnect happened
}

// External mode change: abort without blindly commanding the arm.
void test_mode_change_aborts_without_exit_command() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.mode[0] = 1;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(h.sim.release_count >= 1);
}

// Frames stop entirely during a session: fault on passive staleness,
// then reconnect-retry, then give up with a clear log — fully automatic.
void test_passive_loss_faults_and_recovers() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    h.feed_enabled = false;  // wire goes quiet
    for (int k = 0; k < 15 && h.svc->phase() != DragService::OBSERVE; ++k) h.step_nofeed();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 2);
    CHECK(h.sim.release_count >= 2);  // recovery release + final release
    CHECK(h.log.str().find("serial not advancing") != std::string::npos);
    CHECK(h.log.str().find("recovery: reconnecting") != std::string::npos);
}

// Frozen serial (frames arriving but not advancing) trips the tick counter.
void test_frozen_serial_faults() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.advancing = false;  // samples keep arriving, serial does not move
    for (int k = 0; k < 6 && h.svc->phase() != DragService::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.log.str().find("serial not advancing") != std::string::npos);
}

// A press on the other arm during a session extends it without re-linking.
void test_press_during_session_extends() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[1] = 1;
    h.step();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->dragging(1));
    CHECK(h.sim.link_count == 1);
    CHECK(has(h.sim.calls, "send_mode#1"));
}

// Re-press during the exit precheck cancels the exit: arm stays in drag.
void test_repress_cancels_exit() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    bool flipped = false;
    h.on_drain = [&h, &flipped]() {
        if (!flipped && h.svc->phase() == DragService::ACTIVE) {
            h.sim.button[0] = 1;  // re-pressed while the precheck gap runs
            flipped = true;
        }
    };
    h.sim.button[0] = 0;  // release first
    h.step();             // edge -> pending -> precheck gap -> re-press lands
    h.on_drain = nullptr;
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->dragging(0));
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(h.sim.release_count == 0);
}

// SIGTERM while dragging: best-effort exit even though the button is held.
void test_shutdown_exits_drag() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.svc->shutdown(g_clock);
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(!h.svc->linked());
    CHECK(has(h.sim.calls, "send_drag_off#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.mode[0] == 0);
}

// Re-entry after a session: the arm sits in state 0 and is re-enabled first.
void test_reentry_from_idle_state() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[0] = 0;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.mode[0] == 0);
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 5 && h.svc->phase() != DragService::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(h.svc->dragging(0));
    CHECK(h.sim.link_count == 2);
    CHECK(has(h.sim.calls, "send_position#0"));
    CHECK(has(h.sim.calls, "send_mode#0"));
}

// Mode command failure during activation: nothing half-open is left behind.
void test_enter_failure_aborts_cleanly() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.fail_calls.insert("send_mode");
    h.to_active();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 1);
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(h.sim.mode[0] == 1);  // untouched
}

// Second arm fails to enter: the first arm is rolled back before release.
void test_partial_entry_rolls_back_first_arm() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.sim.fail_calls.insert("send_mode#1");
    h.press(0); h.press(1);
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(has(h.sim.calls, "send_drag_off#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.mode[0] == 0);
    CHECK(h.sim.mode[1] == 1);  // untouched arm stays where it was
}

// A quick tap on the free arm during a session is ignored, not a fault.
void test_tap_on_free_arm_is_benign() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[1] = 1;   // press edge seen by the monitor
    h.on_drain = [&h]() { h.sim.button[1] = 0; };  // released before precheck
    h.step();
    h.on_drain = nullptr;
    CHECK(h.svc->phase() == DragService::ACTIVE);
    CHECK(!h.svc->dragging(1));
    CHECK(!has(h.sim.calls, "send_mode#1"));
    CHECK(h.sim.release_count == 0);
    CHECK(h.log.str().find("tap_before_entry") != std::string::npos);
}

// Exit command fails twice, then the automatic reconnect retry succeeds.
void test_exit_failure_retries_after_reconnect() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.fail_times["send_drag_off#0"] = 2;  // monitor try + end_session try
    h.sim.button[0] = 0;
    h.step();  // release -> exit fails -> recovery reconnect -> retry succeeds
    CHECK(h.svc->phase() == DragService::OBSERVE);
    CHECK(h.sim.link_count == 2);
    CHECK(h.sim.release_count == 2);  // recovery release + final release
    CHECK(h.sim.mode[0] == 0);
    CHECK(h.log.str().find("recovery: reconnecting") != std::string::npos);
}

}

// After an abort whose exits failed, no per-session flag may leak into
// the next session (a leaked dragging_/entered_ fires phantom exit
// commands against an arm the new session refused to touch).
void test_session_flags_do_not_leak() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.fail_calls.insert("send_drag_off#0");  // exits fail through the abort
    h.sim.button[0] = 0;
    h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    const size_t mark = h.sim.calls.size();
    // Second press: the arm is still stuck in mode 3, so activation is
    // refused before any command — nothing may be sent on the way out.
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 5 && h.svc->phase() != DragService::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == DragService::OBSERVE);
    bool phantom = false;
    for (size_t i = mark; i < h.sim.calls.size(); ++i) {
        const std::string& c = h.sim.calls[i];
        if (c.find("send_idle") != std::string::npos ||
            c.find("send_drag_off") != std::string::npos) phantom = true;
    }
    CHECK(!phantom);
    CHECK(h.log.str().find("arm not ready") != std::string::npos);
}

int main() {
    test_press_activates_single_arm();
    test_release_exits_and_disconnects();
    test_dual_press_session();
    test_second_press_during_gather();
    test_held_at_start_ignored();
    test_tap_cancels_before_link();
    test_tap_before_precheck_cancels();
    test_untracked_hold_aborts();
    test_link_failure_stays_observing();
    test_stale_passive_aborts_before_link();
    test_fault_during_drag_auto_recovery();
    test_mode_change_aborts_without_exit_command();
    test_passive_loss_faults_and_recovers();
    test_frozen_serial_faults();
    test_press_during_session_extends();
    test_repress_cancels_exit();
    test_shutdown_exits_drag();
    test_reentry_from_idle_state();
    test_enter_failure_aborts_cleanly();
    test_partial_entry_rolls_back_first_arm();
    test_tap_on_free_arm_is_benign();
    test_exit_failure_retries_after_reconnect();
    test_session_flags_do_not_leak();
    std::cout << "all drag service tests passed" << std::endl;
    return 0;
}
