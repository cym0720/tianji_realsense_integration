// Host unit tests for the button-triggered drag service core
// (controller/src/drag_service.cpp).
//
// The service observes state ONLY through passive samples and uses the
// SDK ONLY to send commands, so the fake here is a simulated controller
// whose state changes when commands are applied and whose samples are
// fed into the service — no SDK, no robot, no root.
#include "drag_service.hpp"
#include "state.hpp"
#include <algorithm>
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
    int stale_arm;
    bool link_ok;
    bool marker_ok, cleanup_ok, release_ok;
    bool allow_recovery = false, drained = false, reset_ack = true;
    int resets = 0;
    int marker_begins, marker_completions;
    int link_count, release_count;
    std::vector<std::string> calls;
    std::set<std::string> fail_calls;        // persistent failures
    std::map<std::string, int> fail_times;   // fail N times then succeed
    bool delay_position[2], delay_mode[2], delay_drag[2];
    int pending_position[2], pending_mode[2], pending_drag[2];
    std::function<void()> after_position, after_drag, after_drag_off, after_idle;
    std::function<void()> after_link;
    std::function<void()> after_mode;

    Sim() {
        for (int i = 0; i < 2; ++i) {
            serial[i] = 100 + i; mode[i] = 1; error[i] = 0; button[i] = 0;
            imp[i] = 0; drag[i] = 0; vel[i] = 0.f;
            delay_position[i] = delay_mode[i] = delay_drag[i] = false;
            pending_position[i] = pending_mode[i] = pending_drag[i] = 0;
        }
        advancing = true; stale_arm = -1; link_ok = true;
        marker_ok = cleanup_ok = release_ok = true;
        marker_begins = marker_completions = 0;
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

    bool begin_session() { ++marker_begins; return marker_ok; }
    bool complete_session() { ++marker_completions; return cleanup_ok; }
    bool link() { calls.push_back("link"); ++link_count; if (after_link) after_link(); return link_ok; }
    bool release() { calls.push_back("release"); ++release_count; return release_ok; }
    bool recovery_allowed() const { return allow_recovery; }
    bool recovery_queue_drained() { return drained; }
    bool submit_fault_reset(int a) {
        ++resets;
        return do_call("reset", a, [&]() {
            if (!reset_ack || !drained || mode[a] != 100 || error[a] != 6 ||
                button[0] || button[1] || mode[1-a] != 0) return false;
            mode[a] = 0; error[a] = 0;
            return true;
        });
    }

    bool send_position(int a) {
        const bool ok = do_call("send_position", a, [&]() {
            if (mode[a] != 0) return false;
            if (delay_position[a]) pending_position[a] = 2;
            else mode[a] = 1;
            return true;
        });
        if (after_position) after_position();
        return ok;
    }
    bool send_mode(int a) {
        const bool ok = do_call("send_mode", a, [&]() {
            if (mode[a] != 1) return false;
            if (delay_mode[a]) pending_mode[a] = 2;
            else { mode[a] = 3; imp[a] = 1; }
            return true;
        });
        if (after_mode) after_mode();
        return ok;
    }
    bool send_drag_on(int a) {
        const bool ok = do_call("send_drag_on", a, [&]() {
            if (mode[a] != 3 || imp[a] != 1) return false;
            if (delay_drag[a]) pending_drag[a] = 2;
            else drag[a] = 1;
            return true;
        });
        if (after_drag) after_drag();
        return ok;
    }
    bool send_drag_off(int a) {
        const bool ok = do_call("send_drag_off", a, [&]() {
            if (drag[a] != 1) return false;
            drag[a] = 0; return true;
        });
        if (after_drag_off) after_drag_off();
        return ok;
    }
    bool send_idle(int a) {
        const bool ok = do_call("send_idle", a, [&]() {
            if (drag[a] == 1) return false;
            mode[a] = 0; imp[a] = 0; return true;
        });
        if (after_idle) after_idle();
        return ok;
    }

    void feed(DragService& svc, uint64_t now) {
        if (advancing) { serial[0] += 1; serial[1] += 1; }
        for (int i = 0; i < 2; ++i) {
            if (i == stale_arm) continue;
            if (pending_position[i] && --pending_position[i] == 0) mode[i] = 1;
            if (pending_mode[i] && --pending_mode[i] == 0) { mode[i] = 3; imp[i] = 1; }
            if (pending_drag[i] && --pending_drag[i] == 0) drag[i] = 1;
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
    control::ControlArbiter arbiter;
    Sim sim;
    std::ostringstream log;
    drag_svc::Options opt;
    std::unique_ptr<DragService> svc;
    std::function<void()> before_poll;   // hook for mid-wait state flips
    bool feed_enabled;

    explicit Harness(bool button_drag_enabled = true) : feed_enabled(true) {
        opt.button_drag_enabled = button_drag_enabled;
        opt.gather_ms = 300;
        opt.precheck_gap_ms = 0;
        opt.passive_stale_ms = 1000;
        opt.confirm_timeout_ms = 200;
        g_clock = 1000;
        svc.reset(new DragService(arbiter, sim, log, opt));
        svc->set_clock([]() { return g_clock; });
        sim.feed(*svc, g_clock);
    }

    void cycle() {
        g_clock += 5;
        if (before_poll) before_poll();
        if (feed_enabled) sim.feed(*svc, g_clock);
        svc->tick(g_clock);
    }
    void step() { for (int i=0; i<20; ++i) cycle(); }
    void step_nofeed() {  // time passes but no frames arrive
        g_clock += 100;
        svc->tick(g_clock);
    }
    control::Snapshot snapshot() const {
        control::Snapshot result;
        for (int i=0; i<2; ++i) {
            tianji_passive::ArmSample s = {};
            auto& a = result.arms[i];
            a.feedback_fresh = svc->passive_snapshot(i, g_clock, s, 200);
            a.error_free = s.error == 0;
            a.button_released = s.button == 0;
            a.state_available = s.drag == 0 && (s.mode == 0 || s.mode == 1);
            a.stationary = s.vel_max <= 0.5f;
        }
        return result;
    }
    void press(int arm) { svc->on_passive(arm, tianji_passive::PRESSED, g_clock); }
    void release_event(int arm) { svc->on_passive(arm, tianji_passive::RELEASED, g_clock); }
    void to_active() {  // press and step past the gather window
        press(0);
        for (int k = 0; k < 7 && svc->phase() != drag_svc::ACTIVE && svc->phase() != drag_svc::FAULT_LATCHED; ++k) step();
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
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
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
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    h.sim.button[0] = 0;
    h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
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
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(h.svc->dragging(0) && h.svc->dragging(1));
    h.sim.button[0] = 0; h.sim.button[1] = 0;
    h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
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
    for (int k = 0; k < 4 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(h.svc->dragging(0) && h.svc->dragging(1));
}

// Button already held at startup never triggers an activation.
void test_held_at_start_ignored() {
    Harness h;
    h.svc->on_passive(0, tianji_passive::HELD_AT_START, g_clock);
    for (int k = 0; k < 6; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.link_count == 0);
}

// Press then release inside the gather window: no SDK connection at all.
void test_tap_cancels_before_link() {
    Harness h;
    h.sim.button[0] = 1;
    h.press(0);
    h.release_event(0);
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    for (int k = 0; k < 6; ++k) h.step();
    CHECK(h.sim.link_count == 0);
    CHECK(h.sim.release_count == 0);
}

// Released before the precheck reads (event lost): quiet cancel, no link.
void test_tap_before_precheck_cancels() {
    Harness h;  // button never actually down in the samples
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.log.str().find("press released before entry") != std::string::npos);
}

// The other arm held without a tracked press aborts activation before
// any SDK connection is made.
void test_untracked_hold_aborts() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.press(0);  // only the left press is tracked; right is simply held
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.sim.release_count == 0);
    CHECK(h.log.str().find("held without a tracked press") != std::string::npos);
}

// A link failure retains the marker and latches for inspection.
void test_link_failure_stays_observing() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.link_ok = false;
    h.to_active();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 0);
    CHECK(h.sim.marker_completions == 0);
}

void test_marker_failure_blocks_sdk_and_release_failure_keeps_marker() {
    {
        Harness h;
        h.sim.marker_ok = false;
        h.sim.button[0] = 1;
        h.to_active();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(h.sim.link_count == 0);
    }
    {
        Harness h;
        h.sim.button[0] = 1;
        h.to_active();
        h.sim.release_ok = false;
        h.sim.button[0] = 0;
        h.step();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(h.sim.marker_completions == 0);
    }
    {
        Harness h;
        h.sim.button[0] = 1;
        h.to_active();
        h.sim.button[0] = 0;
        h.step();
        CHECK(h.svc->phase() == drag_svc::OBSERVE);
        CHECK(h.sim.marker_begins == 1 && h.sim.marker_completions == 1);
    }
}

// No fresh samples: activation refuses before even linking.
void test_stale_passive_aborts_before_link() {
    Harness h;
    h.sim.button[0] = 1;
    h.press(0);
    g_clock = 5000;  // over a second passes with no frames at all
    h.step_nofeed();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.log.str().find("passive feedback not fresh") != std::string::npos);
}

// Feedback can become stale during the blocking precheck even when no new
// samples arrive to update the service's last event timestamp.
void test_feedback_ages_out_during_precheck() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.feed(*h.svc, g_clock);
    h.press(0);
    h.feed_enabled = false;
    h.opt.precheck_gap_ms = 300;
    h.svc.reset(new DragService(h.arbiter, h.sim, h.log, h.opt));
    h.arbiter.cancel_drag_before_write(g_clock);
    h.svc->set_clock([] { return g_clock; });
    h.sim.feed(*h.svc, g_clock);
    h.press(0);
    g_clock += 400;
    h.svc->tick(g_clock);
    CHECK(h.svc->phase() == drag_svc::ACTIVATING);
    g_clock += 2000;
    h.svc->tick(g_clock);
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.link_count == 0);
    CHECK(h.log.str().find("passive feedback not fresh") != std::string::npos);
}

// Arm fault during drag latches without further motion commands or retries.
void test_fault_during_drag_latches() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    h.sim.error[0] = 3;
    h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.release_count >= 1);
    CHECK(!has(h.sim.calls, "send_drag_off#0"));  // precheck refuses on fault
    CHECK(h.log.str().find("physical state unknown") != std::string::npos);
    CHECK(h.sim.link_count == 1);
}

// External mode change: abort without blindly commanding the arm.
void test_mode_change_aborts_without_exit_command() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.mode[0] = 1;
    h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(h.sim.release_count >= 1);
}

// Frames stop during a session: latch, without reconnecting or replaying.
void test_passive_loss_latches() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    h.feed_enabled = false;  // wire goes quiet
    for (int k = 0; k < 15 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step_nofeed();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 1);
    CHECK(h.log.str().find("no advancing serial") != std::string::npos);
    CHECK(h.log.str().find("physical state unknown") != std::string::npos);
}

// Frozen serial cannot refresh feedback and latches only after the elapsed timeout.
void test_repeated_ticks_do_not_latch_before_elapsed_timeout() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    for (int i = 0; i < 100; ++i) h.svc->tick(g_clock);
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
}

void test_advanced_frame_after_long_gap_cannot_hide_stale_feedback() {
    Harness h; h.sim.button[0] = 1; h.to_active();
    g_clock += 1100;
    h.sim.feed(*h.svc, g_clock); // sequence advances only after the gap
    h.svc->tick(g_clock);
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.log.str().find("no advancing serial") != std::string::npos);
}

void test_frozen_serial_faults() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.advancing = false;  // samples keep arriving, serial does not move
    for (int k = 0; k < 15 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.log.str().find("no advancing serial") != std::string::npos);
}

// A press on the other arm during a session extends it without re-linking.
void test_press_during_session_extends() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[1] = 1;
    h.step();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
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
    h.before_poll = [&h, &flipped]() {
        if (!flipped && h.svc->arm_state(0) == drag_svc::ARM_EXIT_PENDING) {
            h.sim.button[0] = 1;  // re-pressed while the precheck gap runs
            flipped = true;
        }
    };
    h.sim.button[0] = 0;  // release first
    h.step();             // edge -> pending -> precheck gap -> re-press lands
    h.before_poll = nullptr;
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(h.svc->dragging(0));
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(h.sim.release_count == 0);
}

// SIGTERM during a session does not silently send further mode commands.
void test_shutdown_exits_drag() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.svc->shutdown(g_clock);
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(!h.svc->linked());
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(!has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.mode[0] == 3);
}

// Re-entry after a session: the arm sits in state 0 and is re-enabled first.
void test_reentry_from_idle_state() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[0] = 0;
    h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0);
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(h.svc->dragging(0));
    CHECK(h.sim.link_count == 2);
    CHECK(has(h.sim.calls, "send_position#0"));
    CHECK(has(h.sim.calls, "send_mode#0"));
}

// An unsuccessful command may execute later; keep the session latched.
void test_enter_failure_aborts_cleanly() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.fail_calls.insert("send_mode");
    h.to_active();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.marker_completions == 0);
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(h.sim.mode[0] == 1);  // untouched
}

// A duplicate packet carrying a matching mode must not acknowledge a command.
void test_duplicate_packet_cannot_confirm_mode() {
    Harness h;
    h.sim.button[0] = 1;
    h.sim.after_mode = [&]() {
        h.feed_enabled = false;
        h.sim.advancing = false;
        h.before_poll = [&]() { g_clock += 20; h.sim.feed(*h.svc, g_clock); };
    };
    h.to_active();
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(h.log.str().find("mode not confirmed") != std::string::npos);
    CHECK(h.log.str().find("arm=left/A event=mode_confirmation_timeout feedback=no_new_frame") != std::string::npos);
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED && h.sim.marker_completions == 0);
}

// Accepted submission with continually advancing feedback that never leaves
// position mode. Neither the second arm nor a later press may trigger writes.
void test_fresh_feedback_without_mode_confirmation_latches(int arm) {
    Harness h;
    h.sim.mode[1-arm] = 0;
    h.sim.button[arm] = 1;
    h.sim.delay_mode[arm] = true;
    h.sim.after_mode = [&]() { h.sim.pending_mode[arm] = 0; };
    h.press(arm);
    for (int k = 0; k < 7; ++k) h.step();
    const std::string label = arm == 0 ? "left/A" : "right/B";
    CHECK(h.log.str().find("arm=" + label + " event=mode_confirmation_timeout feedback=state_mismatch") != std::string::npos);
    CHECK(h.log.str().find("mode=1 error=0 imp=0 drag=0 button=1") != std::string::npos);
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    const std::vector<std::string> calls = {"link", arm == 0 ? "send_mode#0" : "send_mode#1", "release"};
    CHECK(h.sim.calls == calls);
    CHECK(h.sim.marker_begins == 1 && h.sim.marker_completions == 0);
    h.sim.button[arm] = 0;
    h.step();
    h.sim.button[arm] = 1;
    h.press(arm);
    h.step();
    CHECK(h.sim.calls == calls && h.sim.marker_begins == 1);
}

// A failed second-arm command leaves both arms requiring inspection.
void test_partial_entry_keeps_first_arm_dragging() {
    Harness h;
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.sim.fail_calls.insert("send_mode#1");
    h.press(0); h.press(1);
    h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(has(h.sim.calls, "send_mode#1"));
    CHECK(!has(h.sim.calls, "send_drag_off#0"));
    CHECK(h.sim.mode[0] == 3 && h.sim.drag[0] == 1);
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.marker_completions == 0);
}

// A quick tap on the free arm during a session is ignored, not a fault.
void test_tap_on_free_arm_is_benign() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.button[1] = 1;   // press edge seen by the monitor
    h.before_poll = [&h]() { if (h.svc->arm_state(1) == drag_svc::ARM_PRESSED) h.sim.button[1] = 0; };  // released before precheck
    h.step();
    h.before_poll = nullptr;
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(!h.svc->dragging(1));
    CHECK(!has(h.sim.calls, "send_mode#1"));
    CHECK(h.sim.release_count == 0);
    CHECK(h.log.str().find("tap_before_entry") != std::string::npos);
}

// An unchanged sample after a failed send does not justify retrying.
void test_exit_failure_does_not_retry_unchanged() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.fail_times["send_drag_off#0"] = 1;
    h.sim.button[0] = 0;
    // The settle window runs over owner ticks, rather than inside one tick.
    for (int k=0; k<7 && h.svc->phase()!=drag_svc::FAULT_LATCHED; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.link_count == 1);
    CHECK(h.sim.release_count == 1);
    CHECK(h.sim.marker_completions == 0);
    CHECK(std::count(h.sim.calls.begin(), h.sim.calls.end(), "send_drag_off#0") == 1);
}

void test_idle_reported_failure_but_feedback_confirms() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.fail_calls.insert("send_idle#0");
    h.sim.button[0] = 0;
    h.before_poll = [&h]() {
        if (has(h.sim.calls, "send_idle#0")) h.sim.mode[0] = 0;
    };
    h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.release_count == 1);
    CHECK(h.log.str().find("idle confirmed by feedback after SDK failure") != std::string::npos);
}

void test_short_press_during_position_enable_waits_for_delayed_result_then_idles() {
    Harness h;
    h.sim.mode[0] = 0;
    h.sim.delay_position[0] = true;
    h.sim.after_position = [&h]() { h.sim.button[0] = 0; };
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0);
    CHECK(has(h.sim.calls, "send_position#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(!has(h.sim.calls, "send_mode#0"));
    CHECK(h.sim.marker_completions == 1);
}

// A matching mode is not a successful command confirmation if an arm fault
// appears at the same time; do not clear the marker or issue further modes.
void test_short_press_with_fault_during_position_confirmation_latches() {
    Harness h;
    h.sim.mode[0] = 0;
    h.sim.delay_position[0] = true;
    h.sim.after_position = [&h]() { h.sim.button[0] = 0; h.sim.error[0] = 2; };
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(has(h.sim.calls, "send_position#0"));
    CHECK(!has(h.sim.calls, "send_idle#0"));
    CHECK(!has(h.sim.calls, "send_mode#0"));
    CHECK(h.sim.marker_completions == 0);
}

void test_short_press_waits_for_stationary_feedback_before_idle() {
    Harness h;
    h.sim.mode[0] = 0;
    h.sim.delay_position[0] = true;
    h.sim.after_position = [&h]() { h.sim.button[0] = 0; h.sim.vel[0] = 1.0f; };
    h.sim.button[0] = 1;
    int drain_count = 0;
    h.before_poll = [&h, &drain_count]() {
        if (has(h.sim.calls, "send_position#0") && ++drain_count >= 8)
            h.sim.vel[0] = 0.0f;
    };
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0);
    CHECK(h.sim.vel[0] == 0.0f);
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(drain_count >= 4);
    CHECK(h.log.str().find("exit deferred reason=velocity_before_idle") != std::string::npos);
}

void test_short_press_during_mode_waits_for_delayed_result_then_idles() {
    Harness h;
    h.sim.delay_mode[0] = true;
    h.sim.after_mode = [&h]() { h.sim.button[0] = 0; };
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0);
    CHECK(has(h.sim.calls, "send_mode#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(h.sim.marker_completions == 1);
}

void test_short_press_during_drag_enable_waits_then_turns_drag_off_and_idles() {
    Harness h;
    h.sim.delay_drag[0] = true;
    h.sim.after_drag = [&h]() { h.sim.button[0] = 0; };
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0 && h.sim.drag[0] == 0);
    CHECK(has(h.sim.calls, "send_drag_on#0"));
    CHECK(has(h.sim.calls, "send_drag_off#0"));
    CHECK(has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.marker_completions == 1);
}

void test_short_press_with_unconfirmed_delayed_command_latches_without_cleanup() {
    Harness h;
    h.sim.delay_mode[0] = true;
    h.sim.after_mode = [&h]() {
        h.sim.button[0] = 0;
        h.sim.pending_mode[0] = 100;  // command result does not arrive in the evidence window
    };
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.sim.mode[0] == 1);
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(!has(h.sim.calls, "send_idle#0"));
    CHECK(h.sim.marker_completions == 0);
}

void test_short_press_with_unconfirmed_position_or_drag_latches() {
    {
        Harness h;
        h.sim.mode[0] = 0;
        h.sim.delay_position[0] = true;
        h.sim.after_position = [&h]() {
            h.sim.button[0] = 0;
            h.sim.pending_position[0] = 100;
        };
        h.sim.button[0] = 1;
        h.press(0);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(!has(h.sim.calls, "send_mode#0"));
        CHECK(!has(h.sim.calls, "send_idle#0"));
        CHECK(h.sim.marker_completions == 0);
    }
    {
        Harness h;
        h.sim.delay_drag[0] = true;
        h.sim.after_drag = [&h]() {
            h.sim.button[0] = 0;
            h.sim.pending_drag[0] = 100;
        };
        h.sim.button[0] = 1;
        h.press(0);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(!has(h.sim.calls, "send_drag_off#0"));
        CHECK(!has(h.sim.calls, "send_idle#0"));
        CHECK(h.sim.marker_completions == 0);
    }
}

void test_dual_short_press_waits_and_cleans_each_confirmed_arm() {
    Harness h;
    h.sim.mode[0] = 0;
    h.sim.delay_position[0] = true;
    h.sim.after_position = [&h]() { h.sim.button[0] = 0; };
    h.sim.after_mode = [&h]() { h.sim.button[1] = 0; };
    h.sim.button[0] = 1; h.sim.button[1] = 1;
    h.press(0); h.press(1);
    for (int k = 0; k < 6 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.mode[0] == 0 && h.sim.mode[1] == 0);
    CHECK(has(h.sim.calls, "send_position#0"));
    CHECK(has(h.sim.calls, "send_mode#1"));
    CHECK(!has(h.sim.calls, "send_drag_on#0"));
    CHECK(!has(h.sim.calls, "send_drag_on#1"));
    CHECK(h.sim.marker_completions == 1);
}

void test_short_press_on_second_arm_preserves_existing_drag() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    CHECK(h.svc->dragging(0));
    h.sim.button[1] = 1;
    h.sim.after_mode = [&h]() { h.sim.button[1] = 0; };
    h.step();
    CHECK(h.svc->phase() == drag_svc::ACTIVE);
    CHECK(h.svc->dragging(0));
    CHECK(!h.svc->dragging(1));
    CHECK(h.sim.mode[0] == 3 && h.sim.drag[0] == 1);
    CHECK(h.sim.mode[1] == 0 && h.sim.drag[1] == 0);
    CHECK(h.sim.release_count == 0);
}

void test_link_window_release_cleans_only_released_arm() {
    {
        Harness h;
        h.sim.button[0] = 1;
        h.sim.after_link = [&h]() { h.sim.button[0] = 0; };
        h.press(0);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::OBSERVE; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::OBSERVE);
        CHECK(!has(h.sim.calls, "send_position#0") && !has(h.sim.calls, "send_mode#0"));
        CHECK(h.sim.release_count == 1 && h.sim.marker_completions == 1);
    }
    {
        Harness h;
        h.sim.button[0] = 1; h.sim.button[1] = 1;
        h.sim.after_link = [&h]() { h.sim.button[0] = 0; };
        h.press(0); h.press(1);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::ACTIVE);
        CHECK(!h.svc->dragging(0) && h.svc->dragging(1));
        CHECK(!has(h.sim.calls, "send_mode#0"));
        CHECK(has(h.sim.calls, "send_mode#1"));
    }
    {
        Harness h;
        h.sim.button[0] = 1;
        h.sim.after_link = [&h]() { h.feed_enabled = false; g_clock += 2000; };
        h.press(0);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(!has(h.sim.calls, "send_position#0") && !has(h.sim.calls, "send_mode#0"));
        CHECK(h.sim.marker_completions == 0);
    }
}

void test_second_arm_rechecked_after_first_arm_entry() {
    {
        Harness h;
        h.sim.mode[0] = 0;
        h.sim.button[0] = 1; h.sim.button[1] = 1;
        h.sim.after_position = [&h]() { h.sim.button[1] = 0; };
        h.press(0); h.press(1);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::ACTIVE);
        CHECK(h.svc->dragging(0) && !h.svc->dragging(1));
        CHECK(has(h.sim.calls, "send_mode#0"));
        CHECK(!has(h.sim.calls, "send_position#1") && !has(h.sim.calls, "send_mode#1"));
    }
    {
        Harness h;
        h.opt.passive_stale_ms = 50;
        h.svc.reset(new DragService(h.arbiter, h.sim, h.log, h.opt));
        h.svc->set_clock([]() { return g_clock; });
        h.sim.feed(*h.svc, g_clock);
        h.sim.mode[0] = 0;
        h.sim.button[0] = 1; h.sim.button[1] = 1;
        h.sim.after_position = [&h]() { h.sim.stale_arm = 1; };
        h.press(0); h.press(1);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::FAULT_LATCHED; ++k) h.step();
        CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
        CHECK(!has(h.sim.calls, "send_mode#1") && !has(h.sim.calls, "send_position#1"));
    }
}

}

// Persistent exit failure: the arm cannot be brought down, so the
// physical state is flagged unknown and the session latches. While
// latched nothing may be sent and presses are ignored — there is no
// "next session" whose state could leak phantom commands into.
void test_exit_failure_latches_and_ignores_presses() {
    Harness h;
    h.sim.button[0] = 1;
    h.to_active();
    h.sim.fail_calls.insert("send_drag_off#0");
    h.sim.button[0] = 0;
    for (int k=0; k<7 && h.svc->phase()!=drag_svc::FAULT_LATCHED; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    CHECK(h.log.str().find("physical state unknown") != std::string::npos);
    const size_t mark = h.sim.calls.size();
    h.sim.button[0] = 1;
    h.press(0);
    for (int k = 0; k < 5; ++k) h.step();
    CHECK(h.svc->phase() == drag_svc::FAULT_LATCHED);
    bool phantom = false;
    for (size_t i = mark; i < h.sim.calls.size(); ++i) {
        const std::string& c = h.sim.calls[i];
        if (c.find("send_") != std::string::npos || c.find("link") == 0)
            phantom = true;
    }
    CHECK(!phantom);
}

// Field acceptance cycle: enter drag, exit normally, re-enter — run
// for the left arm and for the right arm. Every re-entry must
// re-enable from state 0; every exit must disconnect cleanly.
void test_enter_exit_reenter_both_arms() {
    for (int arm = 0; arm < 2; ++arm) {
        Harness h;
        for (int round = 0; round < 2; ++round) {
            h.sim.button[arm] = 1;
            h.press(arm);
            for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k)
                h.step();
            CHECK(h.svc->phase() == drag_svc::ACTIVE);
            CHECK(h.svc->dragging(arm));
            CHECK(h.sim.link_count == round + 1);
            h.sim.button[arm] = 0;
            h.step();
            CHECK(h.svc->phase() == drag_svc::OBSERVE);
            CHECK(!h.svc->linked());
            CHECK(h.sim.mode[arm] == 0);
            CHECK(h.sim.release_count == round + 1);
        }
        // Round 2 started from state 0, so it position-enabled first.
        CHECK(has(h.sim.calls, arm == 0 ? "send_position#0" : "send_position#1"));
    }
}

// Dual-arm session cycled twice: both enter, both exit, both re-enter.
void test_dual_session_reentry() {
    Harness h;
    for (int round = 0; round < 2; ++round) {
        h.sim.button[0] = 1; h.sim.button[1] = 1;
        h.press(0); h.press(1);
        for (int k = 0; k < 8 && h.svc->phase() != drag_svc::ACTIVE; ++k)
            h.step();
        CHECK(h.svc->phase() == drag_svc::ACTIVE);
        CHECK(h.svc->dragging(0) && h.svc->dragging(1));
        h.sim.button[0] = 0; h.sim.button[1] = 0;
        h.step();
        CHECK(h.svc->phase() == drag_svc::OBSERVE);
        CHECK(h.sim.mode[0] == 0 && h.sim.mode[1] == 0);
        CHECK(h.sim.link_count == round + 1);
        CHECK(h.sim.release_count == round + 1);
    }
}

void test_external_motion_blocks_button_commands() {
    Harness h;
    h.step();
    CHECK(h.arbiter.begin_motion("move",1,h.snapshot())==control::BeginResult::Accepted);
    CHECK(h.arbiter.accept_frame("move",1,1)==control::FrameDecision::Accepted);
    h.sim.button[0] = 1; h.press(0); h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.calls.empty());
    CHECK(!h.snapshot().safe_for_motion());
    CHECK(h.arbiter.state()==control::State::Motion);
    CHECK(h.arbiter.rejected_button_events()==1);
    h.sim.button[0] = 0; h.step();
    CHECK(h.arbiter.finish_motion("move",1,2,control::MotionResult::Confirmed,h.snapshot(),g_clock));
    CHECK(h.arbiter.state()==control::State::Idle);
    h.step();
    CHECK(h.sim.calls.empty());
    h.sim.button[0] = 1; h.press(0); h.step();
    CHECK(h.arbiter.state()==control::State::Drag);
}

void test_disabled_button_drag_keeps_passive_feedback_and_motion_interlocks() {
    Harness h(false);
    h.sim.button[0] = h.sim.button[1] = 1;
    h.press(0); h.press(1);
    for (int i = 0; i < 5; ++i) h.step();
    CHECK(h.svc->phase() == drag_svc::OBSERVE);
    CHECK(h.sim.calls.empty() && h.sim.marker_begins == 0);
    tianji_passive::ArmSample sample = {};
    CHECK(h.svc->passive_snapshot(1, g_clock, sample));
    CHECK(sample.button == 1);
    CHECK(h.arbiter.begin_motion("move",2,h.snapshot())==control::BeginResult::UnsafeSnapshot);
    h.sim.button[0] = h.sim.button[1] = 0;
    h.release_event(0); h.release_event(1); h.step();
    CHECK(h.arbiter.begin_motion("move",1,h.snapshot())==control::BeginResult::Accepted);
    CHECK(h.arbiter.accept_frame("move",1,1)==control::FrameDecision::Accepted);
    CHECK(h.arbiter.finish_motion("move",1,2,control::MotionResult::Confirmed,h.snapshot(),g_clock));
    h.arbiter.latch_fault();
    CHECK(h.arbiter.begin_motion("move",2,h.snapshot())==control::BeginResult::FaultLatched);
    CHECK(h.svc->passive_snapshot(0, g_clock, sample));
    CHECK(h.sim.calls.empty());
}

void test_exit_resumes_after_drag_off_velocity_defer() {
    Harness h; h.sim.button[0]=1; h.to_active();
    h.sim.after_drag_off=[&h]() { h.sim.vel[0]=1.0f; };
    h.sim.button[0]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::ACTIVE);
    CHECK(h.svc->arm_state(0)==drag_svc::ARM_DRAG_OFF);
    CHECK(!has(h.sim.calls,"send_idle#0"));
    h.sim.vel[0]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::OBSERVE);
    CHECK(h.sim.mode[0]==0 && h.sim.marker_completions==1);
}

void test_repress_after_drag_off_reenables_drag() {
    Harness h; h.sim.button[0]=1; h.to_active();
    h.sim.after_drag_off=[&h]() { h.sim.vel[0]=1.0f; };
    h.sim.button[0]=0; h.step();
    CHECK(h.svc->arm_state(0)==drag_svc::ARM_DRAG_OFF);
    h.sim.vel[0]=0; h.sim.button[0]=1; h.press(0); h.step();
    CHECK(h.svc->phase()==drag_svc::ACTIVE && h.svc->dragging(0));
    CHECK(h.sim.drag[0]==1);
    CHECK(std::count(h.sim.calls.begin(),h.sim.calls.end(),"send_drag_on#0")==2);
    h.sim.after_drag_off=std::function<void()>();
    h.sim.button[0]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::OBSERVE && h.sim.mode[0]==0);
}

void test_dual_exit_keeps_session_until_deferred_arm_finishes() {
    Harness h; h.sim.button[0]=h.sim.button[1]=1;
    h.press(0); h.press(1);
    for(int k=0;k<5 && h.svc->phase()!=drag_svc::ACTIVE;++k) h.step();
    CHECK(h.svc->dragging(0) && h.svc->dragging(1));
    h.sim.after_drag_off=[&h]() { if(h.sim.drag[0]==0) h.sim.vel[0]=1.0f; };
    h.sim.button[0]=h.sim.button[1]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::ACTIVE);
    CHECK(h.svc->arm_state(0)==drag_svc::ARM_DRAG_OFF);
    CHECK(h.svc->arm_state(1)==drag_svc::ARM_IDLE);
    CHECK(h.sim.marker_completions==0);
    h.sim.vel[0]=0; h.sim.after_drag_off=std::function<void()>(); h.step();
    CHECK(h.svc->phase()==drag_svc::OBSERVE && h.sim.marker_completions==1);
}

void test_repress_released_during_drag_on_is_exited() {
    Harness h; h.sim.button[0]=1; h.to_active();
    h.sim.after_drag_off=[&h]() { h.sim.vel[0]=1.0f; };
    h.sim.button[0]=0; h.step();
    CHECK(h.svc->arm_state(0)==drag_svc::ARM_DRAG_OFF);
    h.sim.vel[0]=0; h.sim.button[0]=1;
    h.sim.after_drag=[&h]() { h.sim.button[0]=0; };
    for (int k=0; k<20 && !h.svc->dragging(0); ++k) h.cycle();
    CHECK(h.svc->dragging(0));
    h.sim.after_drag_off=std::function<void()>(); h.step();
    CHECK(h.svc->phase()==drag_svc::OBSERVE && h.sim.mode[0]==0);
}

void test_repress_while_idle_command_is_confirming() {
    Harness h; h.sim.button[0]=1; h.to_active();
    bool once=false;
    h.sim.after_idle=[&]() { if(!once) { once=true; h.sim.button[0]=1; } };
    h.sim.button[0]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::ACTIVE && h.svc->dragging(0));
    CHECK(h.sim.drag[0]==1 && once);
    h.sim.after_idle=std::function<void()>(); h.sim.button[0]=0; h.step();
    CHECK(h.svc->phase()==drag_svc::OBSERVE && h.sim.mode[0]==0);
}

static void test_mode_fault_recovery(int arm, bool reset_ack) {
    Harness h;
    h.sim.mode[1-arm] = 0;
    h.sim.allow_recovery = h.sim.drained = true;
    h.sim.reset_ack = reset_ack;
    h.sim.button[arm] = 1;
    h.sim.after_mode = [&]() {
        h.sim.mode[arm] = 100; h.sim.error[arm] = 6; h.sim.button[arm] = 0;
    };
    h.press(arm);
    for (int k = 0; k < 20; ++k) h.step();
    CHECK(h.sim.resets == 1);
    CHECK(!has(h.sim.calls, "send_drag_on#0") && !has(h.sim.calls, "send_drag_on#1"));
    CHECK(h.sim.marker_completions == (reset_ack ? 1 : 0));
    CHECK(h.svc->phase() == (reset_ack ? drag_svc::OBSERVE : drag_svc::FAULT_LATCHED));
    if (reset_ack) {
        h.sim.after_mode = {};
        h.sim.button[arm] = 1;
        h.press(arm);
        for (int k = 0; k < 4; ++k) h.step();
        CHECK(h.svc->dragging(arm));
        CHECK(h.sim.resets == 1);
    }
}

int main() {
    test_mode_fault_recovery(0, true);
    test_mode_fault_recovery(1, true);
    test_mode_fault_recovery(1, false);
    test_repress_while_idle_command_is_confirming();
    test_dual_exit_keeps_session_until_deferred_arm_finishes();
    test_repress_released_during_drag_on_is_exited();
    test_exit_resumes_after_drag_off_velocity_defer();
    test_repress_after_drag_off_reenables_drag();
    test_external_motion_blocks_button_commands();
    test_disabled_button_drag_keeps_passive_feedback_and_motion_interlocks();
    test_press_activates_single_arm();
    test_release_exits_and_disconnects();
    test_dual_press_session();
    test_second_press_during_gather();
    test_held_at_start_ignored();
    test_tap_cancels_before_link();
    test_tap_before_precheck_cancels();
    test_untracked_hold_aborts();
    test_link_failure_stays_observing();
    test_marker_failure_blocks_sdk_and_release_failure_keeps_marker();
    test_stale_passive_aborts_before_link();
    test_feedback_ages_out_during_precheck();
    test_fault_during_drag_latches();
    test_mode_change_aborts_without_exit_command();
    test_passive_loss_latches();
    test_repeated_ticks_do_not_latch_before_elapsed_timeout();
    test_advanced_frame_after_long_gap_cannot_hide_stale_feedback();
    test_frozen_serial_faults();
    test_press_during_session_extends();
    test_repress_cancels_exit();
    test_shutdown_exits_drag();
    test_reentry_from_idle_state();
    test_enter_failure_aborts_cleanly();
    test_duplicate_packet_cannot_confirm_mode();
    test_fresh_feedback_without_mode_confirmation_latches(0);
    test_fresh_feedback_without_mode_confirmation_latches(1);
    test_partial_entry_keeps_first_arm_dragging();
    test_tap_on_free_arm_is_benign();
    test_exit_failure_does_not_retry_unchanged();
    test_idle_reported_failure_but_feedback_confirms();
    test_short_press_during_position_enable_waits_for_delayed_result_then_idles();
    test_short_press_with_fault_during_position_confirmation_latches();
    test_short_press_waits_for_stationary_feedback_before_idle();
    test_short_press_during_mode_waits_for_delayed_result_then_idles();
    test_short_press_during_drag_enable_waits_then_turns_drag_off_and_idles();
    test_short_press_with_unconfirmed_delayed_command_latches_without_cleanup();
    test_short_press_with_unconfirmed_position_or_drag_latches();
    test_dual_short_press_waits_and_cleans_each_confirmed_arm();
    test_short_press_on_second_arm_preserves_existing_drag();
    test_link_window_release_cleans_only_released_arm();
    test_second_arm_rechecked_after_first_arm_entry();
    test_exit_failure_latches_and_ignores_presses();
    test_enter_exit_reenter_both_arms();
    test_dual_session_reentry();
    std::cout << "all drag service tests passed" << std::endl;
    return 0;
}
