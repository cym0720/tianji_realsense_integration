// Host unit tests for the button-triggered drag service core
// (examples/tianji_autostart/src/drag_service.cpp). The hardware layer is
// replaced by a fake controller, so these tests run without the SDK,
// without a robot and without root.
#include "drag_service.hpp"
#include "state.hpp"
#include <cstring>
#include <functional>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>

using drag_svc::DragService;

namespace {

struct FakeOps : public drag_svc::DragArmOps {
    int state[2], imp[2], drag[2], err[2], button[2];
    long serial[2], step[2];
    bool link_ok, read_ok;
    int link_count, release_count;
    std::vector<std::string> calls;
    std::set<std::string> fail_calls;

    FakeOps() {
        for (int i = 0; i < 2; ++i) {
            state[i] = 1; imp[i] = 0; drag[i] = 0; err[i] = 0; button[i] = 0;
            serial[i] = 100 + i; step[i] = 1;
        }
        link_ok = read_ok = true;
        link_count = release_count = 0;
    }

    bool link() { ++link_count; calls.push_back("link"); return link_ok; }
    bool release() { ++release_count; calls.push_back("release"); return true; }

    bool read(DCSS& d) {
        if (!read_ok) return false;
        std::memset(&d, 0, sizeof(d));
        for (int i = 0; i < 2; ++i) {
            serial[i] += step[i];
            d.m_Out[i].m_OutFrameSerial = static_cast<int32_t>(serial[i]);
            d.m_Out[i].m_TipDI = static_cast<FX_UCHAR>(button[i]);
            d.m_State[i].m_CurState = state[i];
            d.m_State[i].m_CmdState = state[i];
            d.m_State[i].m_ERRCode = err[i];
            d.m_In[i].m_ImpType = imp[i];
            d.m_In[i].m_DragSpType = drag[i];
            for (int j = 0; j < 7; ++j) {
                d.m_Out[i].m_FB_Joint_Pos[j] = 0.f;
                d.m_Out[i].m_FB_Joint_Vel[j] = 0.f;
            }
        }
        calls.push_back("read");
        return true;
    }

    bool do_call(const char* name, int arm, const std::function<bool()>& effect) {
        const std::string key = std::string(name) + "#" + (arm == 0 ? "0" : "1");
        calls.push_back(key);
        if (fail_calls.count(key) || fail_calls.count(name)) return false;
        return effect();
    }

    bool enter_position(int arm) {
        return do_call("enter_position", arm, [&]() {
            if (state[arm] != 0) return false;
            state[arm] = 1; return true;
        });
    }
    bool enter_mode(int arm) {
        return do_call("enter_mode", arm, [&]() {
            if (state[arm] != 1) return false;
            state[arm] = 3; imp[arm] = 1; return true;
        });
    }
    bool enter_drag(int arm) {
        return do_call("enter_drag", arm, [&]() {
            if (state[arm] != 3 || imp[arm] != 1) return false;
            drag[arm] = 1; return true;
        });
    }
    bool exit_drag(int arm) {
        return do_call("exit_drag", arm, [&]() {
            if (state[arm] != 3 || drag[arm] != 1) return false;
            drag[arm] = 0; return true;
        });
    }
    bool idle(int arm) {
        return do_call("idle", arm, [&]() {
            if (drag[arm] == 1) return false;  // cannot disable while dragging
            state[arm] = 0; imp[arm] = 0; return true;
        });
    }
};

drag_svc::Options fast_options() {
    drag_svc::Options o;
    o.gather_ms = 300;
    o.precheck_gap_ms = 0;
    o.feedback_timeout_ms = 500;
    o.feedback_poll_ms = 10;
    o.drag_stale_ticks = 10;
    return o;
}

bool has(const std::vector<std::string>& calls, const std::string& key) {
    for (size_t i = 0; i < calls.size(); ++i)
        if (calls[i] == key) return true;
    return false;
}

#define CHECK(x) do { if (!(x)) { \
    std::cerr << "FAIL line " << __LINE__ << ": " << #x \
              << "\n--- log ---\n" << log.str() << "--- calls ---\n"; \
    for (size_t i = 0; i < fake.calls.size(); ++i) std::cerr << fake.calls[i] << " "; \
    std::cerr << std::endl; std::abort(); } } while (0)

// Press left, hold: one-arm activation in an already position-mode arm.
void test_press_activates_single_arm() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    CHECK(svc.phase() == DragService::GATHER);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.linked());
    CHECK(svc.dragging(0));
    CHECK(!svc.dragging(1));
    CHECK(fake.link_count == 1);
    CHECK(has(fake.calls, "enter_mode#0"));
    CHECK(has(fake.calls, "enter_drag#0"));
    CHECK(!has(fake.calls, "enter_mode#1"));
    CHECK(!has(fake.calls, "enter_position#0"));  // already state 1
}

// Release the button: exit drag, disable the arm, disconnect.
void test_release_exits_and_disconnects() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    fake.button[0] = 0;
    svc.tick(400);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(!svc.linked());
    CHECK(!svc.dragging(0));
    CHECK(has(fake.calls, "exit_drag#0"));
    CHECK(has(fake.calls, "idle#0"));
    CHECK(fake.release_count == 1);
    CHECK(fake.state[0] == 0);  // disabled as decided
}

// Both arms pressed in the same window: both enter, both exit, one disconnect.
void test_dual_press_session() {
    FakeOps fake; fake.button[0] = 1; fake.button[1] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.on_passive(1, tianji_passive::PRESSED, 0);
    svc.tick(0);  // both in set -> activate immediately
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(0) && svc.dragging(1));
    CHECK(has(fake.calls, "enter_mode#0") && has(fake.calls, "enter_mode#1"));
    fake.button[0] = 0; fake.button[1] = 0;
    svc.tick(100);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(has(fake.calls, "exit_drag#0") && has(fake.calls, "exit_drag#1"));
    CHECK(fake.release_count == 1);
}

// A second press during the gather window joins the same activation.
void test_second_press_during_gather() {
    FakeOps fake; fake.button[0] = 1; fake.button[1] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.on_passive(1, tianji_passive::PRESSED, 100);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(0) && svc.dragging(1));
}

// A press buffered during activation is drained and still joins.
void test_second_press_drained_during_activation() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    std::vector<std::function<void()> > actions;
    svc.set_drain([&actions, &fake, &svc]() {
        if (actions.empty()) return;
        std::function<void()> f = actions.front();
        actions.erase(actions.begin());
        f();
    });
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    actions.push_back([&fake, &svc]() {
        fake.button[1] = 1;
        svc.on_passive(1, tianji_passive::PRESSED, 50);
    });
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(0) && svc.dragging(1));
    CHECK(fake.link_count == 1);
}

// Button already held at startup never triggers an activation.
void test_held_at_start_ignored() {
    FakeOps fake;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::HELD_AT_START, 0);
    svc.tick(1000);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 0);
}

// Press then release inside the gather window: no SDK connection at all.
void test_tap_cancels_before_link() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.on_passive(0, tianji_passive::RELEASED, 100);
    CHECK(svc.phase() == DragService::OBSERVE);
    svc.tick(500);
    CHECK(fake.link_count == 0);
    CHECK(fake.release_count == 0);
}

// Press released before the SDK precheck (event lost): quiet cancel after link.
void test_tap_before_precheck_cancels() {
    FakeOps fake;  // button stays 0 at precheck reads
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 1);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "enter_mode#0"));
}

// The other arm held without a tracked press aborts activation (no stale hold).
void test_untracked_hold_aborts() {
    FakeOps fake; fake.button[0] = 1; fake.button[1] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 1);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "enter_mode#0"));
    CHECK(log.str().find("held without a tracked press") != std::string::npos);
}

// SDK link failure keeps the service observing without a release call.
void test_link_failure_stays_observing() {
    FakeOps fake; fake.button[0] = 1; fake.link_ok = false;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 1);
    CHECK(fake.release_count == 0);
}

// Feedback that never advances aborts the activation and disconnects.
void test_feedback_timeout_aborts() {
    FakeOps fake; fake.button[0] = 1;
    fake.step[0] = 0; fake.step[1] = 0;
    std::ostringstream log;
    drag_svc::Options o = fast_options();
    o.feedback_timeout_ms = 60;
    DragService svc(fake, log, o);
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 1);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "enter_mode#0"));
}

// Arm fault during drag: exit is refused (prechecks), connection dropped,
// manual handling reported.
void test_fault_during_drag() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    fake.err[0] = 3;
    svc.tick(400);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "exit_drag#0"));  // precheck refuses on fault
    CHECK(log.str().find("manual handling") != std::string::npos);
}

// External mode change during drag aborts without blindly commanding.
void test_mode_change_aborts_without_exit_command() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    fake.state[0] = 1;  // somebody took the arm out of torque mode
    svc.tick(400);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "exit_drag#0"));
}

// Frozen feedback during drag trips the staleness fault.
void test_stale_feedback_faults() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    drag_svc::Options o = fast_options();
    o.drag_stale_ticks = 2;
    DragService svc(fake, log, o);
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    fake.step[0] = 0;  // arm 0 frames freeze
    svc.tick(400);
    CHECK(svc.phase() == DragService::ACTIVE);  // tick 1: count 1
    svc.tick(500);
    CHECK(svc.phase() == DragService::ACTIVE);  // tick 2: count 2
    svc.tick(600);
    CHECK(svc.phase() == DragService::OBSERVE);  // tick 3: over limit
    CHECK(fake.release_count == 1);
}

// A press on the other arm during a session extends it without re-linking.
void test_press_during_session_extends() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.dragging(0));
    fake.button[1] = 1;  // SDK-observed press edge on the free arm
    svc.tick(400);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(1));
    CHECK(fake.link_count == 1);  // same session
    CHECK(has(fake.calls, "enter_mode#1"));
}

// Re-press during the exit precheck cancels the exit: arm stays in drag.
void test_repress_cancels_exit() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    bool flipped = false;
    svc.set_drain([&fake, &svc, &flipped]() {
        if (!flipped && svc.phase() == DragService::ACTIVE) {
            fake.button[0] = 1;  // re-pressed while the exit precheck runs
            flipped = true;
        }
    });
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.dragging(0));
    fake.button[0] = 0;  // release -> exit starts -> re-press lands in the gap
    svc.tick(400);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(0));
    CHECK(!has(fake.calls, "exit_drag#0"));
    CHECK(fake.release_count == 0);
}

// SIGTERM while dragging: best-effort exit even though the button is held.
void test_shutdown_exits_drag() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::ACTIVE);
    svc.shutdown(400);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(!svc.linked());
    CHECK(has(fake.calls, "exit_drag#0"));
    CHECK(has(fake.calls, "idle#0"));
    CHECK(fake.release_count == 1);
}

// Re-entry after a session: the arm sits in state 0 and is re-enabled first.
void test_reentry_from_idle_state() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    fake.button[0] = 0;
    svc.tick(400);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.state[0] == 0);
    // press again
    fake.button[0] = 1;
    svc.on_passive(0, tianji_passive::PRESSED, 1000);
    svc.tick(1300);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(svc.dragging(0));
    CHECK(fake.link_count == 2);
    CHECK(has(fake.calls, "enter_position#0"));
    CHECK(has(fake.calls, "enter_mode#0"));
}

// Mode switch failure during activation: nothing half-open is left behind.
void test_enter_failure_aborts_cleanly() {
    FakeOps fake; fake.button[0] = 1;
    fake.fail_calls.insert("enter_mode");
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(fake.link_count == 1);
    CHECK(fake.release_count == 1);
    CHECK(!has(fake.calls, "enter_drag#0"));
    CHECK(!has(fake.calls, "exit_drag#0"));
}

// Second arm fails to enter: the first arm is rolled back before release.
void test_partial_entry_rolls_back_first_arm() {
    FakeOps fake; fake.button[0] = 1; fake.button[1] = 1;
    fake.fail_calls.insert("enter_mode#1");
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.on_passive(1, tianji_passive::PRESSED, 0);
    svc.tick(0);
    CHECK(svc.phase() == DragService::OBSERVE);
    CHECK(has(fake.calls, "enter_drag#0"));
    CHECK(has(fake.calls, "exit_drag#0"));
    CHECK(has(fake.calls, "idle#0"));
    CHECK(fake.release_count == 1);
    CHECK(fake.state[0] == 0);
    CHECK(fake.state[1] == 1);  // untouched arm stays where it was
}

// A quick tap on the free arm during a session is ignored, not a fault.
void test_tap_on_free_arm_is_benign() {
    FakeOps fake; fake.button[0] = 1;
    std::ostringstream log;
    DragService svc(fake, log, fast_options());
    bool flipped = false;
    svc.set_drain([&fake, &svc, &flipped]() {
        if (!flipped && svc.phase() == DragService::ACTIVE) {
            fake.button[1] = 0;  // released again before the entry precheck
            flipped = true;
        }
    });
    svc.on_passive(0, tianji_passive::PRESSED, 0);
    svc.tick(300);
    CHECK(svc.dragging(0));
    fake.button[1] = 1;  // press edge seen by the monitor
    svc.tick(400);
    CHECK(svc.phase() == DragService::ACTIVE);
    CHECK(!svc.dragging(1));
    CHECK(!has(fake.calls, "enter_mode#1"));
    CHECK(fake.release_count == 0);
    CHECK(log.str().find("tap_before_entry") != std::string::npos);
}

}

int main() {
    test_press_activates_single_arm();
    test_release_exits_and_disconnects();
    test_dual_press_session();
    test_second_press_during_gather();
    test_second_press_drained_during_activation();
    test_held_at_start_ignored();
    test_tap_cancels_before_link();
    test_tap_before_precheck_cancels();
    test_untracked_hold_aborts();
    test_link_failure_stays_observing();
    test_feedback_timeout_aborts();
    test_fault_during_drag();
    test_mode_change_aborts_without_exit_command();
    test_stale_feedback_faults();
    test_press_during_session_extends();
    test_repress_cancels_exit();
    test_shutdown_exits_drag();
    test_reentry_from_idle_state();
    test_enter_failure_aborts_cleanly();
    test_partial_entry_rolls_back_first_arm();
    test_tap_on_free_arm_is_benign();
    std::cout << "all drag service tests passed" << std::endl;
    return 0;
}
