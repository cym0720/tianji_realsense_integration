#include "drag_service.hpp"
#include <cmath>
#include <cstring>
#include <ostream>
#include <string>
#include <time.h>
#include <unistd.h>

namespace drag_svc {
namespace {
const int32_t FRAME_MODULUS = 1000000;
const char* arm_name(int arm) { return arm == 0 ? "left/A" : "right/B"; }

bool serial_fresh(int32_t previous, int32_t current) {
    const int32_t delta = (current - previous + FRAME_MODULUS) % FRAME_MODULUS;
    return delta > 0 && delta < FRAME_MODULUS / 2;
}

uint64_t real_ms() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000;
}

bool still(const tianji_passive::ArmSample& s) {
    return s.vel_max <= 0.5f && std::isfinite(s.vel_max);
}
}

const char* phase_name(Phase p) {
    switch (p) {
    case OBSERVE: return "observe";
    case GATHER: return "gathering";
    case ACTIVATING: return "activating";
    case ACTIVE: return "active";
    case FAULT_LATCHED: return "fault_latched";
    }
    return "?";
}

const char* arm_state_name(ArmState s) {
    switch (s) {
    case ARM_IDLE: return "idle";
    case ARM_PRESSED: return "pressed";
    case ARM_ENABLING: return "enabling";
    case ARM_MODE_SET: return "mode_set";
    case ARM_DRAG_SET: return "drag_set";
    case ARM_DRAGGING: return "dragging";
    case ARM_EXIT_PENDING: return "exit_pending";
    case ARM_DRAG_OFF: return "drag_off";
    case ARM_IDLE_SET: return "idle_set";
    case ARM_STUCK: return "stuck";
    }
    return "?";
}

DragService::DragService(DragArmOps& ops, std::ostream& log, const Options& opt)
    : ops_(ops), log_(log), opt_(opt), clock_(real_ms), now_(0),
      phase_(OBSERVE), linked_(false), gather_deadline_(0) {
    for (int i = 0; i < 2; ++i) {
        arms_[i] = ARM_IDLE;
        last_button_[i] = false;
        std::memset(&ps_[i], 0, sizeof(ps_[i]));
        ps_ms_[i] = 0;
        ps_valid_[i] = false;
        last_ps_serial_[i] = 0;
        stale_ticks_[i] = 0;
    }
    log_line("phase=observe service=button_drag");
}

void DragService::set_drain(DrainFn drain) { drain_ = drain; }
void DragService::set_clock(ClockFn clock) { clock_ = clock ? clock : ClockFn(real_ms); }

void DragService::log_event(int arm, const char* text) const {
    log_ << "monotonic_ms=" << now_ << " arm="
         << (arm >= 0 && arm < 2 ? arm_name(arm) : "both")
         << " event=" << text << "\n";
}

void DragService::log_line(const char* text) const {
    log_ << "monotonic_ms=" << now_ << " " << text << "\n";
}

// The single writer: every state change in the whole service goes
// through here, so the log is a complete transition history and a
// forgotten cleanup becomes impossible by construction.
void DragService::transition_arm(int arm, ArmState to, const char* reason) {
    if (arm < 0 || arm > 1 || arms_[arm] == to) return;
    log_ << "monotonic_ms=" << now_ << " arm=" << arm_name(arm)
         << " state=" << arm_state_name(arms_[arm]) << "->"
         << arm_state_name(to) << " reason=" << reason << "\n";
    arms_[arm] = to;
}

void DragService::transition_phase(Phase to, const char* reason) {
    if (phase_ == to) return;
    log_ << "monotonic_ms=" << now_ << " phase=" << phase_name(to)
         << " reason=" << reason << "\n";
    phase_ = to;
}

ArmState DragService::arm_state(int arm) const {
    return (arm >= 0 && arm < 2) ? arms_[arm] : ARM_STUCK;
}

void DragService::init_tracking(int arm) {
    last_button_[arm] = ps_[arm].button == 1;
    last_ps_serial_[arm] = ps_[arm].serial;
    stale_ticks_[arm] = 0;
}

void DragService::sleep_with_drain(uint32_t ms) {
    uint32_t remaining = ms;
    do {
        const uint32_t slice = remaining > 50 ? 50 : remaining;
        if (slice) usleep(slice * 1000);
        remaining = remaining > slice ? remaining - slice : 0;
        if (drain_) drain_();
    } while (remaining > 0);
}

bool DragService::sample_fresh(int arm, uint64_t now_ms) const {
    return ps_valid_[arm] && now_ms >= ps_ms_[arm] &&
           now_ms - ps_ms_[arm] <= opt_.passive_stale_ms;
}

bool DragService::wait_passive(
        int arm,
        const std::function<bool(const tianji_passive::ArmSample&)>& pred,
        uint32_t timeout_ms, bool require_held) {
    const uint64_t deadline = real_ms() + timeout_ms;
    const int32_t initial_serial = ps_[arm].serial;
    for (;;) {
        if (require_held && sample_fresh(arm, clock_()) && ps_[arm].button != 1)
            return false;
        if (sample_fresh(arm, clock_()) &&
            serial_fresh(initial_serial, ps_[arm].serial) && pred(ps_[arm]))
            return true;
        if (real_ms() >= deadline) return false;
        sleep_with_drain(50);
    }
}

void DragService::on_passive_sample(int arm, const tianji_passive::ArmSample& s,
                                uint64_t now_ms) {
    if (arm < 0 || arm > 1) return;
    now_ = now_ms;
    // Duplicates and reordered packets never refresh command-decision
    // state; after a stale gap the tracker resynchronizes.
    if (ps_valid_[arm] && now_ms >= ps_ms_[arm] &&
        now_ms - ps_ms_[arm] <= opt_.passive_stale_ms &&
        !serial_fresh(ps_[arm].serial, s.serial)) return;
    if (ps_valid_[arm] && now_ms < ps_ms_[arm]) return;
    ps_[arm] = s;
    ps_ms_[arm] = now_ms;
    ps_valid_[arm] = true;
}

void DragService::on_passive(int arm, tianji_passive::Event event, uint64_t now_ms) {
    now_ = now_ms;
    if (arm < 0 || arm > 1 || event == tianji_passive::NONE) return;
    switch (phase_) {
    case OBSERVE:
        if (event == tianji_passive::PRESSED) {
            transition_arm(arm, ARM_PRESSED, "press");
            gather_deadline_ = now_ms + opt_.gather_ms;
            transition_phase(GATHER, "press");
            log_event(arm, "press_request");
        } else if (event == tianji_passive::HELD_AT_START) {
            log_event(arm, "held_on_start_ignored");
        } else if (event == tianji_passive::STALE) {
            log_event(arm, "passive_stale");
        }
        break;
    case GATHER:
        if (event == tianji_passive::PRESSED) {
            if (arms_[arm] != ARM_PRESSED) {
                transition_arm(arm, ARM_PRESSED, "press");
                log_event(arm, "press_request");
            }
        } else if (event == tianji_passive::RELEASED) {
            if (arms_[arm] == ARM_PRESSED) {
                transition_arm(arm, ARM_IDLE, "released");
                log_event(arm, "released");
                if (arms_[0] != ARM_PRESSED && arms_[1] != ARM_PRESSED)
                    transition_phase(OBSERVE, "gather_tap");
            }
        } else if (event == tianji_passive::HELD_AT_START) {
            log_event(arm, "held_on_start_ignored");
        }
        break;
    case ACTIVATING:
    case ACTIVE:
    case FAULT_LATCHED:
        // Events carry press bookkeeping only via sample edges in the
        // monitor; nothing here may mutate state behind the FSM's back.
        break;
    }
}

void DragService::tick(uint64_t now_ms) {
    now_ = now_ms;
    if (phase_ == GATHER) {
        const int count = (arms_[0] == ARM_PRESSED ? 1 : 0) +
                          (arms_[1] == ARM_PRESSED ? 1 : 0);
        if (count > 0 && (count == 2 || now_ms >= gather_deadline_)) {
            transition_phase(ACTIVATING, "gather complete");
            activate();
        }
    } else if (phase_ == ACTIVE) {
        monitor();
    }
}

DragService::Outcome DragService::command_outcome(
        int arm,
        const std::function<bool(const tianji_passive::ArmSample&)>& pre,
        const std::function<bool(const tianji_passive::ArmSample&)>& post) {
    // Real clock: a dead passive stream must not hang the evidence window
    // (g_clock only advances when samples arrive in tests, and now_ only
    // advances with samples in production).
    const uint64_t deadline = real_ms() + opt_.settle_window_ms;
    const int32_t first = ps_[arm].serial;
    for (;;) {
        if (real_ms() >= deadline) break;
        sleep_with_drain(50);
        if (!sample_fresh(arm, clock_())) return UNKNOWN;
        if (post(ps_[arm])) {
            // Post-state counts only with an advancing serial: a
            // duplicate packet must not fake an outcome.
            return serial_fresh(first, ps_[arm].serial) ? TOOK_EFFECT : UNKNOWN;
        }
        if (!pre(ps_[arm])) return UNKNOWN;  // state moved somewhere else
    }
    if (!sample_fresh(arm, clock_())) return UNKNOWN;
    if (!serial_fresh(first, ps_[arm].serial)) return UNKNOWN;  // dead feedback
    return pre(ps_[arm]) ? NO_EFFECT : UNKNOWN;
}

void DragService::finish_entry_failure(
        int arm, const char* reason,
        const std::function<bool(const tianji_passive::ArmSample&)>& pre) {
    // Command outcome decides teardown: provably nothing changed ->
    // physical state known -> this arm returns to idle and the session
    // keeps whatever is still active. Anything else -> unknown -> flag
    // the arm and latch. Never guess, never replay.
    if (command_outcome(arm, pre,
                        [](const tianji_passive::ArmSample&) { return false; }) != NO_EFFECT) {
        transition_arm(arm, ARM_STUCK, "outcome unknown");
        end_session(reason, true);
        return;
    }
    log_line((std::string("command failed with no effect: ") + reason).c_str());
    transition_arm(arm, ARM_IDLE, "entry aborted");
    init_tracking(arm);  // a held button must not re-trigger entry
    const int other = 1 - arm;
    if (arms_[other] == ARM_PRESSED) {
        transition_arm(other, ARM_IDLE, "entry abandoned");
        init_tracking(other);
    }
    if (arms_[other] == ARM_DRAGGING || arms_[other] == ARM_EXIT_PENDING) {
        // A sibling arm is confirmed in drag: aborting must not strand
        // it. Keep the session alive so its exit path still runs.
        if (phase_ == ACTIVATING)
            transition_phase(ACTIVE, "activation partial");
        log_event(arm, "entry_aborted_session_continues");
        return;
    }
    end_session(reason, false);
}

bool DragService::enter_arm_commands(int arm) {
    if (ps_[arm].mode == 0) {
        log_event(arm, "command_position_enable");
        const std::function<bool(const tianji_passive::ArmSample&)> pre =
            [](const tianji_passive::ArmSample& s) { return s.mode == 0; };
        if (!ops_.send_position(arm)) {
            finish_entry_failure(arm, "position enable command failed", pre);
            return false;
        }
        transition_arm(arm, ARM_ENABLING, "position commanded");
        if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) { return s.mode == 1; },
                          opt_.confirm_timeout_ms, true)) {
            finish_entry_failure(arm, "position enable not confirmed", pre);
            return false;
        }
    }
    log_event(arm, "command_drag_mode");
    const std::function<bool(const tianji_passive::ArmSample&)> pre_mode =
        [](const tianji_passive::ArmSample& s) { return s.mode == 1; };
    if (!ops_.send_mode(arm)) {
        finish_entry_failure(arm, "mode command failed", pre_mode);
        return false;
    }
    transition_arm(arm, ARM_MODE_SET, "mode commanded");
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1;
        }, opt_.confirm_timeout_ms, true)) {
        finish_entry_failure(arm, "mode not confirmed", pre_mode);
        return false;
    }
    log_event(arm, "command_drag_enable");
    const std::function<bool(const tianji_passive::ArmSample&)> pre_drag =
        [](const tianji_passive::ArmSample& s) { return s.mode == 3 && s.drag == 0; };
    if (!ops_.send_drag_on(arm)) {
        finish_entry_failure(arm, "drag command failed", pre_drag);
        return false;
    }
    transition_arm(arm, ARM_DRAG_SET, "drag commanded");
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1 && s.drag == 1;
        }, opt_.confirm_timeout_ms, true)) {
        finish_entry_failure(arm, "drag not confirmed", pre_drag);
        return false;
    }
    transition_arm(arm, ARM_DRAGGING, "drag confirmed");
    init_tracking(arm);
    if (ps_[arm].button != 1)
        transition_arm(arm, ARM_EXIT_PENDING, "released during entry");
    log_event(arm, "ready_in_drag");
    return true;
}

void DragService::activate() {
    if (!sample_fresh(0, now_) || !sample_fresh(1, now_)) {
        end_session("activate: passive feedback not fresh", true);
        return;
    }
    tianji_passive::ArmSample snap[2] = {ps_[0], ps_[1]};
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!sample_fresh(0, now_) || !sample_fresh(1, now_)) {
        end_session("activate: passive feedback not fresh", true);
        return;
    }

    bool want[2] = {false, false};
    int count = 0;
    for (int i = 0; i < 2; ++i) {
        const tianji_passive::ArmSample& b = ps_[i];
        const bool held = b.button == 1;
        if (arms_[i] == ARM_PRESSED && held) {
            if (!serial_fresh(snap[i].serial, b.serial)) {
                end_session("activate: passive feedback not fresh", true);
                return;
            }
            if (!((b.mode == 0 || b.mode == 1) && b.error == 0)) {
                end_session("activate: arm not ready (state or fault)", true);
                return;
            }
            if (!still(b)) {
                end_session("activate: arm moving or invalid feedback", true);
                return;
            }
            want[i] = true;
            ++count;
        } else if (arms_[i] != ARM_PRESSED && held) {
            end_session("activate: other arm held without a tracked press; release it first", true);
            return;
        }
    }
    if (count == 0) {
        end_session("activate: press released before entry", false);
        return;
    }
    for (int i = 0; i < 2; ++i) {
        if (want[i]) continue;
        if (!((ps_[i].mode == 0 || ps_[i].mode == 1) && ps_[i].error == 0)) {
            end_session("activate: other arm in unexpected state; not entering", true);
            return;
        }
    }

    if (!ops_.begin_session() || !ops_.link()) {
        log_line("ERROR activate: session marker or SDK link failed; manual inspection required");
        transition_phase(FAULT_LATCHED, "session start failed");
        return;
    }
    linked_ = true;
    // Linking can block while the user releases; revalidate from samples.
    sleep_with_drain(0);
    for (int i = 0; i < 2; ++i) {
        if (want[i] && (!sample_fresh(i, clock_()) || ps_[i].button != 1)) {
            end_session("activate: button released or feedback stale after link", true);
            return;
        }
    }

    for (int i = 0; i < 2; ++i) {
        if (!want[i]) continue;
        if (!enter_arm_commands(i)) return;
    }
    for (int i = 0; i < 2; ++i) {
        if (want[i]) continue;
        init_tracking(i);
    }
    transition_phase(ACTIVE, "activation complete");
}

bool DragService::enter_single(int arm) {
    log_event(arm, "press_request_active");
    transition_arm(arm, ARM_PRESSED, "press during session");
    if (!sample_fresh(arm, now_)) {
        end_session("enter: passive feedback not fresh", true);
        return false;
    }
    tianji_passive::ArmSample snap = ps_[arm];
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!sample_fresh(arm, now_) || !serial_fresh(snap.serial, ps_[arm].serial)) {
        end_session("enter: passive feedback not fresh", true);
        return false;
    }
    const tianji_passive::ArmSample& b = ps_[arm];
    if (b.button != 1) {
        transition_arm(arm, ARM_IDLE, "tap_before_entry");
        log_event(arm, "tap_before_entry");
        return false;
    }
    if ((b.mode != 0 && b.mode != 1) || b.error != 0) {
        end_session("enter: arm not ready (state or fault)", true);
        return false;
    }
    if (!still(b)) {
        end_session("enter: arm moving or invalid feedback", true);
        return false;
    }
    if (!linked_) {
        if (!ops_.begin_session() || !ops_.link()) {
            log_line("ERROR enter: session marker or SDK link failed; manual inspection required");
            transition_phase(FAULT_LATCHED, "session start failed");
            return false;
        }
        linked_ = true;
        sleep_with_drain(0);
        if (!sample_fresh(arm, clock_()) || ps_[arm].button != 1) {
            end_session("enter: button released or feedback stale after link", true);
            return false;
        }
    }
    return enter_arm_commands(arm);
}

DragService::ExitResult DragService::run_exit(int arm, bool cancel_on_repress) {
    ArmState& st = arms_[arm];
    // Step 1: drag off (skipped when already observed off).
    if (st == ARM_DRAGGING || st == ARM_EXIT_PENDING || st == ARM_DRAG_OFF) {
        if (!sample_fresh(arm, now_)) {
            log_event(arm, "exit rejected reason=sample_not_fresh");
            return EXIT_FAIL;
        }
        tianji_passive::ArmSample snap = ps_[arm];
        sleep_with_drain(opt_.precheck_gap_ms);
        if (!sample_fresh(arm, now_)) {
            log_event(arm, "exit rejected reason=sample_not_fresh");
            return EXIT_FAIL;
        }
        const tianji_passive::ArmSample& b = ps_[arm];
        if (!serial_fresh(snap.serial, b.serial)) {
            log_event(arm, "exit rejected reason=serial_not_advancing");
            return EXIT_FAIL;
        }
        if (st != ARM_DRAG_OFF) {
            if (b.mode != 3 || b.imp != 1 || b.error != 0) {
                log_event(arm, "exit rejected reason=state_changed");
                return EXIT_FAIL;
            }
            if (!still(b)) {
                // Transient: settle and retry next tick, do not kill the
                // session over a still-moving arm.
                log_event(arm, "exit deferred reason=velocity");
                return EXIT_DEFER;
            }
            if (cancel_on_repress && b.button == 1) return EXIT_CANCEL;
            if (b.drag == 1) {
                if (!ops_.send_drag_off(arm)) {
                    // Evidence decides: landed despite the error report ->
                    // continue; provably unchanged -> one retry; else fail.
                    const Outcome o = command_outcome(
                        arm,
                        [](const tianji_passive::ArmSample& s) { return s.drag == 1 && s.mode == 3; },
                        [](const tianji_passive::ArmSample& s) { return s.drag == 0; });
                    if (o == TOOK_EFFECT) {
                        log_event(arm, "drag_off landed despite send error");
                    } else if (o == NO_EFFECT && ops_.send_drag_off(arm)) {
                        log_event(arm, "drag_off retried after unchanged failure");
                    } else {
                        log_event(arm, "exit rejected reason=drag_off_command_failed");
                        return EXIT_FAIL;
                    }
                }
                transition_arm(arm, ARM_DRAG_OFF, "drag off commanded");
            } else {
                transition_arm(arm, ARM_DRAG_OFF, "drag already off");
            }
        }
        if (st == ARM_DRAG_OFF) {
            if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
                    return s.drag == 0 && s.mode == 3;
                }, opt_.confirm_timeout_ms, false)) {
                log_event(arm, "exit rejected reason=drag_off_not_confirmed");
                return EXIT_FAIL;
            }
        }
    }
    // Step 2: idle (also the rollback for mode-set/drag-set arms).
    if (arms_[arm] == ARM_DRAG_OFF || arms_[arm] == ARM_IDLE_SET ||
        arms_[arm] == ARM_MODE_SET || arms_[arm] == ARM_DRAG_SET) {
        if (arms_[arm] != ARM_IDLE_SET) {
            if (!sample_fresh(arm, clock_()) || ps_[arm].button != 0) {
                log_event(arm, "exit rejected reason=intent_changed_before_idle");
                return EXIT_FAIL;
            }
            if (!ops_.send_idle(arm)) {
                // A failed SDK call can still have reached the controller.
                // Only advancing passive feedback can establish the result.
                const Outcome outcome = command_outcome(
                    arm,
                    [](const tianji_passive::ArmSample& s) { return s.mode == 3 && s.drag == 0; },
                    [](const tianji_passive::ArmSample& s) { return s.mode == 0 && s.error == 0; });
                if (outcome != TOOK_EFFECT) {
                    log_event(arm, "exit rejected reason=idle_command_outcome_unconfirmed");
                    return EXIT_FAIL;
                }
                log_event(arm, "idle confirmed by feedback after SDK failure");
                transition_arm(arm, ARM_IDLE, "idle confirmed");
                return EXIT_OK;
            }
            transition_arm(arm, ARM_IDLE_SET, "idle commanded");
        }
        if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
                return s.mode == 0;
            }, opt_.confirm_timeout_ms, false)) {
            log_event(arm, "exit rejected reason=idle_not_confirmed");
            return EXIT_FAIL;
        }
    }
    transition_arm(arm, ARM_IDLE, "exited to state 0");
    return EXIT_OK;
}

void DragService::monitor() {
    const char* fault = NULL;
    bool new_press[2] = {false, false};
    for (int i = 0; i < 2 && !fault; ++i) {
        if (!sample_fresh(i, now_)) { fault = "passive feedback stale"; break; }
        const tianji_passive::ArmSample& s = ps_[i];
        if (arms_[i] == ARM_DRAGGING || arms_[i] == ARM_EXIT_PENDING) {
            if (s.serial == last_ps_serial_[i]) {
                if (++stale_ticks_[i] > opt_.drag_stale_ticks) {
                    fault = "passive serial not advancing";
                    break;
                }
            } else {
                stale_ticks_[i] = 0;
                last_ps_serial_[i] = s.serial;
            }
            if (s.error != 0 || s.mode == 100) { fault = "arm fault"; break; }
            if (arms_[i] == ARM_DRAGGING &&
                (s.mode != 3 || s.imp != 1 || s.drag != 1)) {
                fault = "mode changed unexpectedly";
                break;
            }
            if (arms_[i] == ARM_DRAGGING && last_button_[i] && s.button == 0) {
                transition_arm(i, ARM_EXIT_PENDING, "release");
                log_event(i, "released");
            }
            last_button_[i] = s.button == 1;
        } else {
            if (s.button == 1 && !last_button_[i]) new_press[i] = true;
            last_button_[i] = s.button == 1;
        }
    }
    if (fault) {
        log_line((std::string("ERROR fault: ") + fault).c_str());
        end_session(fault, true);
        return;
    }
    for (int i = 0; i < 2; ++i) {
        if (!new_press[i]) continue;
        if (arms_[i] != ARM_IDLE) continue;
        enter_single(i);
        if (phase_ != ACTIVE) return;
    }
    for (int i = 0; i < 2; ++i) {
        if (arms_[i] != ARM_EXIT_PENDING) continue;
        const ExitResult r = run_exit(i, true);
        if (r == EXIT_DEFER) continue;
        if (r == EXIT_CANCEL) {
            transition_arm(i, ARM_DRAGGING, "re_pressed");
            log_event(i, "re_pressed_remaining_in_drag");
            continue;
        }
        if (r == EXIT_FAIL) {
            end_session("exit preconditions failed", true);
            return;
        }
        log_event(i, "exited");
        if (arms_[0] != ARM_DRAGGING && arms_[0] != ARM_EXIT_PENDING &&
            arms_[1] != ARM_DRAGGING && arms_[1] != ARM_EXIT_PENDING) {
            end_session("all arms released", false);
            return;
        }
    }
}

void DragService::end_session(const char* reason, bool as_error) {
    if (as_error) {
        // "Attempted" = a command was issued for the arm; STUCK counts
        // (finish_entry_failure flags unknown outcomes before latching).
        bool attempted = false;
        for (int i = 0; i < 2; ++i) {
            if (arms_[i] != ARM_IDLE && arms_[i] != ARM_PRESSED) {
                attempted = true;
                break;
            }
        }
        if (!attempted) {
            // Nothing was ever sent: physical state matches observation.
            // Close the link if it is open — no state to leak.
            if (linked_) {
                const bool released = ops_.release();
                linked_ = false;
                if (!released || !ops_.complete_session()) {
                    log_line("ERROR SDK release or session marker cleanup failed");
                    transition_phase(FAULT_LATCHED, "session cleanup failed");
                    return;
                }
            }
            log_line((std::string("request rejected before control: ") + reason).c_str());
            for (int i = 0; i < 2; ++i)
                if (arms_[i] == ARM_PRESSED) transition_arm(i, ARM_IDLE, "rejected");
            transition_phase(OBSERVE, "rejected before control");
            return;
        }
        if (linked_) {
            if (!ops_.release()) log_line("ERROR SDK release failed");
            linked_ = false;
        }
        // Outcome unknown: no rollback, no replay. Bookkeeping tells the
        // truth — the arm stays flagged until a human or force-exit.
        for (int i = 0; i < 2; ++i) {
            if (arms_[i] != ARM_IDLE && arms_[i] != ARM_PRESSED)
                transition_arm(i, ARM_STUCK, "latched");
        }
        log_line((std::string("ERROR session latched; physical state unknown: ") +
                  reason).c_str());
        transition_phase(FAULT_LATCHED, reason);
        return;
    }
    if (linked_) {
        const bool released = ops_.release();
        linked_ = false;
        if (!released || !ops_.complete_session()) {
            log_line("ERROR SDK release or session marker cleanup failed");
            transition_phase(FAULT_LATCHED, "session cleanup failed");
            return;
        }
    }
    log_line((std::string("session ended: ") + reason).c_str());
    for (int i = 0; i < 2; ++i)
        if (arms_[i] != ARM_STUCK) transition_arm(i, ARM_IDLE, "session end");
    transition_phase(OBSERVE, reason);
}

void DragService::shutdown(uint64_t now_ms) {
    now_ = now_ms;
    if (linked_ || phase_ == ACTIVE) {
        log_event(-1, "shutdown");
        // Never send commands on the way out: outcome of a SIGTERM path
        // is not something to guess about.
        end_session("shutdown during active session", true);
    } else if (phase_ == GATHER || phase_ == ACTIVATING) {
        for (int i = 0; i < 2; ++i)
            if (arms_[i] == ARM_PRESSED) transition_arm(i, ARM_IDLE, "shutdown");
        transition_phase(OBSERVE, "shutdown during gather");
        log_event(-1, "shutdown_during_gather");
    }
}

}
