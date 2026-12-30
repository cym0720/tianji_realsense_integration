#include "drag_service.hpp"
#include "drag_fault_recovery.hpp"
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

DragService::DragService(control::ControlArbiter& arbiter, DragArmOps& ops, std::ostream& log, const Options& opt)
    : arbiter_(arbiter), ops_(ops), log_(log), opt_(opt), clock_(real_ms), now_(0),
      phase_(OBSERVE), linked_(false), gather_deadline_(0) {
    for (int i = 0; i < 2; ++i) {
        arms_[i] = ARM_IDLE;
        last_button_[i] = false;
        next_deferred_log_ms_[i] = 0;
        std::memset(&ps_[i], 0, sizeof(ps_[i]));
        ps_ms_[i] = 0;
        ps_valid_[i] = false;
        ps_advancing_[i] = false;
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

void DragService::log_deferred(int arm, const char* text) {
    if (arm < 0 || arm > 1 || now_ < next_deferred_log_ms_[arm]) return;
    log_event(arm, text);
    next_deferred_log_ms_[arm] = now_ + 2000;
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
    if (to == ARM_EXIT_PENDING) next_deferred_log_ms_[arm] = 0;
}

void DragService::transition_phase(Phase to, const char* reason) {
    if (phase_ == to) return;
    log_ << "monotonic_ms=" << now_ << " phase=" << phase_name(to)
         << " reason=" << reason << "\n";
    phase_ = to;
    if (to == FAULT_LATCHED) arbiter_.latch_fault();
}

ArmState DragService::arm_state(int arm) const {
    return (arm >= 0 && arm < 2) ? arms_[arm] : ARM_STUCK;
}

bool DragService::passive_snapshot(int arm, uint64_t now_ms, tianji_passive::ArmSample& sample, uint64_t max_age_ms) const {
    if (arm < 0 || arm > 1 || !sample_fresh(arm, now_ms) || !ps_advancing_[arm] || now_ms - ps_ms_[arm] > max_age_ms) return false;
    sample = ps_[arm]; return true;
}
bool DragService::owns_drag() const {
    return !startup_block_ && arbiter_.state() == control::State::Drag;
}

bool DragService::permits_write(int arm, bool entry, uint64_t now) const {
    if (arm < 0 || arm > 1 || !linked_ || !owns_drag() ||
        (phase_ != ACTIVATING && phase_ != ACTIVE) || !sample_fresh(arm, now)) return false;
    return ps_[arm].error == 0 && (!entry || ps_[arm].button == 1);
}

void DragService::finish_handoff(uint64_t now_ms) {
    control::Snapshot confirmation;
    for (int arm = 0; arm < 2; ++arm) {
        tianji_passive::ArmSample s;
        if (!passive_snapshot(arm, now_ms, s, 200)) return;
        auto& a = confirmation.arms[arm];
        a.feedback_fresh = true;
        a.error_free = s.error == 0;
        a.button_released = s.button == 0;
        a.state_available = s.drag == 0 && (s.mode == 0 || s.mode == 1);
        a.stationary = still(s);
    }
    if (!confirmation.safe_for_motion()) return;
    if (!ops_.complete_session() || !arbiter_.finish_drag(confirmation, now_ms)) {
        transition_phase(FAULT_LATCHED, "drag handoff completion failed");
        return;
    }
    log_event(-1, "drag_handoff_complete");
}

void DragService::init_tracking(int arm) {
    last_button_[arm] = ps_[arm].button == 1;
}

void DragService::sleep_with_drain(uint32_t ms) {
    control::TraceStep phase(trace_, "drag_wait");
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
        uint32_t timeout_ms) {
    const uint64_t deadline = real_ms() + timeout_ms;
    const int32_t initial_serial = ps_[arm].serial;
    for (;;) {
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
    // A continuity gap during active drag or external control must latch;
    // an arriving new frame cannot hide that the stream was stale.
    if (ps_valid_[arm] && now_ms >= ps_ms_[arm] &&
        now_ms - ps_ms_[arm] > opt_.passive_stale_ms &&
        (phase_ == ACTIVATING || phase_ == ACTIVE || (arbiter_.state() == control::State::Motion))) return;
    // Duplicates and reordered packets never refresh command-decision
    // state; after a stale gap the idle tracker resynchronizes.
    if (ps_valid_[arm] && !serial_fresh(ps_[arm].serial, s.serial)) {
        // Duplicates never extend freshness, even after an outage. A changed
        // serial may resynchronise only while idle after a stale gap.
        if (s.serial == ps_[arm].serial || (phase_ != OBSERVE || (arbiter_.state() == control::State::Motion)) || now_ms < ps_ms_[arm] ||
            now_ms - ps_ms_[arm] <= opt_.passive_stale_ms) return;
    }
    if (ps_valid_[arm] && now_ms < ps_ms_[arm]) return;
    if (ps_valid_[arm]) {
        ps_advancing_[arm] = serial_fresh(ps_[arm].serial, s.serial) &&
            now_ms - ps_ms_[arm] <= opt_.passive_stale_ms;
    }
    ps_[arm] = s;
    ps_ms_[arm] = now_ms;
    ps_valid_[arm] = true;
}

void DragService::on_passive(int arm, tianji_passive::Event event, uint64_t now_ms) {
    now_ = now_ms;
    if (arm < 0 || arm > 1 || event == tianji_passive::NONE) return;
    if (!opt_.button_drag_enabled) return;
    if (startup_block_) {
        if (event == tianji_passive::PRESSED) log_event(arm, startup_block_);
        return;
    }
    if (event == tianji_passive::PRESSED) {
        const auto decision = arbiter_.on_button_event();
        if (decision != control::ButtonDecision::AllowDragProcessing) {
            log_event(arm, decision == control::ButtonDecision::FaultLatched ?
                      "press_rejected_fault_latched" : "press_rejected_control_busy");
            return;
        }
    }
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
                if (arms_[0] != ARM_PRESSED && arms_[1] != ARM_PRESSED) {
                    arbiter_.cancel_drag_before_write(now_ms);
                    transition_phase(OBSERVE, "gather_tap");
                }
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
    control::TraceStep phase(trace_, "drag_tick");
    now_ = now_ms;
    if (arbiter_.state() == control::State::DragHandoff) {
        finish_handoff(now_ms);
        return;
    }
    if (!owns_drag()) return;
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

void DragService::finish_entry_failure(int arm, const char* reason) {
    // A submitted command may execute after the observation window. An
    // unchanged snapshot therefore does not prove it will never take effect.
    transition_arm(arm, ARM_STUCK, "command outcome unknown");
    end_session(reason, true);
}

bool DragService::recover_unconfirmed_mode(int arm) {
    control::TraceStep phase(trace_, "drag_recover_mode");
    if (!linked_ || !owns_drag() || arms_[1 - arm] != ARM_IDLE ||
        !ops_.recovery_allowed() || !sample_fresh(arm, clock_()) ||
        ps_[arm].mode != 100 || ps_[arm].error != 6) return false;
    const uint64_t deadline = real_ms() + 12000;
    DragFaultRecovery recovery;
    recovery.begin(arm, true, true);
    int32_t previous[2] = {-1, -1};
    bool submitted = false;
    while (real_ms() < deadline && ops_.recovery_allowed()) {
        const uint64_t now = clock_();
        RecoveryObservation observation[2];
        bool new_pair = true, valid_pair = true;
        for (int i = 0; i < 2; ++i) {
            const auto& s = ps_[i];
            auto& o = observation[i];
            o.fresh = sample_fresh(i, now) && now - ps_ms_[i] <= 100;
            o.advancing = ps_advancing_[i];
            o.button_released = s.button == 0;
            o.stationary = s.drag == 0 && still(s);
            o.mode = s.mode; o.error = s.error; o.serial = s.serial;
            new_pair = new_pair && previous[i] != s.serial;
            const bool expected_fault = i == arm && !submitted;
            valid_pair = valid_pair && o.fresh && o.advancing &&
                o.button_released && o.stationary &&
                o.mode == (expected_fault ? 100 : 0) &&
                o.error == (expected_fault ? 6 : 0);
        }
        if (new_pair || !valid_pair) {
            const bool drained = valid_pair && ops_.recovery_queue_drained();
            for (int i = 0; i < 2; ++i) {
                observation[i].queue_drained = drained;
                previous[i] = observation[i].serial;
            }
            const auto state = recovery.observe(now, observation);
            if (state == DragFaultRecovery::READY_TO_RESET) {
                if (!ops_.recovery_allowed()) return false;
                log_event(arm, "entry fault recovery: requesting one reset");
                const bool sent = owns_drag() && ops_.submit_fault_reset(arm);
                if (!recovery.reset_sent(sent, clock_())) return false;
                submitted = true;
            } else if (state == DragFaultRecovery::RECOVERED) {
                if (!ops_.recovery_allowed()) return false;
                end_session("entry fault recovered; new press required", false);
                return true;
            } else if (state == DragFaultRecovery::FAILED) {
                return false;
            }
        }
        sleep_with_drain(25);
    }
    return false;
}

bool DragService::enter_arm_commands(int arm) {
    const auto leave_if_released = [this, arm]() -> bool {
        if (!sample_fresh(arm, clock_())) {
            finish_entry_failure(arm, "feedback stale after entry command confirmation");
            return false;
        }
        if (ps_[arm].button == 1) return true;
        ExitResult result = run_exit(arm, false);
        while (result == EXIT_DEFER) {
            if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
                    return (s.mode == 1 || (s.mode == 3 && s.imp == 1)) &&
                           s.error == 0 && still(s);
                }, opt_.confirm_timeout_ms)) {
                finish_entry_failure(arm, "released entry did not become stationary");
                return false;
            }
            result = run_exit(arm, false);
        }
        if (result != EXIT_OK) {
            finish_entry_failure(arm, "released entry could not exit to idle");
            return false;
        }
        log_event(arm, "released during entry; exited to state 0");
        return true;
    };
    if (ps_[arm].mode == 0) {
        log_event(arm, "command_position_enable");
        if (!owns_drag() || !ops_.send_position(arm)) {
            finish_entry_failure(arm, "position enable command failed");
            return false;
        }
        transition_arm(arm, ARM_ENABLING, "position commanded");
        if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) { return s.mode == 1 && s.error == 0; },
                          opt_.confirm_timeout_ms)) {
            finish_entry_failure(arm, "position enable not confirmed");
            return false;
        }
        if (!leave_if_released()) return false;
        if (arms_[arm] == ARM_IDLE) return true;
    }
    log_event(arm, "command_drag_mode");
    if (!owns_drag() || !ops_.send_mode(arm)) {
        finish_entry_failure(arm, "mode command failed");
        return false;
    }
    transition_arm(arm, ARM_MODE_SET, "mode commanded");
    const int32_t initial_serial = ps_[arm].serial;
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1 && s.error == 0;
        }, opt_.confirm_timeout_ms)) {
        // Record the last accepted passive sample before any recovery action.
        // This distinguishes missing feedback from a live state mismatch;
        // neither outcome tells us what the controller did with the command.
        const uint64_t now = clock_();
        const auto& s = ps_[arm];
        const bool fresh = sample_fresh(arm, now);
        const bool advanced = serial_fresh(initial_serial, s.serial);
        log_ << "monotonic_ms=" << now << " arm=" << arm_name(arm)
             << " event=mode_confirmation_timeout feedback="
             << (!fresh ? "stale" : !advanced ? "no_new_frame" : "state_mismatch")
             << " initial_serial=" << initial_serial << " last_serial=" << s.serial
             << " mode=" << s.mode << " error=" << s.error << " imp=" << s.imp
             << " drag=" << s.drag << " button=" << static_cast<int>(s.button) << "\n";
        if (!recover_unconfirmed_mode(arm)) finish_entry_failure(arm, "mode not confirmed");
        return false;
    }
    if (!leave_if_released()) return false;
    if (arms_[arm] == ARM_IDLE) return true;
    log_event(arm, "command_drag_enable");
    if (!owns_drag() || !ops_.send_drag_on(arm)) {
        finish_entry_failure(arm, "drag command failed");
        return false;
    }
    transition_arm(arm, ARM_DRAG_SET, "drag commanded");
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1 && s.drag == 1 && s.error == 0;
        }, opt_.confirm_timeout_ms)) {
        finish_entry_failure(arm, "drag not confirmed");
        return false;
    }
    if (!leave_if_released()) return false;
    if (arms_[arm] == ARM_IDLE) return true;
    transition_arm(arm, ARM_DRAGGING, "drag confirmed");
    init_tracking(arm);
    if (ps_[arm].button != 1)
        transition_arm(arm, ARM_EXIT_PENDING, "released during entry");
    log_event(arm, "ready_in_drag");
    return true;
}

void DragService::activate() {
    control::TraceStep phase(trace_, "drag_activate");
    if (!sample_fresh(0, clock_()) || !sample_fresh(1, clock_())) {
        end_session("activate: passive feedback not fresh", true);
        return;
    }
    tianji_passive::ArmSample snap[2] = {ps_[0], ps_[1]};
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!sample_fresh(0, clock_()) || !sample_fresh(1, clock_())) {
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

    if (!owns_drag() || !ops_.begin_session() || !ops_.link()) {
        log_line("ERROR activate: session marker or SDK link failed; manual inspection required");
        transition_phase(FAULT_LATCHED, "session start failed");
        return;
    }
    linked_ = true;
    // Linking can block while the user releases; revalidate from samples.
    sleep_with_drain(0);
    for (int i = 0; i < 2; ++i) {
        if (!want[i]) continue;
        if (!sample_fresh(i, clock_())) {
            transition_arm(i, ARM_STUCK, "feedback stale after link");
            end_session("activate: passive feedback stale after link", true);
            return;
        }
        if (ps_[i].button != 1) {
            transition_arm(i, ARM_IDLE, "released after link before command");
            want[i] = false;
            log_event(i, "released after link before command");
        }
    }
    if (!want[0] && !want[1]) {
        end_session("all buttons released after link before command", false);
        return;
    }

    for (int i = 0; i < 2; ++i) {
        if (!want[i]) continue;
        if (!sample_fresh(i, clock_())) {
            transition_arm(i, ARM_STUCK, "feedback stale before entry command");
            end_session("activate: passive feedback stale before arm entry", true);
            return;
        }
        if (ps_[i].button != 1) {
            transition_arm(i, ARM_IDLE, "released before arm entry command");
            want[i] = false;
            log_event(i, "released before arm entry command");
            continue;
        }
        if ((ps_[i].mode != 0 && ps_[i].mode != 1) || ps_[i].error != 0 || !still(ps_[i])) {
            end_session("activate: arm no longer ready before entry command", true);
            return;
        }
        if (!enter_arm_commands(i)) return;
    }
    if (arms_[0] != ARM_DRAGGING && arms_[1] != ARM_DRAGGING) {
        end_session("all buttons released during entry", false);
        return;
    }
    for (int i = 0; i < 2; ++i) {
        if (want[i]) continue;
        init_tracking(i);
    }
    transition_phase(ACTIVE, "activation complete");
}

bool DragService::enter_single(int arm) {
    control::TraceStep phase(trace_, "drag_add_arm");
    log_event(arm, "press_request_active");
    transition_arm(arm, ARM_PRESSED, "press during session");
    if (!sample_fresh(arm, clock_())) {
        end_session("enter: passive feedback not fresh", true);
        return false;
    }
    tianji_passive::ArmSample snap = ps_[arm];
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!sample_fresh(arm, clock_()) || !serial_fresh(snap.serial, ps_[arm].serial)) {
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
        if (!owns_drag() || !ops_.begin_session() || !ops_.link()) {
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
    control::TraceStep phase(trace_, "drag_exit");
    ArmState& st = arms_[arm];
    // Step 1: drag off (skipped when already observed off).
    if (st == ARM_DRAGGING || st == ARM_EXIT_PENDING || st == ARM_DRAG_OFF || st == ARM_DRAG_SET) {
        if (!sample_fresh(arm, clock_())) {
            log_event(arm, "exit rejected reason=sample_not_fresh");
            return EXIT_FAIL;
        }
        tianji_passive::ArmSample snap = ps_[arm];
        sleep_with_drain(opt_.precheck_gap_ms);
        if (!sample_fresh(arm, clock_())) {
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
                log_deferred(arm, "exit deferred reason=velocity");
                return EXIT_DEFER;
            }
            if (cancel_on_repress && b.button == 1) return EXIT_CANCEL;
            if (b.drag == 1) {
                if (!owns_drag() || !ops_.send_drag_off(arm)) {
                    // Evidence decides: landed despite the error report ->
                    // continue; unchanged or unknown -> latch without retry.
                    const Outcome o = command_outcome(
                        arm,
                        [](const tianji_passive::ArmSample& s) { return s.drag == 1 && s.mode == 3; },
                        [](const tianji_passive::ArmSample& s) { return s.drag == 0; });
                    if (o == TOOK_EFFECT) {
                        log_event(arm, "drag_off landed despite send error");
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
                    return s.drag == 0 && s.mode == 3 && s.error == 0;
                }, opt_.confirm_timeout_ms)) {
                log_event(arm, "exit rejected reason=drag_off_not_confirmed");
                return EXIT_FAIL;
            }
            // A new hold after drag was already disabled is a new physical
            // request. Re-enable only after fresh, error-free and still
            // feedback; never merely relabel an arm as dragging.
            if (cancel_on_repress && ps_[arm].button == 1) {
                if (ps_[arm].imp != 1 || !still(ps_[arm])) {
                    log_deferred(arm, "repress deferred reason=velocity_or_mode");
                    return ps_[arm].imp == 1 ? EXIT_DEFER : EXIT_FAIL;
                }
                if (!owns_drag() || !ops_.send_drag_on(arm) ||
                    !wait_passive(arm, [](const tianji_passive::ArmSample& s) {
                        return s.mode == 3 && s.imp == 1 && s.drag == 1 && s.error == 0;
                    }, opt_.confirm_timeout_ms)) {
                    log_event(arm, "repress rejected reason=drag_on_unconfirmed");
                    return EXIT_FAIL;
                }
                // If the button was released while waiting, the next monitor
                // observes the falling edge and begins a normal exit.
                last_button_[arm] = true;
                return EXIT_CANCEL;
            }
        }
    }
    // Step 2: idle (also the rollback for mode-set/drag-set arms).
    if (arms_[arm] == ARM_DRAG_OFF || arms_[arm] == ARM_IDLE_SET ||
        arms_[arm] == ARM_ENABLING || arms_[arm] == ARM_MODE_SET || arms_[arm] == ARM_DRAG_SET) {
        if (arms_[arm] != ARM_IDLE_SET) {
            if (!sample_fresh(arm, clock_()) || ps_[arm].button != 0 || ps_[arm].error != 0) {
                log_event(arm, "exit rejected reason=intent_changed_before_idle");
                return EXIT_FAIL;
            }
            const bool expected_mode = arms_[arm] == ARM_ENABLING ? ps_[arm].mode == 1 : ps_[arm].mode == 3;
            if (!expected_mode || (ps_[arm].mode == 3 && ps_[arm].imp != 1) || ps_[arm].drag != 0) {
                log_event(arm, "exit rejected reason=state_changed_before_idle");
                return EXIT_FAIL;
            }
            if (!still(ps_[arm])) {
                log_deferred(arm, "exit deferred reason=velocity_before_idle");
                return EXIT_DEFER;
            }
            if (!owns_drag() || !ops_.send_idle(arm)) {
                // A failed SDK call can still have reached the controller.
                // Only advancing passive feedback can establish the result.
                const Outcome outcome = command_outcome(
                    arm,
                    [](const tianji_passive::ArmSample& s) {
                        return s.drag == 0 && (s.mode == 1 || s.mode == 3);
                    },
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
                return s.mode == 0 && s.error == 0;
            }, opt_.confirm_timeout_ms)) {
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
        if (!sample_fresh(i, now_)) {
            log_ << "monotonic_ms=" << now_ << " arm=" << arm_name(i)
                 << " event=passive_timeout last_serial=" << (ps_valid_[i] ? ps_[i].serial : -1)
                 << " age_ms=" << (ps_valid_[i] && now_ >= ps_ms_[i] ? now_ - ps_ms_[i] : 0)
                 << " timeout_ms=" << opt_.passive_stale_ms << "\n";
            fault = "passive feedback stale (no advancing serial within timeout)"; break;
        }
        const tianji_passive::ArmSample& s = ps_[i];
        if (arms_[i] == ARM_DRAGGING || arms_[i] == ARM_EXIT_PENDING ||
            arms_[i] == ARM_DRAG_OFF || arms_[i] == ARM_IDLE_SET) {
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
        if (arms_[i] != ARM_EXIT_PENDING && arms_[i] != ARM_DRAG_OFF && arms_[i] != ARM_IDLE_SET) continue;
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
        // A held button that arrived after an idle command was submitted is
        // handled only after idle is confirmed, with normal entry checks.
        if (sample_fresh(i, clock_()) && ps_[i].button == 1) {
            enter_single(i);
            if (phase_ != ACTIVE) return;
            if (arms_[i] != ARM_IDLE) continue;
        }
        if (arms_[0] == ARM_IDLE && arms_[1] == ARM_IDLE) {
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
            arbiter_.cancel_drag_before_write(clock_());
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
    const bool had_link = linked_;
    if (had_link) {
        const bool released = ops_.release();
        linked_ = false;
        if (!released || !arbiter_.start_drag_handoff()) {
            log_line("ERROR SDK release or drag handoff failed");
            transition_phase(FAULT_LATCHED, "session cleanup failed");
            return;
        }
    } else {
        arbiter_.cancel_drag_before_write(clock_());
    }
    log_line((std::string("session ended: ") + reason).c_str());
    for (int i = 0; i < 2; ++i)
        if (arms_[i] != ARM_STUCK) transition_arm(i, ARM_IDLE, "session end");
    transition_phase(OBSERVE, reason);
    if (had_link) finish_handoff(clock_());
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
        arbiter_.cancel_drag_before_write(now_ms);
        transition_phase(OBSERVE, "shutdown during gather");
        log_event(-1, "shutdown_during_gather");
    }
}

}
