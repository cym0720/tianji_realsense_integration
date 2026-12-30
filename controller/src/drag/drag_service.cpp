#include "drag_service.hpp"
#include <cmath>
#include <cstring>
#include <ostream>
#include <string>
#include <time.h>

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
    if (to != ACTIVATING) activation_step_ = ActivationStep::None;
    if (to == OBSERVE || to == FAULT_LATCHED)
        for (auto& p : pending_) p = Pending();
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

bool DragService::release_link() {
    control::TraceStep sdk(trace_, "drag_sdk_release");
    linked_ = false;
    return ops_.release();
}

bool DragService::permits_write(int arm, bool entry, uint64_t now) const {
    if (arm < 0 || arm > 1 || !linked_ || !owns_drag() ||
        (phase_ != ACTIVATING && phase_ != ACTIVE) ||
        !sample_fresh(0, now) || !sample_fresh(1, now)) return false;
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
    // Persisting completion can block. The ingress fence belongs at actual
    // handoff, not at the tick that started the cleanup.
    if (!ops_.complete_session() || !arbiter_.finish_drag(confirmation, clock_())) {
        transition_phase(FAULT_LATCHED, "drag handoff completion failed");
        return;
    }
    log_event(-1, "drag_handoff_complete");
}

void DragService::init_tracking(int arm) {
    last_button_[arm] = ps_[arm].button == 1;
}

bool DragService::sample_fresh(int arm, uint64_t now_ms) const {
    return passive_available_ && ps_valid_[arm] && now_ms >= ps_ms_[arm] &&
           now_ms - ps_ms_[arm] <= opt_.passive_stale_ms;
}

void DragService::on_passive_sample(int arm, const tianji_passive::ArmSample& s,
                                uint64_t now_ms) {
    if (!passive_available_ || arm < 0 || arm > 1) return;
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

bool DragService::passive_continuity_lost(uint64_t now_ms) const {
    return !sample_fresh(0, now_ms) || !sample_fresh(1, now_ms);
}

void DragService::on_passive(int arm, tianji_passive::Event event, uint64_t now_ms) {
    now_ = now_ms;
    if (arm < 0 || arm > 1 || event == tianji_passive::NONE) return;
    if (!passive_available_ || !opt_.button_drag_enabled) return;
    if (const auto* reason = admission_block()) {
        if (event == tianji_passive::PRESSED) log_event(arm, reason);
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
    } else if (phase_ == ACTIVATING) {
        advance_activation();
    } else if (phase_ == ACTIVE) {
        monitor();
    }
}

void DragService::set_step(int arm, Step step, uint64_t timeout_ms) {
    auto& p = pending_[arm];
    p.step = step;
    p.baseline = ps_[arm].serial;
    p.deadline = clock_() + timeout_ms;
}

bool DragService::confirmed(int arm, bool matches) const {
    const auto& p = pending_[arm];
    return matches && sample_fresh(arm, now_) && ps_ms_[arm] <= p.deadline &&
           serial_fresh(p.baseline, ps_[arm].serial);
}

void DragService::finish_entry_failure(int arm, const char* reason) {
    // Unchanged feedback cannot exclude delayed execution. Never retry.
    transition_arm(arm, ARM_STUCK, "command outcome unknown");
    end_session(reason, true);
}

bool DragService::start_recovery(int arm) {
    if (!linked_ || !owns_drag() || arms_[1-arm] != ARM_IDLE ||
        !ops_.recovery_allowed() || !sample_fresh(arm, now_) ||
        ps_[arm].mode != 100 || ps_[arm].error != 6) return false;
    recovery_.begin(arm, true, true);
    recovery_serial_[0] = recovery_serial_[1] = -1;
    set_step(arm, Step::Recover, 12000);
    return true;
}

void DragService::advance_recovery(int arm) {
    control::TraceStep phase(trace_, "drag_recover_mode");
    if (now_ >= pending_[arm].deadline || !ops_.recovery_allowed()) {
        finish_entry_failure(arm, "mode not confirmed");
        return;
    }
    RecoveryObservation observation[2];
    bool new_pair = true, valid_pair = true;
    for (int i = 0; i < 2; ++i) {
        const auto& s = ps_[i];
        auto& o = observation[i];
        o.fresh = sample_fresh(i, now_) && now_ - ps_ms_[i] <= 100;
        o.advancing = ps_advancing_[i];
        o.button_released = s.button == 0;
        o.stationary = s.drag == 0 && still(s);
        o.mode = s.mode; o.error = s.error; o.serial = s.serial;
        new_pair = new_pair && recovery_serial_[i] != s.serial;
        const bool fault = i == arm && recovery_.state() != DragFaultRecovery::VERIFYING;
        valid_pair = valid_pair && o.fresh && o.advancing && o.button_released &&
                     o.stationary && o.mode == (fault ? 100 : 0) && o.error == (fault ? 6 : 0);
    }
    if (!new_pair && valid_pair) return;
    const bool drained = valid_pair && ops_.recovery_queue_drained();
    for (int i = 0; i < 2; ++i) {
        observation[i].queue_drained = drained;
        recovery_serial_[i] = observation[i].serial;
    }
    const auto state = recovery_.observe(now_, observation);
    if (state == DragFaultRecovery::READY_TO_RESET) {
        log_event(arm, "entry fault recovery: requesting one reset");
        const bool sent = owns_drag() && passive_available_ && ops_.recovery_allowed() && ops_.submit_fault_reset(arm);
        if (!recovery_.reset_sent(sent, clock_())) finish_entry_failure(arm, "mode not confirmed");
    } else if (state == DragFaultRecovery::RECOVERED) {
        if (ops_.recovery_allowed()) end_session("entry fault recovered; new press required", false);
        else finish_entry_failure(arm, "mode not confirmed");
    } else if (state == DragFaultRecovery::FAILED) {
        finish_entry_failure(arm, "mode not confirmed");
    }
}

void DragService::entry_write(int arm, Step command) {
    const char* event = command == Step::Position ? "command_position_enable" :
                        command == Step::Mode ? "command_drag_mode" : "command_drag_enable";
    const char* failed = command == Step::Position ? "position enable command failed" :
                         command == Step::Mode ? "mode command failed" : "drag command failed";
    log_event(arm, event);
    if (!permits_write(arm, true, clock_())) { finish_entry_failure(arm, failed); return; }
    bool ok;
    {
        control::TraceStep sdk(trace_, event);
        ok = command == Step::Position ? ops_.send_position(arm) :
             command == Step::Mode ? ops_.send_mode(arm) : ops_.send_drag_on(arm);
    }
    if (!ok) { finish_entry_failure(arm, failed); return; }
    transition_arm(arm, command == Step::Position ? ARM_ENABLING :
                   command == Step::Mode ? ARM_MODE_SET : ARM_DRAG_SET, "entry commanded");
    set_step(arm, command, opt_.confirm_timeout_ms);
}

void DragService::begin_entry(int arm) {
    const auto& s = ps_[arm];
    if (!sample_fresh(arm, now_) || (s.mode != 0 && s.mode != 1) || s.error || !still(s)) {
        end_session("enter: arm no longer ready before entry command", true);
        return;
    }
    if (s.button != 1) {
        set_step(arm, Step::None);
        transition_arm(arm, ARM_IDLE, "tap_before_entry");
        log_event(arm, "tap_before_entry");
        return;
    }
    entry_write(arm, s.mode == 0 ? Step::Position : Step::Mode);
}

void DragService::activate() {
    const auto now = clock_();
    if (!sample_fresh(0, now) || !sample_fresh(1, now)) {
        end_session("activate: passive feedback not fresh", true);
        return;
    }
    for (int i = 0; i < 2; ++i) precheck_serial_[i] = ps_[i].serial;
    precheck_deadline_ = now + opt_.precheck_gap_ms;
    activation_step_ = ActivationStep::Precheck;
}

void DragService::advance_activation() {
    if (activation_step_ == ActivationStep::AfterLink || activation_step_ == ActivationStep::EnterArms) {
        finish_activation();
        return;
    }
    if (activation_step_ != ActivationStep::Precheck || clock_() < precheck_deadline_) return;
    control::TraceStep phase(trace_, "drag_activate");
    if (!sample_fresh(0, clock_()) || !sample_fresh(1, clock_())) {
        end_session("activate: passive feedback not fresh", true);
        return;
    }

    auto& want = activation_want_;
    want[0] = want[1] = false;
    int count = 0;
    for (int i = 0; i < 2; ++i) {
        const tianji_passive::ArmSample& b = ps_[i];
        const bool held = b.button == 1;
        if (arms_[i] == ARM_PRESSED && held) {
            if (!serial_fresh(precheck_serial_[i], b.serial)) {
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

    bool linked = false;
    if (owns_drag() && ops_.begin_session()) {
        control::TraceStep sdk(trace_, "drag_sdk_link");
        linked = ops_.link();
    }
    if (!linked) {
        log_line("ERROR activate: session marker or SDK link failed; manual inspection required");
        transition_phase(FAULT_LATCHED, "session start failed");
        return;
    }
    linked_ = true;
    // Linking can block while the user releases. Return to the shared
    // owner cycle for a passive poll before using the feedback again.
    activation_step_ = ActivationStep::AfterLink;
    activation_arm_ = 0;
    for (int i = 0; i < 2; ++i) precheck_serial_[i] = ps_[i].serial;
}

void DragService::finish_activation() {
    control::TraceStep phase(trace_, "drag_activate_entry");
    if (activation_step_ == ActivationStep::AfterLink) {
        bool new_pair = true;
        for (int i = 0; i < 2; ++i) {
            if (!sample_fresh(i, now_)) {
                transition_arm(i, ARM_STUCK, "feedback stale after link");
                end_session("activate: passive feedback stale after link", true);
                return;
            }
            new_pair = new_pair && serial_fresh(precheck_serial_[i], ps_[i].serial);
        }
        if (!new_pair) return; // No post-link proof; freshness bounds the wait.
        activation_step_ = ActivationStep::EnterArms;
    }
    if (activation_arm_ < 2) {
        const int i = activation_arm_;
        if (activation_want_[i]) {
            if (pending_[i].step != Step::None) advance_arm(i);
            else if (arms_[i] == ARM_PRESSED) {
                if (!sample_fresh(0, now_) || !sample_fresh(1, now_)) {
                    end_session("activate: passive feedback stale before arm entry", true);
                    return;
                }
                if (i > 0 && !serial_fresh(precheck_serial_[i], ps_[i].serial)) return;
                begin_entry(i);
            }
            if (phase_ != ACTIVATING || pending_[i].step != Step::None) return;
        }
        ++activation_arm_;
        if (activation_arm_ < 2) precheck_serial_[activation_arm_] = ps_[activation_arm_].serial;
        return;
    }
    if (!dragging(0) && !dragging(1)) {
        end_session("all buttons released during entry", false);
        return;
    }
    for (int i = 0; i < 2; ++i) if (!dragging(i)) init_tracking(i);
    transition_phase(ACTIVE, "activation complete");
}

void DragService::enter_single(int arm) {
    log_event(arm, "press_request_active");
    transition_arm(arm, ARM_PRESSED, "press during session");
    pending_[arm].entry_rollback = false;
    set_step(arm, Step::JoinCheck, opt_.precheck_gap_ms);
}

void DragService::start_exit(int arm, bool entry_rollback) {
    pending_[arm].entry_rollback = entry_rollback;
    if (arms_[arm] == ARM_ENABLING || arms_[arm] == ARM_MODE_SET) {
        set_step(arm, Step::BeforeIdle);
    } else {
        set_step(arm, Step::ExitCheck, opt_.precheck_gap_ms);
    }
}

void DragService::exit_failure(int arm, const char* reason) {
    log_event(arm, reason);
    if (pending_[arm].entry_rollback) finish_entry_failure(arm, "released entry could not exit to idle");
    else end_session("exit preconditions failed", true);
}

void DragService::finish_exit(int arm) {
    const bool rollback = pending_[arm].entry_rollback;
    pending_[arm] = Pending();
    transition_arm(arm, ARM_IDLE, "exited to state 0");
    log_event(arm, rollback ? "released during entry; exited to state 0" : "exited");
    if (phase_ != ACTIVE) return;
    if (!rollback && ps_[arm].button == 1) enter_single(arm);
}

void DragService::before_idle(int arm) {
    const auto& s = ps_[arm];
    const bool rollback = pending_[arm].entry_rollback;
    const bool mode_ok = arms_[arm] == ARM_ENABLING ? s.mode == 1 : s.mode == 3 && s.imp == 1;
    if (!permits_write(arm, false, clock_()) || !mode_ok || s.drag != 0) {
        exit_failure(arm, "exit rejected reason=state_changed_before_idle");
        return;
    }
    if (!rollback && s.button == 1) {
        if (!still(s)) { log_deferred(arm, "repress deferred reason=velocity_or_mode"); return; }
        bool ok;
        { control::TraceStep sdk(trace_, "drag_sdk_repress"); ok = ops_.send_drag_on(arm); }
        if (!ok) { exit_failure(arm, "repress rejected reason=drag_on_unconfirmed"); return; }
        set_step(arm, Step::Repress, opt_.confirm_timeout_ms);
        return;
    }
    if (s.button != 0) { exit_failure(arm, "exit rejected reason=intent_changed_before_idle"); return; }
    if (!still(s)) {
        log_deferred(arm, "exit deferred reason=velocity_before_idle");
        if (rollback) set_step(arm, Step::Stationary, opt_.confirm_timeout_ms);
        return;
    }
    bool ok;
    { control::TraceStep sdk(trace_, "drag_sdk_idle"); ok = ops_.send_idle(arm); }
    if (ok) transition_arm(arm, ARM_IDLE_SET, "idle commanded");
    set_step(arm, ok ? Step::Idle : Step::IdleEvidence,
             ok ? opt_.confirm_timeout_ms : opt_.settle_window_ms);
}

void DragService::advance_arm(int arm) {
    const auto& p = pending_[arm];
    const auto& s = ps_[arm];
    const auto step = p.step;
    const bool expired = now_ >= p.deadline;
    const bool fresh = sample_fresh(arm, now_);
    const bool drag_mode = s.mode == 3 && s.imp == 1 && s.error == 0;
    const bool idle = s.mode == 0 && s.error == 0;
    const bool drag_on = drag_mode && s.drag == 1;
    const bool entry = step == Step::Position || step == Step::Mode || step == Step::DragOn;
    control::TraceStep phase(trace_, entry ? "drag_entry_step" :
                             step == Step::JoinCheck ? "drag_add_arm" :
                             step == Step::Recover ? "drag_recovery_step" : "drag_exit");
    if (step == Step::Recover) { advance_recovery(arm); return; }
    if (entry) {
        const bool matches = step == Step::Position ? s.mode == 1 && s.error == 0 :
                             step == Step::Mode ? drag_mode : drag_on;
        if (confirmed(arm, matches)) {
            if (s.button != 1) start_exit(arm, true);
            else if (step == Step::DragOn) {
                pending_[arm] = Pending();
                transition_arm(arm, ARM_DRAGGING, "drag confirmed");
                init_tracking(arm);
                log_event(arm, "ready_in_drag");
            } else entry_write(arm, step == Step::Position ? Step::Mode : Step::DragOn);
        } else if (expired || !passive_available_) {
            if (step == Step::Mode) {
                const bool advanced = serial_fresh(p.baseline, s.serial);
                log_ << "monotonic_ms=" << now_ << " arm=" << arm_name(arm)
                     << " event=mode_confirmation_timeout feedback="
                     << (!fresh ? "stale" : !advanced ? "no_new_frame" : "state_mismatch")
                     << " initial_serial=" << p.baseline << " last_serial=" << s.serial
                     << " mode=" << s.mode << " error=" << s.error << " imp=" << s.imp
                     << " drag=" << s.drag << " button=" << static_cast<int>(s.button) << "\n";
                if (!start_recovery(arm)) finish_entry_failure(arm, "mode not confirmed");
            } else finish_entry_failure(arm, step == Step::Position ? "position enable not confirmed" : "drag not confirmed");
        }
        return;
    }
    if (step == Step::JoinCheck) {
        if (!expired) return;
        if (!fresh || !serial_fresh(p.baseline, s.serial)) {
            end_session("enter: passive feedback not fresh", true);
        } else begin_entry(arm);
        return;
    }
    if (!fresh) { exit_failure(arm, "exit rejected reason=sample_not_fresh"); return; }
    switch (step) {
    case Step::ExitCheck:
        if (!expired) break;
        if (!serial_fresh(p.baseline, s.serial)) {
            exit_failure(arm, "exit rejected reason=serial_not_advancing");
        } else if (!drag_mode) {
            exit_failure(arm, "exit rejected reason=state_changed");
        } else if (!still(s)) {
            log_deferred(arm, "exit deferred reason=velocity");
            if (p.entry_rollback) set_step(arm, Step::Stationary, opt_.confirm_timeout_ms);
            else set_step(arm, Step::ExitCheck, opt_.precheck_gap_ms);
        } else if (!p.entry_rollback && s.button == 1) {
            pending_[arm] = Pending();
            transition_arm(arm, ARM_DRAGGING, "re_pressed");
            init_tracking(arm);
            log_event(arm, "re_pressed_remaining_in_drag");
        } else if (s.drag == 1) {
            bool ok = false;
            if (permits_write(arm, false, clock_())) {
                control::TraceStep sdk(trace_, "drag_sdk_off"); ok = ops_.send_drag_off(arm);
            }
            if (ok) transition_arm(arm, ARM_DRAG_OFF, "drag off commanded");
            set_step(arm, ok ? Step::DragOff : Step::DragOffEvidence,
                     ok ? opt_.confirm_timeout_ms : opt_.settle_window_ms);
        } else {
            transition_arm(arm, ARM_DRAG_OFF, "drag already off");
            set_step(arm, Step::DragOff, opt_.confirm_timeout_ms);
        }
        break;
    case Step::DragOffEvidence:
        if (confirmed(arm, s.drag == 0)) {
            log_event(arm, "drag_off landed despite send error");
            transition_arm(arm, ARM_DRAG_OFF, "drag off observed");
            set_step(arm, Step::DragOff, opt_.confirm_timeout_ms);
        } else if (expired || s.drag != 1 || s.mode != 3)
            exit_failure(arm, "exit rejected reason=drag_off_command_failed");
        break;
    case Step::DragOff:
        if (confirmed(arm, s.drag == 0 && s.mode == 3 && s.error == 0)) set_step(arm, Step::BeforeIdle);
        else if (expired) exit_failure(arm, "exit rejected reason=drag_off_not_confirmed");
        break;
    case Step::BeforeIdle:
        before_idle(arm);
        break;
    case Step::Stationary:
        if (confirmed(arm, (s.mode == 1 || drag_mode) && s.error == 0 && still(s))) {
            if (arms_[arm] == ARM_DRAG_SET) set_step(arm, Step::ExitCheck, opt_.precheck_gap_ms);
            else set_step(arm, Step::BeforeIdle);
        } else if (expired) finish_entry_failure(arm, "released entry did not become stationary");
        break;
    case Step::IdleEvidence:
    case Step::Idle:
        if (confirmed(arm, idle)) {
            if (step == Step::IdleEvidence) log_event(arm, "idle confirmed by feedback after SDK failure");
            finish_exit(arm);
        } else if (step == Step::IdleEvidence && (expired || s.drag != 0 || (s.mode != 1 && s.mode != 3))) {
            exit_failure(arm, "exit rejected reason=idle_command_outcome_unconfirmed");
        } else if (expired) exit_failure(arm, "exit rejected reason=idle_not_confirmed");
        break;
    case Step::Repress:
        if (confirmed(arm, drag_on)) {
            pending_[arm] = Pending();
            transition_arm(arm, ARM_DRAGGING, "re_pressed");
            last_button_[arm] = true; // Next cycle observes any release during confirmation.
            log_event(arm, "re_pressed_remaining_in_drag");
        } else if (expired) exit_failure(arm, "repress rejected reason=drag_on_unconfirmed");
        break;
    default: break;
    }
}

void DragService::monitor() {
    const char* fault = nullptr;
    bool new_press[2] = {false, false};
    const bool awaiting[2] = {pending_[0].step != Step::None, pending_[1].step != Step::None};
    for (int i = 0; i < 2 && !fault; ++i) {
        if (!sample_fresh(i, now_)) {
            log_ << "monotonic_ms=" << now_ << " arm=" << arm_name(i)
                 << " event=passive_timeout last_serial=" << (ps_valid_[i] ? ps_[i].serial : -1)
                 << " age_ms=" << (ps_valid_[i] && now_ >= ps_ms_[i] ? now_ - ps_ms_[i] : 0)
                 << " timeout_ms=" << opt_.passive_stale_ms << "\n";
            fault = "passive feedback stale (no advancing serial within timeout)";
            break;
        }
        const auto& s = ps_[i];
        if (arms_[i] == ARM_DRAGGING || arms_[i] == ARM_EXIT_PENDING ||
            arms_[i] == ARM_DRAG_OFF || arms_[i] == ARM_IDLE_SET) {
            if (s.error || s.mode == 100) { fault = "arm fault"; break; }
            if (arms_[i] == ARM_DRAGGING) {
                if (s.mode != 3 || s.imp != 1 || s.drag != 1) { fault = "mode changed unexpectedly"; break; }
                if (last_button_[i] && s.button == 0) {
                    transition_arm(i, ARM_EXIT_PENDING, "release");
                    start_exit(i, false);
                    log_event(i, "released");
                }
            }
        } else if (arms_[i] == ARM_IDLE && s.button == 1 && !last_button_[i]) new_press[i] = true;
        last_button_[i] = s.button == 1;
    }
    if (fault) {
        log_line((std::string("ERROR fault: ") + fault).c_str());
        end_session(fault, true);
        return;
    }
    for (int i = 0; i < 2 && phase_ == ACTIVE; ++i) {
        if (new_press[i]) enter_single(i);
        else if (awaiting[i]) advance_arm(i);
    }
    if (phase_ == ACTIVE && arms_[0] == ARM_IDLE && arms_[1] == ARM_IDLE)
        end_session("all arms released", false);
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
                const bool released = release_link();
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
            if (!release_link()) log_line("ERROR SDK release failed");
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
        const bool released = release_link();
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
        if (linked_ && !passive_available_) {
            // Keep the marker even if the fault occurred before the first write.
            if (!release_link()) log_line("ERROR SDK release failed");
            for (int arm = 0; arm < 2; ++arm)
                if (arms_[arm] != ARM_IDLE) transition_arm(arm, ARM_STUCK, "passive source failed");
            transition_phase(FAULT_LATCHED, "passive source failed");
        } else end_session("shutdown during active session", true);
    } else if (phase_ == GATHER || phase_ == ACTIVATING) {
        for (int i = 0; i < 2; ++i)
            if (arms_[i] == ARM_PRESSED) transition_arm(i, ARM_IDLE, "shutdown");
        arbiter_.cancel_drag_before_write(now_ms);
        transition_phase(OBSERVE, "shutdown during gather");
        log_event(-1, "shutdown_during_gather");
    }
}

}
