#include "drag_service.hpp"
#include <chrono>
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

// Serial advanced since the previous sample (same rule as the tracker).
bool serial_fresh(int32_t previous, int32_t current) {
    const int32_t delta = (current - previous + FRAME_MODULUS) % FRAME_MODULUS;
    return delta > 0 && delta < FRAME_MODULUS / 2;
}

// Independent clock for confirmation timeouts: now_ only advances when
// passive samples arrive, and a dead passive stream must not hang waits.
uint64_t real_ms() {
    timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000;
}
}

DragService::DragService(DragArmOps& ops, std::ostream& log, const Options& opt)
    : ops_(ops), log_(log), opt_(opt), now_(0),
      phase_(OBSERVE), linked_(false), gather_deadline_(0) {
    for (int i = 0; i < 2; ++i) {
        S_[i] = false; last_press_ms_[i] = 0;
        dragging_[i] = false; entered_[i] = false; pending_exit_[i] = false;
        last_button_[i] = false;
        std::memset(&ps_[i], 0, sizeof(ps_[i]));
        ps_ms_[i] = 0; ps_valid_[i] = false;
        last_ps_serial_[i] = 0; stale_ticks_[i] = 0;
    }
    log_line("phase=observe service=button_drag");
}

void DragService::set_drain(DrainFn drain) { drain_ = drain; }

void DragService::log_event(int arm, const char* text) const {
    log_ << "monotonic_ms=" << now_ << " arm="
         << (arm >= 0 && arm < 2 ? arm_name(arm) : "both")
         << " event=" << text << "\n";
}

void DragService::log_line(const char* text) const {
    log_ << "monotonic_ms=" << now_ << " " << text << "\n";
}

void DragService::clear_gather() {
    S_[0] = false; S_[1] = false; gather_deadline_ = 0;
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
        uint32_t timeout_ms) {
    const uint64_t deadline = real_ms() + timeout_ms;
    for (;;) {
        if (sample_fresh(arm, now_) && pred(ps_[arm])) return true;
        if (real_ms() >= deadline) return false;
        sleep_with_drain(50);
    }
}

void DragService::on_passive_sample(int arm, const tianji_passive::ArmSample& s,
                                    uint64_t now_ms) {
    if (arm < 0 || arm > 1) return;
    now_ = now_ms;
    ps_[arm] = s;
    ps_ms_[arm] = now_ms;
    ps_valid_[arm] = true;
}

void DragService::on_passive(int arm, tianji_passive::Event event, uint64_t now_ms) {
    now_ = now_ms;
    if (arm < 0 || arm > 1 || event == tianji_passive::NONE) return;
    if (event == tianji_passive::PRESSED) last_press_ms_[arm] = now_ms;
    switch (phase_) {
    case OBSERVE:
        if (event == tianji_passive::PRESSED) {
            S_[arm] = true;
            gather_deadline_ = now_ms + opt_.gather_ms;
            phase_ = GATHER;
            log_event(arm, "press_request");
            log_line("phase=gathering");
        } else if (event == tianji_passive::HELD_AT_START) {
            log_event(arm, "held_on_start_ignored");
        } else if (event == tianji_passive::STALE) {
            log_event(arm, "passive_stale");
        }
        break;
    case GATHER:
        if (event == tianji_passive::PRESSED) {
            if (!S_[arm]) { S_[arm] = true; log_event(arm, "press_request"); }
        } else if (event == tianji_passive::RELEASED) {
            if (S_[arm]) {
                S_[arm] = false;
                log_event(arm, "released");
                if (!S_[0] && !S_[1]) {
                    clear_gather();
                    phase_ = OBSERVE;
                    log_event(-1, "activation_cancelled reason=gather_tap");
                    log_line("phase=observe");
                }
            }
        } else if (event == tianji_passive::HELD_AT_START) {
            log_event(arm, "held_on_start_ignored");
        }
        break;
    case ACTIVE:
        // Passive samples carry the state while active; events only keep
        // the press bookkeeping fresh (done above).
        break;
    }
}

void DragService::tick(uint64_t now_ms) {
    now_ = now_ms;
    if (phase_ == GATHER) {
        const int count = (S_[0] ? 1 : 0) + (S_[1] ? 1 : 0);
        if (count > 0 && (count == 2 || now_ms >= gather_deadline_)) activate();
    } else if (phase_ == ACTIVE) {
        monitor();
    }
}

void DragService::activate() {
    log_line("phase=activating");
    // Precheck from passive samples: they flow regardless of where the
    // controller aims its status stream.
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
        if (S_[i] && held) {
            if (!serial_fresh(snap[i].serial, b.serial)) {
                end_session("activate: passive feedback not fresh", true);
                return;
            }
            const bool ready = (b.mode == 0 || b.mode == 1) && b.error == 0;
            if (!ready) { end_session("activate: arm not ready (state or fault)", true); return; }
            if (!(b.vel_max <= 0.5f) || !std::isfinite(b.vel_max)) {
                end_session("activate: arm moving or invalid feedback", true);
                return;
            }
            want[i] = true; ++count;
        } else if (!S_[i] && held) {
            end_session("activate: other arm held without a tracked press; release it first", true);
            return;
        }
    }
    if (count == 0) { end_session("activate: press released before entry", false); return; }
    for (int i = 0; i < 2; ++i) {
        if (want[i]) continue;
        if (!((ps_[i].mode == 0 || ps_[i].mode == 1) && ps_[i].error == 0)) {
            end_session("activate: other arm in unexpected state; not entering", true);
            return;
        }
    }

    if (!ops_.link()) {
        log_line("ERROR activate: SDK link failed");
        clear_gather();
        phase_ = OBSERVE;
        log_line("phase=observe");
        return;
    }
    linked_ = true;

    for (int i = 0; i < 2; ++i) {
        if (!want[i]) continue;
        if (ps_[i].mode == 0) {
            log_event(i, "command_position_enable");
            if (!ops_.send_position(i) ||
                !wait_passive(i, [](const tianji_passive::ArmSample& s) { return s.mode == 1; },
                              opt_.confirm_timeout_ms)) {
                end_session("activate: position enable not confirmed", true);
                return;
            }
        }
        log_event(i, "command_drag_mode");
        if (!ops_.send_mode(i)) { end_session("activate: mode command failed", true); return; }
        entered_[i] = true;
        if (!wait_passive(i, [](const tianji_passive::ArmSample& s) {
                return s.mode == 3 && s.imp == 1;
            }, opt_.confirm_timeout_ms)) {
            end_session("activate: mode not confirmed", true);
            return;
        }
        log_event(i, "command_drag_enable");
        if (!ops_.send_drag_on(i)) { end_session("activate: drag command failed", true); return; }
        if (!wait_passive(i, [](const tianji_passive::ArmSample& s) {
                return s.mode == 3 && s.imp == 1 && s.drag == 1;
            }, opt_.confirm_timeout_ms)) {
            end_session("activate: drag not confirmed", true);
            return;
        }
        dragging_[i] = true;
        last_button_[i] = ps_[i].button == 1;
        // Released while we were commanding: the monitor must exit it on
        // the first tick instead of waiting for an edge that already happened.
        pending_exit_[i] = !last_button_[i];
        last_ps_serial_[i] = ps_[i].serial;
        stale_ticks_[i] = 0;
        log_event(i, "ready_in_drag");
    }
    for (int i = 0; i < 2; ++i) {
        if (want[i]) continue;
        last_button_[i] = ps_[i].button == 1;
        last_ps_serial_[i] = ps_[i].serial;
        stale_ticks_[i] = 0;
    }
    clear_gather();
    phase_ = ACTIVE;
    log_line("phase=active");
}

bool DragService::enter_single(int arm) {
    log_event(arm, "press_request_active");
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
        log_event(arm, "tap_before_entry");  // released again; not a fault
        return false;
    }
    if ((b.mode != 0 && b.mode != 1) || b.error != 0) {
        end_session("enter: arm not ready (state or fault)", true);
        return false;
    }
    if (!(b.vel_max <= 0.5f) || !std::isfinite(b.vel_max)) {
        end_session("enter: arm moving or invalid feedback", true);
        return false;
    }
    if (!linked_) {  // defensive: ACTIVE implies linked, but never send blind
        if (!ops_.link()) { end_session("enter: SDK link failed", true); return false; }
        linked_ = true;
    }
    if (b.mode == 0) {
        log_event(arm, "command_position_enable");
        if (!ops_.send_position(arm) ||
            !wait_passive(arm, [](const tianji_passive::ArmSample& s) { return s.mode == 1; },
                          opt_.confirm_timeout_ms)) {
            end_session("enter: position enable not confirmed", true);
            return false;
        }
    }
    log_event(arm, "command_drag_mode");
    if (!ops_.send_mode(arm)) { end_session("enter: mode command failed", true); return false; }
    entered_[arm] = true;
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1;
        }, opt_.confirm_timeout_ms)) {
        end_session("enter: mode not confirmed", true);
        return false;
    }
    log_event(arm, "command_drag_enable");
    if (!ops_.send_drag_on(arm)) { end_session("enter: drag command failed", true); return false; }
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 3 && s.imp == 1 && s.drag == 1;
        }, opt_.confirm_timeout_ms)) {
        end_session("enter: drag not confirmed", true);
        return false;
    }
    dragging_[arm] = true;
    last_button_[arm] = ps_[arm].button == 1;
    pending_exit_[arm] = !last_button_[arm];
    last_ps_serial_[arm] = ps_[arm].serial;
    stale_ticks_[arm] = 0;
    log_event(arm, "ready_in_drag");
    return true;
}

DragService::ExitResult DragService::perform_exit(int arm, bool cancel_on_repress) {
    // Precheck from passive samples: the SDK receive path may be starved
    // exactly while the button is held, but the wire never stops.
    if (!sample_fresh(arm, now_)) return EXIT_FAIL;
    tianji_passive::ArmSample snap = ps_[arm];
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!sample_fresh(arm, now_)) return EXIT_FAIL;
    const tianji_passive::ArmSample& b = ps_[arm];
    if (!serial_fresh(snap.serial, b.serial)) return EXIT_FAIL;
    if (b.mode != 3 || b.imp != 1 || b.drag != 1 || b.error != 0) return EXIT_FAIL;
    if (!(b.vel_max <= 0.5f) || !std::isfinite(b.vel_max)) return EXIT_FAIL;
    if (cancel_on_repress && b.button == 1) return EXIT_CANCEL;
    if (!ops_.send_drag_off(arm)) return EXIT_FAIL;
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.drag == 0 && s.mode == 3;
        }, opt_.confirm_timeout_ms)) return EXIT_FAIL;
    if (!ops_.send_idle(arm)) return EXIT_FAIL;
    if (!wait_passive(arm, [](const tianji_passive::ArmSample& s) {
            return s.mode == 0;
        }, opt_.confirm_timeout_ms)) return EXIT_FAIL;
    return EXIT_OK;
}

int DragService::try_exit_arms(bool cancel_on_repress) {
    int failed = 0;
    for (int i = 0; i < 2; ++i) {
        if (dragging_[i]) {
            const ExitResult r = perform_exit(i, cancel_on_repress);
            if (r == EXIT_OK) {
                dragging_[i] = false;
                entered_[i] = false;
                pending_exit_[i] = false;
                last_button_[i] = false;
                log_event(i, "exited");
            } else if (r == EXIT_CANCEL) {
                pending_exit_[i] = false;
                log_event(i, "re_pressed_remaining_in_drag");
            } else {
                failed |= 1 << i;
            }
        } else if (entered_[i]) {
            // Mode was entered but drag never confirmed: just go idle.
            if (ops_.send_idle(i) &&
                wait_passive(i, [](const tianji_passive::ArmSample& s) { return s.mode == 0; },
                             opt_.confirm_timeout_ms)) {
                entered_[i] = false;
            } else {
                failed |= 1 << i;
            }
        }
    }
    return failed;
}

void DragService::monitor() {
    const char* fault = NULL;
    bool new_press[2] = {false, false};
    for (int i = 0; i < 2 && !fault; ++i) {
        if (!sample_fresh(i, now_)) { fault = "passive feedback stale"; break; }
        const tianji_passive::ArmSample& s = ps_[i];
        if (dragging_[i]) {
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
            if (s.mode != 3 || s.imp != 1 || s.drag != 1) {
                fault = "mode changed unexpectedly";
                break;
            }
            if (last_button_[i] && s.button == 0) {
                pending_exit_[i] = true;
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
    // A press on a non-dragging arm extends the session before exits run,
    // so releasing one arm cannot close the connection under a new press.
    for (int i = 0; i < 2; ++i) {
        if (!new_press[i]) continue;
        enter_single(i);
        if (phase_ != ACTIVE) return;
    }
    for (int i = 0; i < 2; ++i) {
        if (!pending_exit_[i] || !dragging_[i]) continue;
        const ExitResult r = perform_exit(i, true);
        if (r == EXIT_CANCEL) {
            pending_exit_[i] = false;
            log_event(i, "re_pressed_remaining_in_drag");
            continue;
        }
        if (r == EXIT_FAIL) { end_session("exit preconditions failed", true); return; }
        pending_exit_[i] = false;
        dragging_[i] = false;
        entered_[i] = false;
        last_button_[i] = false;
        log_event(i, "exited");
        if (!dragging_[0] && !dragging_[1]) {
            end_session("all arms released", false);
            return;
        }
    }
}

void DragService::end_session(const char* reason, bool as_error) {
    int failed = try_exit_arms(false);
    if (failed && linked_) {
        // Automatic recovery: a fresh link re-pins the controller's
        // status stream and refreshes the SDK TX path; retry once.
        log_line("recovery: reconnecting to retry exit");
        if (!ops_.release()) log_line("ERROR recovery: SDK release failed");
        linked_ = false;
        if (ops_.link()) {
            linked_ = true;
            failed = try_exit_arms(false);
        } else {
            log_line("ERROR recovery: SDK link failed");
        }
    }
    if (failed) {
        log_line((std::string("ERROR arms not idle (mask=") +
                  char('0' + failed) + "); run --force-exit as last resort").c_str());
    }
    if (linked_) {
        if (!ops_.release()) log_line("ERROR SDK release failed");
        linked_ = false;
    }
    if (as_error) log_line((std::string("ERROR session aborted: ") + reason).c_str());
    else log_line((std::string("session ended: ") + reason).c_str());
    // Abandon every per-session flag whether or not the exits succeeded:
    // the next session must start from a clean slate. A still-stuck arm
    // is refused by the mode precheck, which is the safe direction —
    // stale flags would instead fire phantom commands into it.
    for (int i = 0; i < 2; ++i) {
        dragging_[i] = false;
        entered_[i] = false;
        pending_exit_[i] = false;
        last_button_[i] = false;
        stale_ticks_[i] = 0;
        last_ps_serial_[i] = 0;
    }
    clear_gather();
    phase_ = OBSERVE;
    log_line("phase=observe");
}

void DragService::shutdown(uint64_t now_ms) {
    now_ = now_ms;
    if (linked_ || phase_ == ACTIVE) {
        log_event(-1, "shutdown");
        end_session("shutdown", false);
    } else if (phase_ == GATHER) {
        clear_gather();
        phase_ = OBSERVE;
        log_event(-1, "shutdown_during_gather");
        log_line("phase=observe");
    }
}

}
