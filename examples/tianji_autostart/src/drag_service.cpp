#include "drag_service.hpp"
#include <chrono>
#include <cmath>
#include <cstring>
#include <ostream>
#include <string>
#include <unistd.h>

namespace drag_svc {
namespace {
const int32_t FRAME_MODULUS = 1000000;
const char* arm_name(int arm) { return arm == 0 ? "left/A" : "right/B"; }

// Serial advanced since the previous read (same rule as the passive tracker).
bool serial_fresh(int32_t previous, int32_t current) {
    const int32_t delta = (current - previous + FRAME_MODULUS) % FRAME_MODULUS;
    return delta > 0 && delta < FRAME_MODULUS / 2;
}

// Stationary with valid joint feedback (mirrors prepare/exit prechecks).
bool stationary(const DCSS& d, int arm) {
    for (int j = 0; j < 7; ++j) {
        const float p = d.m_Out[arm].m_FB_Joint_Pos[j];
        const float v = d.m_Out[arm].m_FB_Joint_Vel[j];
        if (!std::isfinite(p) || !std::isfinite(v) || std::fabs(v) > 0.5f) return false;
    }
    return true;
}
}

DragService::DragService(DragArmOps& ops, std::ostream& log, const Options& opt)
    : ops_(ops), log_(log), opt_(opt), now_(0),
      phase_(OBSERVE), linked_(false), gather_deadline_(0) {
    for (int i = 0; i < 2; ++i) {
        S_[i] = false; last_press_ms_[i] = 0;
        dragging_[i] = false; entered_[i] = false; pending_exit_[i] = false;
        sdk_button_[i] = false; last_serial_[i] = 0; stale_ticks_[i] = 0;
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
        // SDK feedback is the button source while linked; passive events
        // only keep the press bookkeeping fresh (done above).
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

bool DragService::wait_feedback() {
    long prev[2] = {-1, -1};
    bool advanced[2] = {false, false};
    const auto start = std::chrono::steady_clock::now();
    for (;;) {
        DCSS d;
        if (ops_.read(d)) {
            for (int i = 0; i < 2; ++i) {
                const long serial = d.m_Out[i].m_OutFrameSerial;
                if (serial > 0 && prev[i] > 0 && serial != prev[i]) advanced[i] = true;
                prev[i] = serial;
            }
            if (advanced[0] && advanced[1]) return true;
        }
        const long elapsed = static_cast<long>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - start).count());
        if (elapsed >= static_cast<long>(opt_.feedback_timeout_ms)) return false;
        sleep_with_drain(opt_.feedback_poll_ms);
    }
}

void DragService::activate() {
    log_line("phase=activating");
    if (!ops_.link()) {
        log_line("ERROR activate: SDK link failed");
        clear_gather();
        phase_ = OBSERVE;
        log_line("phase=observe");
        return;
    }
    linked_ = true;
    if (!wait_feedback()) {
        if (!S_[0] && !S_[1]) end_session("activate: press released before entry", false);
        else end_session("activate: SDK feedback not fresh", true);
        return;
    }
    DCSS a, b;
    if (!ops_.read(a)) { end_session("activate: feedback unavailable", true); return; }
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!ops_.read(b)) { end_session("activate: feedback unavailable", true); return; }

    // Decide which arms enter: pressed and still held join; a held arm
    // without a tracked press aborts the whole activation.
    bool want[2] = {false, false};
    int count = 0;
    for (int i = 0; i < 2; ++i) {
        const bool held = b.m_Out[i].m_TipDI == 1;
        if (S_[i] && held) { want[i] = true; ++count; }
        else if (!S_[i] && held) {
            end_session("activate: other arm held without a tracked press; release it first", true);
            return;
        }
    }
    if (count == 0) { end_session("activate: press released before entry", false); return; }

    for (int i = 0; i < 2; ++i) {
        const int st = b.m_State[i].m_CurState;
        const bool ready = (st == 0 || st == 1) && b.m_State[i].m_ERRCode == 0;
        if (!want[i]) {
            if (!ready) {
                end_session("activate: other arm in unexpected state; not entering", true);
                return;
            }
            continue;
        }
        if (!serial_fresh(a.m_Out[i].m_OutFrameSerial, b.m_Out[i].m_OutFrameSerial)) {
            end_session("activate: feedback not fresh", true);
            return;
        }
        if (!ready) { end_session("activate: arm not ready (state or fault)", true); return; }
        if (!stationary(b, i)) { end_session("activate: arm moving or invalid feedback", true); return; }
    }

    for (int i = 0; i < 2; ++i) {
        if (!want[i]) continue;
        if (b.m_State[i].m_CurState == 0) {
            log_event(i, "command_position_enable");
            if (!ops_.enter_position(i)) { end_session("activate: position enable failed", true); return; }
        }
        log_event(i, "command_drag_mode");
        if (!ops_.enter_mode(i)) { end_session("activate: mode switch failed", true); return; }
        entered_[i] = true;
        log_event(i, "command_drag_enable");
        if (!ops_.enter_drag(i)) { end_session("activate: drag enable failed", true); return; }
        dragging_[i] = true;
        sdk_button_[i] = true;
        pending_exit_[i] = false;
        stale_ticks_[i] = 0;
        last_serial_[i] = b.m_Out[i].m_OutFrameSerial;
        log_event(i, "ready_in_drag");
    }
    for (int i = 0; i < 2; ++i) {
        if (!want[i]) { sdk_button_[i] = false; stale_ticks_[i] = 0; }
    }
    clear_gather();
    phase_ = ACTIVE;
    log_line("phase=active");
}

bool DragService::enter_single(int arm) {
    log_event(arm, "press_request_active");
    DCSS a, b;
    if (!ops_.read(a)) { end_session("enter: feedback unavailable", true); return false; }
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!ops_.read(b)) { end_session("enter: feedback unavailable", true); return false; }
    if (!serial_fresh(a.m_Out[arm].m_OutFrameSerial, b.m_Out[arm].m_OutFrameSerial)) {
        end_session("enter: feedback not fresh", true);
        return false;
    }
    if (b.m_Out[arm].m_TipDI != 1) {
        log_event(arm, "tap_before_entry");  // released again; not a fault
        return false;
    }
    const int st = b.m_State[arm].m_CurState;
    if ((st != 0 && st != 1) || b.m_State[arm].m_ERRCode != 0) {
        end_session("enter: arm not ready (state or fault)", true);
        return false;
    }
    if (!stationary(b, arm)) { end_session("enter: arm moving or invalid feedback", true); return false; }
    if (st == 0) {
        log_event(arm, "command_position_enable");
        if (!ops_.enter_position(arm)) { end_session("enter: position enable failed", true); return false; }
    }
    log_event(arm, "command_drag_mode");
    if (!ops_.enter_mode(arm)) { end_session("enter: mode switch failed", true); return false; }
    entered_[arm] = true;
    log_event(arm, "command_drag_enable");
    if (!ops_.enter_drag(arm)) { end_session("enter: drag enable failed", true); return false; }
    dragging_[arm] = true;
    sdk_button_[arm] = true;
    pending_exit_[arm] = false;
    stale_ticks_[arm] = 0;
    last_serial_[arm] = b.m_Out[arm].m_OutFrameSerial;
    log_event(arm, "ready_in_drag");
    return true;
}

DragService::ExitResult DragService::perform_exit(int arm, bool cancel_on_repress) {
    DCSS a, b;
    if (!ops_.read(a)) return EXIT_FAIL;
    sleep_with_drain(opt_.precheck_gap_ms);
    if (!ops_.read(b)) return EXIT_FAIL;
    if (!serial_fresh(a.m_Out[arm].m_OutFrameSerial, b.m_Out[arm].m_OutFrameSerial)) return EXIT_FAIL;
    if (b.m_State[arm].m_CurState != 3 || b.m_In[arm].m_ImpType != 1 ||
        b.m_In[arm].m_DragSpType != 1 || b.m_State[arm].m_ERRCode != 0) return EXIT_FAIL;
    if (!stationary(b, arm)) return EXIT_FAIL;
    if (cancel_on_repress && b.m_Out[arm].m_TipDI == 1) return EXIT_CANCEL;
    if (!ops_.exit_drag(arm)) return EXIT_FAIL;
    if (!ops_.idle(arm)) return EXIT_FAIL;
    return EXIT_OK;
}

void DragService::monitor() {
    DCSS d;
    if (!ops_.read(d)) { end_session("monitor: feedback unavailable", true); return; }
    const char* fault = NULL;
    bool new_press[2] = {false, false};
    for (int i = 0; i < 2 && !fault; ++i) {
        const bool held = d.m_Out[i].m_TipDI == 1;
        if (dragging_[i]) {
            const int32_t serial = d.m_Out[i].m_OutFrameSerial;
            if (serial == last_serial_[i]) {
                if (++stale_ticks_[i] > opt_.drag_stale_ticks) { fault = "stale feedback"; break; }
            } else {
                stale_ticks_[i] = 0;
                last_serial_[i] = serial;
            }
            if (d.m_State[i].m_ERRCode != 0 || d.m_State[i].m_CurState == 100) {
                fault = "arm fault"; break;
            }
            if (d.m_State[i].m_CurState != 3 || d.m_In[i].m_ImpType != 1 ||
                d.m_In[i].m_DragSpType != 1) {
                fault = "mode changed unexpectedly"; break;
            }
            if (sdk_button_[i] && !held) { pending_exit_[i] = true; log_event(i, "released"); }
            sdk_button_[i] = held;
        } else {
            if (held && !sdk_button_[i]) new_press[i] = true;
            sdk_button_[i] = held;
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
        sdk_button_[i] = false;
        log_event(i, "exited");
        if (!dragging_[0] && !dragging_[1]) {
            end_session("all arms released", false);
            return;
        }
    }
}

void DragService::end_session(const char* reason, bool as_error) {
    for (int i = 0; i < 2; ++i) {
        if (dragging_[i]) {
            if (perform_exit(i, false) != EXIT_OK)
                log_line((std::string("ERROR exit arm=") + arm_name(i) +
                          " failed; manual handling required").c_str());
            dragging_[i] = false;
        } else if (entered_[i]) {
            if (!ops_.idle(i))
                log_line((std::string("ERROR idle arm=") + arm_name(i) +
                          " failed; manual handling required").c_str());
        }
        entered_[i] = false;
        pending_exit_[i] = false;
    }
    if (linked_) {
        if (!ops_.release()) log_line("ERROR SDK release failed");
        linked_ = false;
    }
    if (as_error) log_line((std::string("ERROR session aborted: ") + reason).c_str());
    else log_line((std::string("session ended: ") + reason).c_str());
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
