#pragma once
#include "FxRtCSDef.h"
#include "state.hpp"
#include <cstdint>
#include <functional>
#include <iosfwd>

// Button-triggered drag service core.
//
// Idle: passive button observation only, no SDK connection. A tracked
// press opens an on-demand SDK session: a short gather window collects
// a second arm press, the held arm(s) are switched into joint drag, and
// releasing the button exits drag and disables that arm (state 0). The
// SDK connection exists only while at least one arm is dragged.
//
// The core is pure decision logic: hardware access goes through
// DragArmOps so the state machine runs in host unit tests without the
// SDK. Passive events arrive via on_passive(); the caller drives time
// through tick().
namespace drag_svc {

struct DragArmOps {
    virtual ~DragArmOps() {}
    virtual bool link() = 0;                  // connect SDK to the controller
    virtual bool release() = 0;               // disconnect
    virtual bool read(DCSS& out) = 0;         // current controller feedback
    virtual bool enter_position(int arm) = 0; // state 0 -> 1, confirmed
    virtual bool enter_mode(int arm) = 0;     // state 1 -> 3 + joint impedance, confirmed
    virtual bool enter_drag(int arm) = 0;     // joint drag on, confirmed
    virtual bool exit_drag(int arm) = 0;      // joint drag off, confirmed
    virtual bool idle(int arm) = 0;           // state 0 (servo disabled), confirmed
};

struct Options {
    uint32_t gather_ms = 300;             // window that collects a second arm press
    uint32_t precheck_gap_ms = 300;       // gap between the two freshness reads
    uint32_t feedback_timeout_ms = 10000; // SDK feedback wait after link
    uint32_t feedback_poll_ms = 250;
    uint32_t drag_stale_ticks = 10;       // consecutive non-advancing reads -> fault
};

class DragService {
public:
    enum Phase { OBSERVE, GATHER, ACTIVE };
    typedef std::function<void()> DrainFn;

    DragService(DragArmOps& ops, std::ostream& log, const Options& opt);
    // Called while the service blocks inside tick() so buffered passive
    // packets (e.g. a second arm press) are not lost. Optional.
    void set_drain(DrainFn drain);

    // Feed one passive button event (tianji_passive::Event; NONE ignored).
    void on_passive(int arm, tianji_passive::Event event, uint64_t now_ms);
    // Drive the state machine; call every loop iteration (~100 ms).
    void tick(uint64_t now_ms);
    // SIGTERM path: best-effort exit of every dragged arm, then disconnect.
    void shutdown(uint64_t now_ms);

    Phase phase() const { return phase_; }
    bool linked() const { return linked_; }
    bool dragging(int arm) const { return arm >= 0 && arm < 2 && dragging_[arm]; }

private:
    enum ExitResult { EXIT_FAIL, EXIT_CANCEL, EXIT_OK };

    void activate();
    bool wait_feedback();
    void monitor();
    bool enter_single(int arm);
    ExitResult perform_exit(int arm, bool cancel_on_repress);
    void end_session(const char* reason, bool as_error);
    void sleep_with_drain(uint32_t ms);
    void clear_gather();
    void log_event(int arm, const char* text) const;
    void log_line(const char* text) const;

    DragArmOps& ops_;
    std::ostream& log_;
    Options opt_;
    DrainFn drain_;
    uint64_t now_;

    Phase phase_;
    bool linked_;
    bool S_[2];               // press set while gathering / activating
    uint64_t gather_deadline_;
    uint64_t last_press_ms_[2];
    bool dragging_[2];
    bool entered_[2];         // mode switch done (rollback needs idle)
    bool pending_exit_[2];
    bool sdk_button_[2];      // last SDK-observed button per arm
    int32_t last_serial_[2];
    uint32_t stale_ticks_[2];
};

}
