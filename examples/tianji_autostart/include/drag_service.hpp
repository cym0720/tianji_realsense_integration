#pragma once
#include "FxRtCSDef.h"
#include "state.hpp"
#include <cstdint>
#include <functional>
#include <iosfwd>

// Button-triggered drag service core.
//
// Idle: passive observation only, no SDK connection. A tracked press
// opens an on-demand SDK session: the held arm(s) switch into joint
// drag, releasing exits drag and disables that arm (state 0), and the
// session disconnects when no arm is dragged.
//
// Channel split (learned the hard way on the real controller): the
// status stream's dst IP follows client activity and can move away from
// this host while a button is held, starving the SDK's UDP socket even
// though the frames stay on the wire. AF_PACKET sees every frame no
// matter the destination, so:
//   - ALL state observation (liveness, mode, button, stillness) uses
//     passive samples fed via on_passive_sample().
//   - The SDK is used only to SEND commands (link/send/release); no
//     confirmation ever depends on the SDK receive path.
//   - On any failed exit the session reconnects once (a fresh link
//     re-pins the status stream) and retries before giving up.
//
// The core is pure decision logic: hardware access goes through
// DragArmOps so host unit tests run without the SDK. Passive events
// arrive via on_passive()/on_passive_sample(); tick() drives time.
namespace drag_svc {

struct DragArmOps {
    virtual ~DragArmOps() {}
    virtual bool link() = 0;                   // connect SDK (opens TX path)
    virtual bool release() = 0;                // disconnect
    virtual bool send_position(int arm) = 0;   // request state 1
    virtual bool send_mode(int arm) = 0;       // request state 3 + joint impedance
    virtual bool send_drag_on(int arm) = 0;    // request joint drag
    virtual bool send_drag_off(int arm) = 0;   // request drag off
    virtual bool send_idle(int arm) = 0;       // request state 0 (servo disabled)
};

struct Options {
    uint32_t gather_ms = 300;             // window that collects a second arm press
    uint32_t precheck_gap_ms = 300;       // gap between the two passive precheck samples
    uint32_t passive_stale_ms = 1000;     // no passive sample for this long -> fault
    uint32_t drag_stale_ticks = 10;       // monitor ticks without serial advance -> fault
    uint32_t confirm_timeout_ms = 6000;   // wait for a commanded state via passive
};

class DragService {
public:
    enum Phase { OBSERVE, GATHER, ACTIVE };
    typedef std::function<void()> DrainFn;

    DragService(DragArmOps& ops, std::ostream& log, const Options& opt);
    // Called while the service blocks inside tick() so buffered passive
    // packets (e.g. a second press) are not lost. Optional.
    void set_drain(DrainFn drain);

    // Passive tracker events (press/release edges etc).
    void on_passive(int arm, tianji_passive::Event event, uint64_t now_ms);
    // Every decoded status frame: the state truth while a session runs.
    void on_passive_sample(int arm, const tianji_passive::ArmSample& s, uint64_t now_ms);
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
    void monitor();
    bool enter_single(int arm);
    ExitResult perform_exit(int arm, bool cancel_on_repress);
    // Bring every entered/dragging arm to idle; returns arms still not idle.
    int try_exit_arms(bool cancel_on_repress);
    void end_session(const char* reason, bool as_error);
    void sleep_with_drain(uint32_t ms);
    bool wait_passive(int arm,
                      const std::function<bool(const tianji_passive::ArmSample&)>& pred,
                      uint32_t timeout_ms);
    bool sample_fresh(int arm, uint64_t now_ms) const;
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
    bool entered_[2];         // a mode command was sent (rollback needs idle)
    bool pending_exit_[2];
    bool last_button_[2];     // last passive-observed button per arm

    // Latest passive sample per arm (state truth).
    tianji_passive::ArmSample ps_[2];
    uint64_t ps_ms_[2];
    bool ps_valid_[2];
    int32_t last_ps_serial_[2];
    uint32_t stale_ticks_[2];
};

}
