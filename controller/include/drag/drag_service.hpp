#pragma once
#include "schedule_trace.hpp"
#include "state.hpp"
#include "control_arbiter.hpp"
#include "drag_fault_recovery.hpp"
#include <cstdint>
#include <functional>
#include <iosfwd>

// Button-triggered drag service core (per-arm state machine).
//
// Idle: passive observation only. A tracked press starts a drag session:
// The caller may share an already-open SDK connection: the held arm(s) switch into joint
// drag, releasing exits drag and disables that arm (state 0), and the
// session disconnects when no arm is dragged anymore. After a clean
// session the next press starts over from scratch (state 0 ->
// position enable -> mode -> drag), so each arm can be cycled
// enter/exit/enter repeatedly.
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
//
// Structural rules of the machine:
//  1. ArmState and Phase describe the session. Pending describes the
//     next action, its serial baseline and monotonic deadline. Pending
//     is discarded at the end of an operation or when the session ends.
//  2. Exit is a step machine: done steps are skipped (drag already off
//     -> straight to idle), transient rejections (velocity) defer
//     instead of killing the session, and a re-press during the exit
//     precheck cancels the exit.
//  3. Teardown has exactly four total exits: gather-cancel / reject
//     before control / clean release / latch. A failed entry command
//     always latches: unchanged feedback cannot exclude a delayed command.
//     Exit commands may proceed only if advancing feedback confirms the
//     requested state; otherwise they latch without automatic retry.
//     While latched nothing is sent and presses are ignored; manual
//     handling is button_drag_service --force-exit.
//
// The core is pure decision logic: hardware access goes through
// DragArmOps so host unit tests run without the SDK. Passive events
// arrive via on_passive()/on_passive_sample(); tick() drives time.
namespace drag_svc {

struct DragArmOps {
    virtual ~DragArmOps() {}
    // Production implementations persist an in-progress marker before link.
    virtual bool begin_session() = 0;
    virtual bool complete_session() = 0;
    virtual bool link() = 0;                   // connect SDK (opens TX path)
    virtual bool release() = 0;                // disconnect
    virtual bool send_position(int arm) = 0;   // request state 1
    virtual bool send_mode(int arm) = 0;       // request state 3 + joint impedance
    virtual bool send_drag_on(int arm) = 0;    // request joint drag
    virtual bool send_drag_off(int arm) = 0;   // request drag off
    virtual bool send_idle(int arm) = 0;       // request state 0 (servo disabled)
    virtual bool recovery_allowed() const { return false; }
    // Requires a controller-side execution fence, not merely a clear SDK buffer.
    virtual bool recovery_queue_drained() { return false; }
    virtual bool submit_fault_reset(int) { return false; }
};

struct Options {
    bool button_drag_enabled = true;      // Startup policy; does not change feedback or motion interlocks.
    uint32_t gather_ms = 300;             // window that collects a second arm press
    uint32_t precheck_gap_ms = 300;       // gap between the two passive precheck samples
    uint32_t passive_stale_ms = 1000;     // no passive sample for this long -> fault
    uint32_t confirm_timeout_ms = 6000;   // wait for a commanded state via passive
    uint32_t settle_window_ms = 400;      // evidence window for command outcomes
};

enum Phase { OBSERVE, GATHER, ACTIVATING, ACTIVE, FAULT_LATCHED };
enum ArmState {
    ARM_IDLE,        // service holds nothing for this arm
    ARM_PRESSED,     // gather window tracks this press
    ARM_ENABLING,    // position command sent, awaiting mode==1
    ARM_MODE_SET,    // mode command sent, awaiting mode 3+impedance
    ARM_DRAG_SET,    // drag command sent, awaiting drag==1
    ARM_DRAGGING,    // confirmed in drag
    ARM_EXIT_PENDING,// release seen, exit precheck not yet passed
    ARM_DRAG_OFF,    // drag-off step done (sent or observed already off)
    ARM_IDLE_SET,    // idle command sent, awaiting mode==0
    ARM_STUCK        // latch: physical handling needed, do not touch
};
const char* phase_name(Phase p);
const char* arm_state_name(ArmState s);

class DragService {
public:
    typedef std::function<uint64_t()> ClockFn;

    DragService(control::ControlArbiter& arbiter, DragArmOps& ops, std::ostream& log, const Options& opt);

    void set_trace(control::ScheduleTrace* trace) { trace_ = trace; }
    // Injectable monotonic clock for deterministic tests.
    void set_clock(ClockFn clock);

    // Passive tracker events (press/release edges etc).
    void on_passive(int arm, tianji_passive::Event event, uint64_t now_ms);
    // Every decoded status frame: the state truth while a session runs.
    void on_passive_sample(int arm, const tianji_passive::ArmSample& s,
                           uint64_t now_ms);
    // One owner iteration after the shared feedback poll. No feedback
    // sleeps or nested dispatch; an SDK call may still block.
    void tick(uint64_t now_ms);
    // Terminal for this runtime. Cached samples no longer authorize writes
    // or complete a handoff, even if their individual ages are small.
    void passive_source_failed() { passive_available_ = false; }
    // Existing passive continuity boundary, not the shorter handoff age check.
    bool passive_continuity_lost(uint64_t now_ms) const;

    // SIGTERM path: latch without sending a single command (the
    // outcome of a mid-session kill is not something to guess about).
    void shutdown(uint64_t now_ms);

    // Commit-point guard; exit writes do not depend on the button being held.
    bool permits_write(int arm, bool entry, uint64_t now_ms) const;
    Phase phase() const { return phase_; }
    bool linked() const { return linked_; }
    bool dragging(int arm) const {
        return arm >= 0 && arm < 2 && arms_[arm] == ARM_DRAGGING;
    }
    // Full per-arm state; for tests and diagnostics.
    ArmState arm_state(int arm) const;
    void set_startup_block(const char* reason) { startup_block_ = reason; }
    const char* startup_block() const { return startup_block_; }
    void set_gripper_home_active(bool active) { gripper_home_active_ = active; }
    const char* admission_block() const { return startup_block_ ? startup_block_ :
        (gripper_home_active_ ? "gripper_home_in_progress" : nullptr); }
    bool passive_snapshot(int arm, uint64_t now_ms, tianji_passive::ArmSample& sample, uint64_t max_age_ms = 1000) const;

private:
    enum class ActivationStep { None, Precheck, AfterLink, EnterArms };
    enum class Step { None, JoinCheck, Position, Mode, DragOn,
                      ExitCheck, DragOffEvidence, DragOff, BeforeIdle,
                      Stationary, IdleEvidence, Idle, Repress, Recover };
    struct Pending {
        Step step = Step::None;
        int32_t baseline = 0;
        uint64_t deadline = 0;
        bool entry_rollback = false;
    };

    void transition_phase(Phase to, const char* reason);
    void transition_arm(int arm, ArmState to, const char* reason);
    bool owns_drag() const;
    bool release_link();
    void finish_handoff(uint64_t now_ms);
    void activate();
    void advance_activation();
    void finish_activation();
    void monitor();
    void enter_single(int arm);
    void begin_entry(int arm);
    void advance_arm(int arm);
    void set_step(int arm, Step step, uint64_t timeout_ms = 0);
    bool confirmed(int arm, bool matches) const;
    void entry_write(int arm, Step command);
    void start_exit(int arm, bool entry_rollback);
    void before_idle(int arm);
    void finish_exit(int arm);
    void exit_failure(int arm, const char* reason);
    void finish_entry_failure(int arm, const char* reason);
    bool start_recovery(int arm);
    void advance_recovery(int arm);
    void end_session(const char* reason, bool as_error);
    bool sample_fresh(int arm, uint64_t now_ms) const;
    void init_tracking(int arm);
    void log_event(int arm, const char* text) const;
    void log_deferred(int arm, const char* text);
    void log_line(const char* text) const;

    control::ControlArbiter& arbiter_;
    DragArmOps& ops_;
    std::ostream& log_;
    Options opt_;

    ClockFn clock_;
    control::ScheduleTrace* trace_ = nullptr;
    uint64_t now_;

    Phase phase_;
    bool linked_;
    const char* startup_block_ = nullptr;
    bool gripper_home_active_ = false;
    ArmState arms_[2];
    uint64_t gather_deadline_;
    ActivationStep activation_step_ = ActivationStep::None;
    uint64_t precheck_deadline_ = 0;
    int32_t precheck_serial_[2] = {};
    bool activation_want_[2] = {};
    int activation_arm_ = 0;
    Pending pending_[2];
    DragFaultRecovery recovery_;
    int32_t recovery_serial_[2] = {};
    bool passive_available_ = true;
    bool last_button_[2];     // sample edge cache (observation, not state)
    uint64_t next_deferred_log_ms_[2];

    tianji_passive::ArmSample ps_[2];
    uint64_t ps_ms_[2];
    bool ps_valid_[2];
    bool ps_advancing_[2];
};

}
