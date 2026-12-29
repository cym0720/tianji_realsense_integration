#pragma once

#include <cstdint>
#include <string>

namespace control {
enum class State { Idle, Drag, DragHandoff, Motion, FaultLatched };
enum class BeginResult { Accepted, Busy, FaultLatched, Duplicate, InvalidRequest, UnsafeSnapshot };
enum class ButtonDecision { AllowDragProcessing, Busy, FaultLatched };
enum class FrameDecision { Accepted, NotInSession, OutOfOrder, FaultLatched };
enum class MotionResult { Confirmed, Unknown };

struct ArmSnapshot {
    bool feedback_fresh, error_free, button_released, state_available, stationary;
    int mode, sdk_serial, passive_serial;
    ArmSnapshot();
};
struct Snapshot {
    ArmSnapshot arms[2];
    bool pending_marker;
    Snapshot();
    bool safe_for_motion() const;
};

// All methods run on the SDK owner thread. A connection generation may start
// at most one session; stale connections and reused sequence numbers cannot
// gain authority. Generation 0 is reserved and must never be issued by server.
class ControlArbiter {
public:
    ControlArbiter();
    BeginResult begin_motion(const std::string& request_id, std::uint64_t generation,
                             const Snapshot& snapshot);
    // The first edge reserves both arms; later edges in the same drag session do not reacquire.
    ButtonDecision on_button_event();
    void cancel_drag_before_write(std::uint64_t now_ms);
    bool start_drag_handoff();
    bool finish_drag(const Snapshot& confirmation, std::uint64_t now_ms);
    bool predates_last_handoff(std::uint64_t received_ms) const {
        return released_ms_ && received_ms <= released_ms_;
    }
    FrameDecision accept_frame(const std::string& request_id, std::uint64_t generation,
                               std::uint64_t sequence);
    bool is_next(const std::string& request_id, std::uint64_t generation, std::uint64_t sequence) const;
    bool finish_motion(const std::string& request_id, std::uint64_t generation,
                       std::uint64_t sequence, MotionResult result,
                       const Snapshot& confirmation, std::uint64_t now_ms);
    void on_disconnect(std::uint64_t generation);
    void latch_fault();
    bool recover_stopped(const Snapshot& confirmation, std::uint64_t now_ms);
    std::uint64_t motion_write_epoch() const { return state_ == State::Motion ? write_epoch_ : 0; }
    std::uint64_t drag_write_epoch() const { return state_ == State::Drag ? write_epoch_ : 0; }
    State state() const { return state_; }
    std::uint64_t active_generation() const { return active_generation_; }
    std::uint64_t accepted_frames() const { return accepted_frames_; }
    std::uint64_t rejected_button_events() const { return rejected_button_events_; }
private:
    State state_;
    std::string active_request_id_;
    std::uint64_t active_generation_, last_generation_, next_sequence_;
    std::uint64_t released_ms_, write_epoch_;
    std::uint64_t accepted_frames_, rejected_button_events_;
};
} // namespace control
