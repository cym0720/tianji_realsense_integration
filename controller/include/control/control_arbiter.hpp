#pragma once

#include <cstdint>
#include <string>

namespace control {
enum class State { Idle, Motion, FaultLatched };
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
                             const Snapshot& snapshot, bool drag_observing,
                             bool drag_arms_idle);
    ButtonDecision on_button_event();
    FrameDecision accept_frame(const std::string& request_id, std::uint64_t generation,
                               std::uint64_t sequence);
    bool is_next(const std::string& request_id, std::uint64_t generation, std::uint64_t sequence) const;
    bool finish_motion(const std::string& request_id, std::uint64_t generation,
                       std::uint64_t sequence, MotionResult result,
                       const Snapshot& confirmation);
    void on_disconnect(std::uint64_t generation);
    void latch_fault();
    bool recover_stopped(const Snapshot& confirmation);
    State state() const { return state_; }
    std::uint64_t active_generation() const { return active_generation_; }
    std::uint64_t accepted_frames() const { return accepted_frames_; }
    std::uint64_t rejected_button_events() const { return rejected_button_events_; }
private:
    State state_;
    std::string active_request_id_;
    std::uint64_t active_generation_, last_generation_, next_sequence_;
    std::uint64_t accepted_frames_, rejected_button_events_;
};
} // namespace control
