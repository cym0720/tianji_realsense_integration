#include "control_arbiter.hpp"
#include <limits>
namespace control {
ArmSnapshot::ArmSnapshot() : feedback_fresh(false), error_free(false), button_released(false), state_available(false), stationary(false), mode(-1), sdk_serial(-1), passive_serial(-1) {}
Snapshot::Snapshot() : arms(), pending_marker(false) {}
bool Snapshot::safe_for_motion() const {
    if (pending_marker) return false;
    for (int i = 0; i < 2; ++i) {
        const ArmSnapshot& a = arms[i];
        if (!a.feedback_fresh || !a.error_free || !a.button_released || !a.state_available || !a.stationary) return false;
    }
    return true;
}
ControlArbiter::ControlArbiter() : state_(State::Idle), active_generation_(0), last_generation_(0), next_sequence_(1), released_ms_(0), write_epoch_(0), accepted_frames_(0), rejected_button_events_(0) {}
BeginResult ControlArbiter::begin_motion(const std::string& id, std::uint64_t generation, const Snapshot& snapshot) {
    if (id.empty() || id.size() > 32 || !generation) return BeginResult::InvalidRequest;
    if (state_ == State::FaultLatched) return BeginResult::FaultLatched;
    if (generation <= last_generation_) return BeginResult::Duplicate;
    if (state_ != State::Idle) return BeginResult::Busy;
    if (!snapshot.safe_for_motion()) return BeginResult::UnsafeSnapshot;
    if (write_epoch_ == std::numeric_limits<std::uint64_t>::max()) return BeginResult::InvalidRequest;
    ++write_epoch_;
    state_ = State::Motion; active_request_id_ = id; active_generation_ = generation;
    last_generation_ = generation; next_sequence_ = 1; accepted_frames_ = 0;
    return BeginResult::Accepted;
}
ButtonDecision ControlArbiter::on_button_event() {
    if (state_ == State::FaultLatched) return ButtonDecision::FaultLatched;
    if (state_ == State::Motion || state_ == State::DragHandoff) {
        if (rejected_button_events_ != std::numeric_limits<std::uint64_t>::max()) ++rejected_button_events_;
        return ButtonDecision::Busy;
    }
    if (state_ == State::Idle) {
        if (write_epoch_ == std::numeric_limits<std::uint64_t>::max()) return ButtonDecision::FaultLatched;
        ++write_epoch_;
        state_ = State::Drag;
    }
    return ButtonDecision::AllowDragProcessing;
}
void ControlArbiter::cancel_drag_before_write(std::uint64_t now_ms) {
    if (state_ == State::Drag) { state_ = State::Idle; released_ms_ = now_ms; }
}
bool ControlArbiter::start_drag_handoff() {
    if (state_ != State::Drag) return false;
    state_ = State::DragHandoff;
    return true;
}
bool ControlArbiter::finish_drag(const Snapshot& confirmation, std::uint64_t now_ms) {
    if (state_ != State::DragHandoff || !confirmation.safe_for_motion()) return false;
    state_ = State::Idle; released_ms_ = now_ms;
    return true;
}
FrameDecision ControlArbiter::accept_frame(const std::string& id, std::uint64_t generation, std::uint64_t sequence) {
    if (state_ == State::FaultLatched) return FrameDecision::FaultLatched;
    if (state_ != State::Motion || id != active_request_id_ || generation != active_generation_) return FrameDecision::NotInSession;
    if (sequence != next_sequence_) return FrameDecision::OutOfOrder;
    if (next_sequence_ == std::numeric_limits<std::uint64_t>::max()) { latch_fault(); return FrameDecision::FaultLatched; }
    ++next_sequence_; ++accepted_frames_; return FrameDecision::Accepted;
}
bool ControlArbiter::is_next(const std::string& id, std::uint64_t generation, std::uint64_t sequence) const {
    return state_ == State::Motion && id == active_request_id_ && generation == active_generation_ && sequence == next_sequence_;
}
bool ControlArbiter::finish_motion(const std::string& id, std::uint64_t generation, std::uint64_t sequence, MotionResult result, const Snapshot& confirmation, std::uint64_t now_ms) {
    if (!is_next(id, generation, sequence)) return false;
    if (result != MotionResult::Confirmed || !confirmation.safe_for_motion()) { latch_fault(); return false; }
    if (!accepted_frames_) return false;
    active_request_id_.clear(); active_generation_ = 0; state_ = State::Idle; released_ms_ = now_ms; return true;
}
void ControlArbiter::on_disconnect(std::uint64_t generation) {
    if (state_ == State::Motion && generation == active_generation_) latch_fault();
}
void ControlArbiter::latch_fault() { state_ = State::FaultLatched; active_request_id_.clear(); active_generation_ = 0; }
bool ControlArbiter::recover_stopped(const Snapshot& confirmation, std::uint64_t now_ms) {
    if (state_ != State::Motion || !confirmation.safe_for_motion() ||
        confirmation.arms[0].mode != 0 || confirmation.arms[1].mode != 0) return false;
    active_request_id_.clear(); active_generation_ = 0; state_ = State::Idle; released_ms_ = now_ms; return true;
}
} // namespace control
