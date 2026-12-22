#include "control_coordinator.hpp"
#include <ostream>
#include <cstring>
namespace control {
using control_protocol::Command;
using control_protocol::CommandKind;
using control_protocol::Result;
using control_protocol::ResultStatus;
ControlCoordinator::ControlCoordinator(MotionOps& ops,const Reply& reply,std::uint64_t timeout_ms,std::ostream* log)
    : ops_(ops),reply_(reply),log_(log),stage_(IDLE),generation_(0),deadline_(0),timeout_(timeout_ms),end_sequence_(0),pending_target_(),pending_sequence_(0),pending_deadline_(0) {}
void ControlCoordinator::respond(std::uint64_t seq,ResultStatus status,const char* reason) {
    Result result; result.session_id=id_; result.sequence=seq; result.status=status; result.reason=reason;
    if (!reply_(result,generation_) && stage_!=IDLE && stage_!=FAULT) fail("reply_failed");
}
void ControlCoordinator::fail(const char* reason) {
    if (stage_==FAULT) return;
    // An accepted command may still be in flight. Keep durable marker, issue
    // one best-effort stop, and require explicit recovery after inspection.
    if (log_) *log_ << "ERROR motion_fault reason=" << reason << " session=" << id_ << " generation=" << generation_ << "\n";
    arbiter_.latch_fault(); stage_=FAULT;
    if (ops_.motion_may_have_started()) ops_.request_stop();
}
void ControlCoordinator::request(const Command& c,std::uint64_t g,std::uint64_t now) {
    if (c.kind==CommandKind::BEGIN) {
        if (stage_!=IDLE) { Result r; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED; r.reason="motion_busy"; reply_(r,g); return; }
        const BeginResult b=arbiter_.begin_motion(c.session_id,g,ops_.snapshot(now),ops_.drag_observing(),ops_.drag_idle());
        if (b!=BeginResult::Accepted) { Result r; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED;
            r.reason=b==BeginResult::UnsafeSnapshot ? "unsafe_feedback" : b==BeginResult::FaultLatched ? "fault_latched" : b==BeginResult::Duplicate ? "connection_reused" : "drag_or_motion_busy";
            if (log_) *log_ << "motion_rejected reason=" << r.reason << "\n";
            reply_(r,g);
            return;
        }
        id_=c.session_id; generation_=g; stage_=PREPARING;
        if (log_) *log_ << "motion_begin session=" << id_ << " generation=" << generation_ << "\n";
        if (!ops_.begin_marker()) { fail("marker_or_ownership"); respond(0,ResultStatus::REJECTED,"marker_or_ownership"); return; }
        if (!ops_.prepare_position()) { fail("prepare"); respond(0,ResultStatus::OUTCOME_UNKNOWN,"prepare"); return; }
        deadline_=now+timeout_;
        return;
    }
    if (g!=generation_ || c.session_id!=id_ || stage_!=STREAMING) {
        Result r; r.session_id=c.session_id; r.sequence=c.sequence; r.status=ResultStatus::REJECTED; reply_(r,g); return;
    }
    if (c.kind==CommandKind::TARGET) {
        if (now>=deadline_ || !ops_.healthy(now)) { fail("feedback_or_timeout"); respond(c.sequence,ResultStatus::OUTCOME_UNKNOWN,"feedback_or_timeout"); return; }
        if (!ops_.validate_target(c.positions_rad,now)) { fail("target_limits_or_velocity"); respond(c.sequence,ResultStatus::REJECTED,"target_limits_or_velocity"); return; }
        if (arbiter_.accept_frame(id_,g,c.sequence)!=FrameDecision::Accepted) { fail("target_sequence"); respond(c.sequence,ResultStatus::REJECTED,"target_sequence"); return; }
        std::memcpy(pending_target_,c.positions_rad,sizeof(pending_target_));
        pending_sequence_=c.sequence; pending_deadline_=now+100; stage_=TARGET_PENDING;
        try_send_target(now); return;
    }
    if (c.kind==CommandKind::END) {
        // Sequence is validated by arbiter before ownership release. Confirm
        // the final target using fresh physical feedback in tick().
        if (!arbiter_.is_next(id_,g,c.sequence) || !arbiter_.accepted_frames()) {
            fail("end_sequence"); respond(c.sequence,ResultStatus::REJECTED,"end_sequence"); return;
        }
        end_sequence_=c.sequence; stage_=FINISHING; deadline_=now+timeout_; return;
    }
    fail("invalid_command");
}
void ControlCoordinator::try_send_target(std::uint64_t now) {
    const Submit result=ops_.send_target(pending_target_,now);
    if(result==Submit::Busy && now<pending_deadline_) return;
    if(result!=Submit::Accepted) {
        fail(result==Submit::Busy ? "sdk_queue_timeout" : "sdk_target_failed");
        respond(pending_sequence_,result==Submit::OutcomeUnknown ? ResultStatus::OUTCOME_UNKNOWN : ResultStatus::REJECTED, result==Submit::Busy ? "sdk_queue_timeout" : "sdk_target_failed");
        return;
    }
    stage_=STREAMING; deadline_=now+timeout_; respond(pending_sequence_,ResultStatus::ACCEPTED);
}
void ControlCoordinator::tick(std::uint64_t now) {
    if (stage_==IDLE || stage_==FAULT) return;
    if (!ops_.healthy(now) || now>=deadline_) {
        const std::uint64_t seq = stage_==PREPARING ? 0 : (stage_==TARGET_PENDING ? pending_sequence_ : end_sequence_);
        fail("feedback_or_timeout"); respond(seq,ResultStatus::OUTCOME_UNKNOWN,"feedback_or_timeout"); return;
    }
    if (stage_==TARGET_PENDING) { try_send_target(now); return; }
    if (stage_==PREPARING && ops_.position_ready(now)) { stage_=STREAMING; deadline_=now+timeout_; respond(0,ResultStatus::ACCEPTED); }
    else if (stage_==FINISHING && ops_.at_target(now)) {
        Snapshot confirmation=ops_.snapshot(now);
        const bool button_held=!confirmation.arms[0].button_released || !confirmation.arms[1].button_released;
        Snapshot without_button=confirmation;
        without_button.arms[0].button_released=without_button.arms[1].button_released=true;
        // A held button was rejected while motion owned the SDK. Do not run
        // it later; wait for release before returning ownership to drag.
        if(button_held && without_button.safe_for_motion()) return;
        if (!arbiter_.finish_motion(id_,generation_,end_sequence_,MotionResult::Confirmed,confirmation)) { fail("end_confirmation"); respond(end_sequence_,ResultStatus::OUTCOME_UNKNOWN,"end_confirmation"); return; }
        // Never grant a new owner if durable completion cannot be recorded.
        if (!ops_.complete_marker()) { fail("marker_completion"); respond(end_sequence_,ResultStatus::OUTCOME_UNKNOWN,"marker_completion"); return; }
        stage_=IDLE; if (log_) *log_ << "motion_completed session=" << id_ << " targets=" << arbiter_.accepted_frames() << "\n"; respond(end_sequence_,ResultStatus::COMPLETED);
    }
}
void ControlCoordinator::disconnect(std::uint64_t generation) { if (stage_!=IDLE && stage_!=FAULT && generation==generation_) fail("connection_lost"); }
void ControlCoordinator::shutdown() { if (stage_!=IDLE && stage_!=FAULT) fail("shutdown"); }
} // namespace control
