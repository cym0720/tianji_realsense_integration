#include "control_coordinator.hpp"
#include "schedule_trace.hpp"
#include <ostream>
#include <cstring>
namespace control {
using control_protocol::Command;
using control_protocol::CommandKind;
using control_protocol::Result;
using control_protocol::ResultStatus;
namespace {
bool serial_advances(int previous, int current) {
    if (previous < 0 || previous >= 1000000 || current < 0 || current >= 1000000) return false;
    const int delta = (current - previous + 1000000) % 1000000;
    return delta > 0 && delta < 500000;
}
}
ControlCoordinator::ControlCoordinator(ControlArbiter& arbiter,MotionOps& ops,const Reply& reply,std::uint64_t timeout_ms,std::ostream* log,
                                       const DropConnection& drop)
    : ops_(ops),reply_(reply),log_(log),drop_(drop),arbiter_(arbiter),stage_(IDLE),generation_(0),deadline_(0),timeout_(timeout_ms),end_sequence_(0),pending_target_(),pending_sequence_(0),pending_deadline_(0),recovery_since_(0),recovery_next_check_(0),recovery_samples_(0),recovery_sdk_serial_(),recovery_passive_serial_(),pending_gripper_arm_(-1) {}
bool ControlCoordinator::deliver(const Result& result,std::uint64_t generation) {
    if (trace_ && result.trace_id) {
        const auto now = trace_us();
        const char* decision = "reply_outcome_unknown";
        switch (result.status) {
        case ResultStatus::ACCEPTED: decision = "reply_accepted"; break;
        case ResultStatus::COMPLETED: decision = "reply_completed"; break;
        case ResultStatus::REJECTED: decision = "reply_rejected"; break;
        case ResultStatus::OUTCOME_UNKNOWN: break;
        }
        trace_->record(decision, now, 0, generation, result.trace_id, result.sequence);
        if (result.reason == "sdk_queue_timeout")
            trace_->record("sdk_queue_expired", now, 0, generation, result.trace_id, result.sequence);
    }
    if (reply_(result,generation)) return true;
    if (trace_ && result.trace_id) trace_->record("reply_failed", trace_us(), 0, generation, result.trace_id, result.sequence);
    if (log_) *log_ << "ERROR control_reply_failed generation=" << generation << " sequence=" << result.sequence << "\n";
    if (drop_) drop_(generation);
    return false;
}
void ControlCoordinator::respond(std::uint64_t seq,ResultStatus status,const char* reason) {
    Result result; result.trace_id=trace_id_; result.session_id=id_; result.sequence=seq; result.status=status; result.reason=reason;
    if (!deliver(result,generation_) && stage_!=IDLE && stage_!=FAULT && stage_!=RECOVERING && stage_!=WAIT_BUTTON_RELEASE) fail("reply_failed");
}
// Retain exclusive ownership and the durable marker until both independent
// feedback streams confirm the stop. Neither EOF nor a retry renews the lease.
void ControlCoordinator::start_recovery(Recovery cause) {
    recovery_=cause;
    stage_=RECOVERING;
    recovery_since_=recovery_next_check_=0;
    recovery_samples_=0;
    cancel_trace_=trace_id_;
    if (log_) *log_ << "motion_recovery reason="
        << (cause==Recovery::RejectedTarget ? "target_limits_or_velocity" :
            cause==Recovery::EmptyCancel ? "pre_target_cancel" : "pre_target_disconnect")
        << " stage=stop_requested session=" << id_ << " generation=" << generation_ << "\n";
    if (ops_.motion_may_have_started()) ops_.request_stop();
}
void ControlCoordinator::fail(const char* reason) {
    if (stage_==FAULT) return;
    // An accepted command may still be in flight. Keep durable marker, issue
    // one best-effort stop, and require explicit recovery after inspection.
    if (log_) *log_ << "ERROR motion_fault reason=" << reason << " session=" << id_ << " generation=" << generation_ << "\n";
    const bool stopping=stage_==RECOVERING;
    arbiter_.latch_fault(); stage_=FAULT;
    if ((!stopping || recovery_==Recovery::RejectedTarget) && ops_.motion_may_have_started()) ops_.request_stop();
    if (stopping && recovery_==Recovery::EmptyCancel) {
        trace_id_=cancel_trace_;
        respond(1,ResultStatus::OUTCOME_UNKNOWN,reason);
    }
}
void ControlCoordinator::request(const Command& c,std::uint64_t g,std::uint64_t now) {
    request(c,g,now,now);
}
void ControlCoordinator::request(const Command& c,std::uint64_t g,std::uint64_t now,std::uint64_t received) {
    request(c,g,now,received,received);
}
void ControlCoordinator::request(const Command& c,std::uint64_t g,std::uint64_t now,std::uint64_t received,
                                 std::uint64_t started) {
    if (c.kind==CommandKind::BEGIN) {
        if (stage_!=IDLE) { Result r; r.trace_id=c.trace_id; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED; r.reason=stage_==FAULT ? "fault_latched" : stage_==RECOVERING ? "motion_recovering" : "motion_busy"; deliver(r,g); return; }
        if (const char* block=ops_.admission_block()) {
            Result r; r.trace_id=c.trace_id; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED; r.reason=block; deliver(r,g); return;
        }
        // A conflict must be answered by the owner without touching the SDK
        // or the marker, including while drag waits for feedback across ticks.
        if (arbiter_.state()!=State::Idle || started>received || arbiter_.predates_last_handoff(started)) {
            Result r; r.trace_id=c.trace_id; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED;
            r.reason=arbiter_.state()==State::FaultLatched ? "fault_latched" : "drag_or_motion_busy";
            deliver(r,g); return;
        }
        const BeginResult b=arbiter_.begin_motion(c.session_id,g,ops_.snapshot(now));
        if (b!=BeginResult::Accepted) { Result r; r.trace_id=c.trace_id; r.session_id=c.session_id; r.sequence=0; r.status=ResultStatus::REJECTED;
            r.reason=b==BeginResult::UnsafeSnapshot ? "unsafe_feedback" : b==BeginResult::FaultLatched ? "fault_latched" : b==BeginResult::Duplicate ? "connection_reused" : "drag_or_motion_busy";
            if (log_) *log_ << "motion_rejected reason=" << r.reason << "\n";
            deliver(r,g);
            return;
        }
        trace_id_=c.trace_id;
        id_=c.session_id; generation_=g; stage_=PREPARING;
        if (log_) *log_ << "motion_begin session=" << id_ << " generation=" << generation_ << "\n";
        ops_.set_write_deadline(now+timeout_);
        if (!ops_.begin_marker()) { fail("marker_failed"); respond(0,ResultStatus::REJECTED,"marker_failed"); return; }
        if (!ops_.prepare_position()) { fail("prepare"); respond(0,ResultStatus::OUTCOME_UNKNOWN,"prepare"); return; }
        deadline_=now+timeout_;
        return;
    }
    if (g!=generation_ || c.session_id!=id_ || stage_!=STREAMING) {
        Result r; r.trace_id=c.trace_id; r.session_id=c.session_id; r.sequence=c.sequence; r.status=ResultStatus::REJECTED; deliver(r,g); return;
    }
    trace_id_=c.trace_id;
    if (now>=deadline_ || !ops_.healthy(now)) {
        fail("feedback_or_timeout"); respond(c.sequence,ResultStatus::OUTCOME_UNKNOWN,"feedback_or_timeout"); return;
    }
    if (c.kind==CommandKind::TARGET) {
        if (now < received || now - received >= 100) {
            fail("sdk_queue_timeout"); respond(c.sequence,ResultStatus::REJECTED,"sdk_queue_timeout"); return;
        }
        if (!ops_.validate_target(c.positions_rad,now)) {
            // This target was rejected before SDK submission. Previous targets
            // may still be moving, so stop and verify them before handoff.
            deadline_=now+timeout_;
            start_recovery(Recovery::RejectedTarget);
            respond(c.sequence,ResultStatus::REJECTED,"target_limits_or_velocity"); return;
        }
        if (arbiter_.accept_frame(id_,g,c.sequence)!=FrameDecision::Accepted) { fail("target_sequence"); respond(c.sequence,ResultStatus::REJECTED,"target_sequence"); return; }
        std::memcpy(pending_target_,c.positions_rad,sizeof(pending_target_));
        pending_sequence_=c.sequence; pending_deadline_=received+100; stage_=TARGET_PENDING;
        try_send_target(now); return;
    }
    if (c.kind==CommandKind::GRIPPER) {
        if (!arbiter_.is_next(id_,g,c.sequence)) { fail("gripper_sequence"); respond(c.sequence,ResultStatus::REJECTED,"gripper_sequence"); return; }
        if (!arbiter_.accepted_frames()) { respond(c.sequence,ResultStatus::REJECTED,"joint_target_required"); return; }
        ops_.set_write_deadline(now+timeout_);
        if (!ops_.queue_gripper(c.gripper_arm,c.gripper_position,now)) {
            // The write was not queued; sequence remains available to retry a
            // different side without disrupting the arm session.
            respond(c.sequence,ResultStatus::REJECTED,"gripper_not_ready"); return;
        }
        if (arbiter_.accept_frame(id_,g,c.sequence)!=FrameDecision::Accepted) { fail("gripper_sequence"); respond(c.sequence,ResultStatus::OUTCOME_UNKNOWN,"gripper_sequence"); return; }
        pending_gripper_arm_=c.gripper_arm; pending_sequence_=c.sequence;
        stage_=GRIPPER_PENDING; deadline_=now+timeout_; return;
    }
    if (c.kind==CommandKind::CANCEL) {
        if (arbiter_.accepted_frames() || !arbiter_.is_next(id_,g,c.sequence)) {
            fail("invalid_cancel"); respond(c.sequence,ResultStatus::REJECTED,"invalid_cancel"); return;
        }
        start_recovery(Recovery::EmptyCancel);
        return; // Only acknowledge after verified release, never on stop submission.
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
    if (now>=pending_deadline_) {
        fail("sdk_queue_timeout"); respond(pending_sequence_,ResultStatus::REJECTED,"sdk_queue_timeout"); return;
    }
    if (!ops_.validate_target(pending_target_,now)) {
        fail("target_revalidation"); respond(pending_sequence_,ResultStatus::REJECTED,"target_revalidation"); return;
    }
    ops_.set_write_deadline(pending_deadline_);
    Submit result;
    {
        TraceStep phase(trace_, "target_send_attempt", generation_, trace_id_, pending_sequence_);
        result=ops_.send_target(pending_target_,now);
    }
    if(result==Submit::Busy) return;
    if(result!=Submit::Accepted) {
        fail("sdk_target_failed");
        respond(pending_sequence_,result==Submit::OutcomeUnknown ? ResultStatus::OUTCOME_UNKNOWN : ResultStatus::REJECTED,"sdk_target_failed");
        return;
    }
    stage_=STREAMING; deadline_=now+timeout_; respond(pending_sequence_,ResultStatus::ACCEPTED);
}
void ControlCoordinator::tick(std::uint64_t now) {
    if (stage_==IDLE || stage_==FAULT) return;
    if (stage_==WAIT_BUTTON_RELEASE) {
        // The exchange is already terminal. Loss of evidence must never grant
        // the next owner, but a held button does not restart the old timeout.
        if (ops_.handoff_passive_lost(now)) {
            // The old motion is already terminal: no new SDK write and no
            // replay of its reply. Require intervention, not automatic grant.
            arbiter_.latch_fault(); stage_=FAULT;
            if (log_) *log_ << "ERROR motion_handoff_fault reason=passive_continuity_lost\n";
            return;
        }
        if (!ops_.healthy(now) || !ops_.at_target(now)) return;
        const Snapshot confirmation=ops_.snapshot(now);
        if (!confirmation.safe_for_motion()) return;
        if (!arbiter_.finish_motion(id_,generation_,end_sequence_,MotionResult::Confirmed,confirmation,now)) {
            fail("handoff_release_failed"); return;
        }
        stage_=IDLE;
        return;
    }
    if (stage_==RECOVERING) {
        if (now>=deadline_) { fail("recovery_timeout"); return; }
        if (now<recovery_next_check_) return;
        // A scheduling gap cannot count as observed stationary time.
        if (recovery_!=Recovery::RejectedTarget && recovery_samples_ && now-recovery_next_check_>100) recovery_samples_=0;
        recovery_next_check_=now+100;
        const Snapshot check=ops_.snapshot(now);
        if (recovery_!=Recovery::RejectedTarget &&
            (arbiter_.state()!=State::Motion || arbiter_.active_generation()!=generation_ ||
             ops_.admission_block() || ops_.handoff_passive_lost(now) ||
             !check.arms[0].feedback_fresh || !check.arms[1].feedback_fresh ||
             !check.arms[0].error_free || !check.arms[1].error_free)) {
            fail("pre_target_feedback_fault"); return;
        }
        if (!check.safe_for_motion() || check.arms[0].mode!=0 || check.arms[1].mode!=0) {
            recovery_since_=0; recovery_samples_=0;
            recovery_sdk_serial_[0]=recovery_sdk_serial_[1]=-1;
            recovery_passive_serial_[0]=recovery_passive_serial_[1]=-1;
            return;
        }
        bool advanced=true;
        for(int a=0;a<2;++a) {
            const ArmSnapshot& arm=check.arms[a];
            if (arm.sdk_serial<0 || arm.sdk_serial>=1000000 || arm.passive_serial<0 || arm.passive_serial>=1000000) advanced=false;
            if (recovery_samples_ && (!serial_advances(recovery_sdk_serial_[a],arm.sdk_serial) ||
                                      !serial_advances(recovery_passive_serial_[a],arm.passive_serial))) advanced=false;
        }
        if (!advanced) { recovery_since_=0; recovery_samples_=0; return; }
        for(int a=0;a<2;++a) {
            recovery_sdk_serial_[a]=check.arms[a].sdk_serial;
            recovery_passive_serial_[a]=check.arms[a].passive_serial;
        }
        if (!recovery_samples_) recovery_since_=now;
        ++recovery_samples_;
        if (recovery_samples_<5 || now-recovery_since_<500 || !ops_.stopped_queue_drained()) return;
        if (!ops_.complete_marker() || !arbiter_.recover_stopped(check,now)) { fail("recovery_release_failed"); return; }
        stage_=IDLE;
        if (log_) *log_ << "motion_recovery stage=complete reason="
            << (recovery_==Recovery::RejectedTarget ? "target_rejected" :
                recovery_==Recovery::EmptyCancel ? "pre_target_cancel" : "pre_target_disconnect")
            << " session=" << id_ << " generation=" << generation_ << "\n";
        if (recovery_==Recovery::EmptyCancel) {
            trace_id_=cancel_trace_;
            respond(1,ResultStatus::COMPLETED,"cancelled_before_target");
        }
        return;
    }
    if (!ops_.healthy(now) || now>=deadline_) {
        if (stage_==STREAMING) {
            // No request is awaiting a response: close rather than emit an
            // unsolicited RESULT that can be mistaken for the next exchange.
            fail("feedback_or_timeout");
            if (drop_) drop_(generation_);
            return;
        }
        const std::uint64_t seq = stage_==PREPARING ? 0 : ((stage_==TARGET_PENDING || stage_==GRIPPER_PENDING) ? pending_sequence_ : end_sequence_);
        fail("feedback_or_timeout"); respond(seq,ResultStatus::OUTCOME_UNKNOWN,"feedback_or_timeout"); return;
    }
    if (stage_==TARGET_PENDING) { try_send_target(now); return; }
    if (stage_==GRIPPER_PENDING) {
        const GripperResult result=ops_.poll_gripper(pending_gripper_arm_);
        if (result==GripperResult::Pending) return;
        if (result==GripperResult::NotSent) { fail("gripper_not_submitted"); respond(pending_sequence_,ResultStatus::REJECTED,"gripper_not_submitted"); return; }
        if (result==GripperResult::Unknown) { fail("gripper_outcome_unknown"); respond(pending_sequence_,ResultStatus::OUTCOME_UNKNOWN,"gripper_outcome_unknown"); return; }
        stage_=STREAMING; deadline_=now+timeout_; respond(pending_sequence_,ResultStatus::ACCEPTED); return;
    }
    if (stage_==PREPARING && ops_.position_ready(now)) { stage_=STREAMING; deadline_=now+timeout_; respond(0,ResultStatus::ACCEPTED); }
    else if (stage_==FINISHING && ops_.at_target(now)) {
        Snapshot confirmation=ops_.snapshot(now);
        const bool button_held=!confirmation.arms[0].button_released || !confirmation.arms[1].button_released;
        Snapshot without_button=confirmation;
        without_button.arms[0].button_released=without_button.arms[1].button_released=true;
        if (!without_button.safe_for_motion()) { fail("end_confirmation"); respond(end_sequence_,ResultStatus::OUTCOME_UNKNOWN,"end_confirmation"); return; }
        // Never grant a new owner if durable completion cannot be recorded.
        if (!ops_.complete_marker()) { fail("marker_completion"); respond(end_sequence_,ResultStatus::OUTCOME_UNKNOWN,"marker_completion"); return; }
        if (!button_held && !arbiter_.finish_motion(id_,generation_,end_sequence_,MotionResult::Confirmed,confirmation,now)) {
            fail("handoff_release_failed"); respond(end_sequence_,ResultStatus::OUTCOME_UNKNOWN,"handoff_release_failed"); return;
        }
        stage_=button_held ? WAIT_BUTTON_RELEASE : IDLE;
        if (log_) *log_ << "motion_completed session=" << id_ << " targets=" << arbiter_.accepted_frames() << " awaiting_button_release=" << button_held << "\n";
        respond(end_sequence_,ResultStatus::COMPLETED);
    }
}
void ControlCoordinator::disconnect(std::uint64_t generation, bool protocol_error) {
    if (generation!=generation_ || stage_==IDLE || stage_==FAULT || stage_==WAIT_BUTTON_RELEASE) return;
    if (stage_==RECOVERING) {
        if (protocol_error && recovery_!=Recovery::RejectedTarget) { fail("invalid_while_stopping"); return; }
        if (recovery_==Recovery::EmptyCancel) recovery_=Recovery::EmptyDisconnect;
        return;
    }
    // STREAMING is reached only after position_ready(). A pending SDK write,
    // even a busy one, or a malformed command must never use this shortcut.
    if (!protocol_error && stage_==STREAMING && !arbiter_.accepted_frames()) {
        start_recovery(Recovery::EmptyDisconnect);
        return;
    }
    fail("connection_lost");
}
void ControlCoordinator::shutdown() { if (stage_!=IDLE && stage_!=FAULT && stage_!=WAIT_BUTTON_RELEASE) fail("shutdown"); }
} // namespace control
