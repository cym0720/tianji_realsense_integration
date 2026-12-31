#include "control_motion_sdk.hpp"
#include "MarvinSDK.h"
#include "ag_recovery.hpp"
#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstring>
#include <ostream>
#include <unistd.h>
namespace control {
namespace {
const std::uint64_t FEEDBACK_MAX_AGE_NS=300000000ULL;
const double STILL_RAD_S=0.5*3.14159265358979323846/180.0;
const double POSITION_TOLERANCE_RAD=0.01;
bool advances(int32_t previous,int32_t current) {
    const int delta=(current-previous+1000000)%1000000;
    return delta>0 && delta<500000;
}
}
SdkMotionOps::SdkMotionOps(drag_svc::DragService& drag, ControlArbiter& arbiter, ConnectionFence connection, drag_svc::DragService::ClockFn clock, const JointLimits& limits,const std::string& path,const std::string& drag_path,std::ostream& log,AgRecovery* left,AgRecovery* right,const std::string& boot)
    : drag_(drag),arbiter_(arbiter),connection_(connection),clock_(clock),marker_(path,boot,"move"),marker_path_(path),drag_marker_path_(drag_path),log_(log),sdk_([this](const SdkWrite& write) {
          if (!clock_ || !healthy(clock_())) return Submit::RejectedBeforeSend;
          return submit_motion(write_epoch_, connection_generation_, write_deadline_, write);
      }),executor_(sdk_,limits),capture_(),feedback_(),target_settle_since_ms_(0),last_serial_(),command_serial_(),settle_serial_(),seen_(),advancing_(),marker_owned_(false),speed_sent_(false),mode_sent_(false),position_confirmed_(false),failed_(false),target_sent_(false),queue_drained_(false),motion_started_(false),target_(),grippers_() { grippers_[0]=left; grippers_[1]=right; }
Submit SdkMotionOps::submit_motion(std::uint64_t epoch, std::uint64_t generation,
                                   std::uint64_t deadline, const SdkWrite& write) {
    if (!epoch || epoch != arbiter_.motion_write_epoch() || !generation ||
        generation != arbiter_.active_generation() || !marker_owned_ ||
        admission_block() || !connection_ || !clock_ || !deadline) return Submit::RejectedBeforeSend;
    bool invoked = false;
    const auto result = connection_(generation, [&] {
        if (clock_() >= deadline) return false;
        invoked = true;
        return write();
    });
    return invoked ? result : Submit::RejectedBeforeSend;
}
bool SdkMotionOps::refresh(std::uint64_t now) {
    DCSS data; std::memset(&data,0,sizeof(data));
    if (OnGetBuf(&data)) capture_.update_arms(data,now*1000000ULL);
    feedback_=capture_.snapshot(0,now*1000000ULL,FEEDBACK_MAX_AGE_NS,AgMonitorSnapshot(),AgMonitorSnapshot());
    for(int a=0;a<2;++a) {
        if(!feedback_.arms[a].valid) continue;
        const int32_t serial=feedback_.arms[a].frame_serial;
        if(seen_[a] && advances(last_serial_[a],serial)) advancing_[a]=true;
        last_serial_[a]=serial; seen_[a]=true;
    }
    return feedback_.arms[0].valid && feedback_.arms[1].valid && advancing_[0] && advancing_[1];
}
void SdkMotionOps::observe(std::uint64_t now) { refresh(now); }
Snapshot SdkMotionOps::snapshot(std::uint64_t now) {
    Snapshot result; const bool read=refresh(now);
    errno=0;
    const int marker_status=access(marker_path_.c_str(),F_OK);
    result.pending_marker=!marker_owned_ && (marker_status==0 || errno!=ENOENT);
    errno=0;
    const int drag_status=access(drag_marker_path_.c_str(),F_OK);
    result.pending_marker=result.pending_marker || drag_status==0 || errno!=ENOENT;
    for(int a=0;a<2;++a) {
        tianji_passive::ArmSample passive;
        const bool valid=drag_.passive_snapshot(a,now,passive,200);
        ArmSnapshot& out=result.arms[a]; const ArmTelemetry& f=feedback_.arms[a];
        out.feedback_fresh=read && valid;
        out.error_free=valid && read && passive.error==0 && f.error_code==0 &&
            passive.mode!=ARM_STATE_ERROR && f.mode!=ARM_STATE_ERROR;
        out.button_released=valid && passive.button==0;
        out.state_available=valid && read && passive.drag==0 && (passive.mode==0 || passive.mode==1) && passive.mode==f.mode;
        out.stationary=valid && std::isfinite(passive.vel_max) && passive.vel_max<=0.5;
        out.mode=read ? f.mode : -1;
        out.sdk_serial=read ? f.frame_serial : -1;
        out.passive_serial=valid ? passive.serial : -1;
        if(read) for(int j=0;j<7;++j) out.stationary=out.stationary && std::fabs(f.velocities_rad_s[j])<=STILL_RAD_S;
    }
    if(!result.safe_for_motion()) {
        for(int a=0;a<2;++a) {
            const ArmSnapshot& arm=result.arms[a];
            if(!arm.feedback_fresh || !arm.error_free || !arm.button_released || !arm.state_available || !arm.stationary)
                log_<<"motion_check arm="<<(a?"right":"left")<<" fresh="<<arm.feedback_fresh
                    <<" sdk_mode="<<feedback_.arms[a].mode<<" sdk_error="<<feedback_.arms[a].error_code
                    <<" button_released="<<arm.button_released<<" state_available="<<arm.state_available
                    <<" stationary="<<arm.stationary<<"\n";
        }
        if(result.pending_marker) log_<<"motion_check pending_marker=1\n";
    }
    return result;
}
const char* SdkMotionOps::admission_block() const {
    if (const auto* reason = drag_.admission_block()) return reason;
    return drag_.phase() == drag_svc::FAULT_LATCHED ? "fault_latched" : nullptr;
}
bool SdkMotionOps::begin_marker() {
    motion_started_=false;
    write_epoch_ = arbiter_.motion_write_epoch();
    connection_generation_ = arbiter_.active_generation();
    if(!write_epoch_ || !connection_generation_ || !executor_.valid()) return false;
    marker_owned_=marker_.begin();
    if(!marker_owned_) log_<<"ERROR control marker create failed; motion locked\n";
    return marker_owned_;
}
bool SdkMotionOps::complete_marker() {
    if(!marker_.complete()) return false;
    marker_owned_=false; return true;
}
bool SdkMotionOps::prepare_position() {
    speed_sent_=mode_sent_=position_confirmed_=failed_=target_sent_=motion_started_=false;
    return true;
}
bool SdkMotionOps::position_ready(std::uint64_t now) {
    if(!refresh(now) || failed_) return false;
    if(!speed_sent_) {
        const Submit result=executor_.configure_speed();
        if(result==Submit::OutcomeUnknown) {failed_=true;return false;}
        if(result==Submit::RejectedBeforeSend) {failed_=true;return false;}
        if(result!=Submit::Accepted) return false;
        speed_sent_=true; log_<<"motion_prepare stage=speed_submitted\n"; return false;
    }
    if(!mode_sent_) {
        const Submit result=executor_.enter_position();
        if(result==Submit::Accepted || result==Submit::OutcomeUnknown) motion_started_=true;
        if(result==Submit::OutcomeUnknown) {failed_=true;return false;}
        if(result==Submit::RejectedBeforeSend) {failed_=true;return false;}
        if(result!=Submit::Accepted) return false; // batch not sent; wait for SDK queue
        DCSS after; std::memset(&after,0,sizeof(after));
        if(!OnGetBuf(&after)) {failed_=true;return false;}
        for(int a=0;a<2;++a) {
            const int serial=after.m_Out[a].m_OutFrameSerial;
            if(serial<0 || serial>=1000000) {failed_=true;return false;}
            command_serial_[a]=serial;
        }
        mode_sent_=true; log_<<"motion_prepare stage=position_submitted\n"; return false;
    }
    double actual[2][7];
    for(int a=0;a<2;++a) {
        const ArmTelemetry& arm=feedback_.arms[a];
        tianji_passive::ArmSample passive;
        if(arm.mode!=1 || arm.error_code || !advances(command_serial_[a],arm.frame_serial) ||
           !drag_.passive_snapshot(a,now,passive,200) || passive.mode!=1 || passive.error || passive.drag) return false;
        for(int j=0;j<7;++j) actual[a][j]=arm.positions_rad[j];
    }
    if(!executor_.initialise(actual,now)) {failed_=true;return false;}
    position_confirmed_=true; log_<<"motion_prepare stage=position_confirmed\n"; return true;
}
bool SdkMotionOps::handoff_passive_lost(std::uint64_t now) const {
    return drag_.passive_continuity_lost(now);
}
bool SdkMotionOps::healthy(std::uint64_t now) {
    if(failed_) { log_<<"ERROR motion_health reason=sdk_operation_failed\n"; return false; }
    if(!refresh(now)) {
        log_<<"ERROR motion_health reason=sdk_feedback left_valid="<<feedback_.arms[0].valid
            <<" right_valid="<<feedback_.arms[1].valid<<" left_advancing="<<advancing_[0]
            <<" right_advancing="<<advancing_[1]<<"\n"; return false;
    }
    for(int a=0;a<2;++a) {
        tianji_passive::ArmSample p; const bool passive_ok=drag_.passive_snapshot(a,now,p,200);
        if(!passive_ok) { log_<<"ERROR motion_health arm="<<a<<" reason=passive_stale\n"; return false; }
        // Vendor ARM_STATE_TRANS_TO_POSITION (101) is normal only after
        // this session has submitted the position-mode command. The outer
        // coordinator enforces the preparation timeout.
        const bool transition_allowed=mode_sent_ && !position_confirmed_;
        const bool passive_mode_ok=p.mode==0 || p.mode==1 || (transition_allowed && p.mode==101);
        const int sdk_mode=feedback_.arms[a].mode;
        const bool sdk_mode_ok=sdk_mode==0 || sdk_mode==1 || (transition_allowed && sdk_mode==101);
        if(p.error || p.drag || !passive_mode_ok || feedback_.arms[a].error_code || !sdk_mode_ok ||
           (position_confirmed_ && (p.mode!=1 || sdk_mode!=1))) {
            log_<<"ERROR motion_health arm="<<a<<" passive_mode="<<p.mode<<" passive_error="<<p.error
                <<" drag="<<p.drag<<" sdk_mode="<<feedback_.arms[a].mode
                <<" sdk_error="<<feedback_.arms[a].error_code<<" position_confirmed="<<position_confirmed_<<"\n";
            return false;
        }
    }
    return true;
}
bool SdkMotionOps::validate_target(const double target[2][7],std::uint64_t now) {
    TargetViolation detail;
    if (executor_.validate(target,now,&detail)) return true;
    const double to_deg=180.0/3.14159265358979323846;
    log_<<"ERROR target_rejected reason="<<static_cast<int>(detail.reason)
        <<" arm="<<detail.arm<<" joint="<<(detail.joint+1)<<" elapsed_ms="<<detail.elapsed_ms
        <<" target_deg="<<detail.target_rad*to_deg<<" previous_deg="<<detail.previous_rad*to_deg
        <<" speed_deg_s="<<detail.velocity_rad_s*to_deg<<" max_deg_s="<<detail.max_velocity_rad_s*to_deg
        <<" range_deg=["<<detail.lower_rad*to_deg<<","<<detail.upper_rad*to_deg<<"]\n";
    return false;
}
Submit SdkMotionOps::send_target(const double target[2][7],std::uint64_t now) {
    const Submit result=executor_.send(target,now);
    if(result!=Submit::Accepted) return result;
    // Snapshot the serial after submission, then require a later frame for
    // completion. A frame received while the SDK batch was being built is
    // not evidence about that batch.
    DCSS after; std::memset(&after,0,sizeof(after));
    if(!OnGetBuf(&after)) return Submit::OutcomeUnknown;
    for(int a=0;a<2;++a) {
        const int serial=after.m_Out[a].m_OutFrameSerial;
        if(serial<0 || serial>=1000000) return Submit::OutcomeUnknown;
        command_serial_[a]=serial;
    }
    std::memcpy(target_,target,sizeof(target_));target_sent_=true;queue_drained_=false;target_settle_since_ms_=0;return Submit::Accepted;
}
bool SdkMotionOps::at_target(std::uint64_t now) {
    if(!target_sent_ || !refresh(now)) {target_settle_since_ms_=0;return false;}
    if(!queue_drained_) {
        // OnClearSet only succeeds when the asynchronous SDK send slot is
        // no longer busy. It does not itself establish physical arrival.
        if(!sdk_.clear_batch()) return false;
        DCSS after; std::memset(&after,0,sizeof(after));
        if(!OnGetBuf(&after)) {failed_=true;return false;}
        for(int a=0;a<2;++a) {
            const int serial=after.m_Out[a].m_OutFrameSerial;
            if(serial<0 || serial>=1000000) {failed_=true;return false;}
            command_serial_[a]=serial;
        }
        queue_drained_=true;return false;
    }
    for(int a=0;a<2;++a) {
        const ArmTelemetry& f=feedback_.arms[a];
        if(!advances(command_serial_[a],f.frame_serial) || f.mode!=1 || f.error_code) {target_settle_since_ms_=0;return false;}
        for(int j=0;j<7;++j) if(std::fabs(f.positions_rad[j]-target_[a][j])>POSITION_TOLERANCE_RAD || std::fabs(f.velocities_rad_s[j])>STILL_RAD_S) {target_settle_since_ms_=0;return false;}
    }
    if(!target_settle_since_ms_) {
        target_settle_since_ms_=now;
        for(int a=0;a<2;++a) settle_serial_[a]=feedback_.arms[a].frame_serial;
        return false;
    }
    return now>=target_settle_since_ms_ && now-target_settle_since_ms_>=200 &&
           advances(settle_serial_[0],feedback_.arms[0].frame_serial) &&
           advances(settle_serial_[1],feedback_.arms[1].frame_serial);
}
void SdkMotionOps::request_stop() { log_<<"ERROR control outcome uncertain; sending SDK soft stop to both arms\n"; OnEMG_AB(); }
bool SdkMotionOps::stopped_queue_drained() { return sdk_.clear_batch(); }
bool SdkMotionOps::queue_gripper(int arm, unsigned short raw, std::uint64_t now) {
    if (arm < 0 || arm > 1 || !grippers_[arm]) return false;
    const auto epoch = write_epoch_, generation = connection_generation_, deadline = write_deadline_;
    return grippers_[arm]->request_position(raw, now, [this, arm, epoch, generation, deadline](const SdkWrite& write) {
        // Both-arm health is checked on the owner thread before entering the
        // transport fence. No feedback/persistence calls hold its mutex.
        if (!clock_ || !healthy(clock_())) return Submit::RejectedBeforeSend;
        const auto sampled_at = grippers_[arm]->received_ms();
        if (!sampled_at || grippers_[arm]->state() != AgRecovery::READY) return Submit::RejectedBeforeSend;
        const auto feedback_deadline = sampled_at + 501; // existing <=500 ms freshness
        return submit_motion(epoch, generation, std::min(deadline, feedback_deadline), write);
    });
}
GripperResult SdkMotionOps::poll_gripper(int arm) {
    if (arm<0 || arm>1 || !grippers_[arm]) return GripperResult::Unknown;
    const AgRecovery::PositionResult result=grippers_[arm]->position_result();
    if (result==AgRecovery::POSITION_ACK) { grippers_[arm]->take_position_result(); return GripperResult::Accepted; }
    if (result==AgRecovery::POSITION_NOT_SENT) { grippers_[arm]->take_position_result(); return GripperResult::NotSent; }
    if (result==AgRecovery::POSITION_UNKNOWN || result==AgRecovery::POSITION_IDLE) { grippers_[arm]->take_position_result(); return GripperResult::Unknown; }
    return GripperResult::Pending;
}
} // namespace control
