#include "control_motion_sdk.hpp"
#include "MarvinSDK.h"
#include "drag.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <unistd.h>
using namespace control;
static DCSS d;
static bool busy = false, *revoke_during_staging = nullptr;
static int sdk_sends = 0, sdk_stops = 0;
static int mode_pending[2]={-1,-1};
static double command_deg[2][7]={};
extern "C" {
bool OnGetBuf(DCSS* out) { *out=d; return true; }
bool OnClearSet() { if (busy) return false; mode_pending[0]=mode_pending[1]=-1; return true; }
bool OnSetJointLmt_A(int,int) { return true; }
bool OnSetJointLmt_B(int,int) { return true; }
bool OnSetTargetState_A(int mode) {mode_pending[0]=mode;return true;}
bool OnSetTargetState_B(int mode) {mode_pending[1]=mode;return true;}
bool OnSetJointCmdPos_A(double* p) {std::memcpy(command_deg[0],p,7*sizeof(double));return true;}
bool OnSetJointCmdPos_B(double* p) { if (revoke_during_staging) *revoke_during_staging = false;std::memcpy(command_deg[1],p,7*sizeof(double));return true;}
bool OnSetSend() { ++sdk_sends;for(int a=0;a<2;++a) if(mode_pending[a]>=0) {d.m_State[a].m_CurState=mode_pending[a];mode_pending[a]=-1;} return true;}
void OnEMG_AB() { ++sdk_stops; }
bool OnSetImpType_A(int) { return true; }
bool OnSetImpType_B(int) { return true; }
bool OnSetDragSpace_A(int) { return true; }
bool OnSetDragSpace_B(int) { return true; }
long OnGetChDataA(unsigned char*, long*) { return 0; }
long OnGetChDataB(unsigned char*, long*) { return 0; }
bool OnSetChDataA(unsigned char*, long, long) { return true; }
bool OnSetChDataB(unsigned char*, long, long) { return true; }
}
struct DragOps:drag_svc::DragArmOps {
    bool begin_session(){return true;} bool complete_session(){return true;}
    bool link(){return true;} bool release(){return true;}
    bool send_position(int){assert(false);return false;} bool send_mode(int){assert(false);return false;}
    bool send_drag_on(int){assert(false);return false;} bool send_drag_off(int){assert(false);return false;}
    bool send_idle(int){assert(false);return false;}
};
static void update(drag_svc::DragService& service,int serial,std::uint64_t now) {
    for(int a=0;a<2;++a) {
        d.m_Out[a].m_OutFrameSerial=serial;
        tianji_passive::ArmSample s={serial,d.m_State[a].m_CurState,0,0,0,0,0};
        service.on_passive_sample(a,s,now);
    }
}
int main() {
    std::memset(&d,0,sizeof(d)); DragOps dragops; std::ostringstream log;
    ControlArbiter arbiter;
    drag_svc::Options options; drag_svc::DragService drag(arbiter,dragops,log,options);
    char marker[]="/tmp/tianji_control_motion_XXXXXX"; int fd=mkstemp(marker); assert(fd>=0);close(fd);unlink(marker);
    JointLimits limits={}; limits.speed_percent=2;limits.acceleration_percent=2;
    for(int a=0;a<2;++a)for(int j=0;j<7;++j){limits.lower_rad[a][j]=-3;limits.upper_rad[a][j]=3;limits.max_velocity_rad_s[a][j]=0.1;}
    std::string drag_marker=std::string(marker)+".drag";
    std::uint64_t commit_clock = 1010;
    bool live = true;
    SdkMotionOps ops(drag, arbiter, [&](std::uint64_t generation, const SdkWrite& write) {
        if (!live || generation != 1) return Submit::RejectedBeforeSend;
        return write() ? Submit::Accepted : Submit::OutcomeUnknown;
    }, [&] { return commit_clock; }, limits, marker, drag_marker, log);
    update(drag,1,1000); assert(!ops.snapshot(1000).safe_for_motion());
    update(drag,2,1010); assert(ops.snapshot(1010).safe_for_motion());
    { std::ofstream f(drag_marker.c_str()); f << "unresolved"; }
    assert(!ops.snapshot(1010).safe_for_motion());
    assert(unlink(drag_marker.c_str())==0);
    assert(arbiter.begin_motion("x",1,ops.snapshot(1010))==BeginResult::Accepted);
    ops.set_write_deadline(2000);
    assert(ops.begin_marker()); assert(ops.prepare_position());
    assert(!ops.position_ready(1020)); // speed settings
    commit_clock = 1030;
    update(drag,3,1030); assert(!ops.position_ready(1030)); // mode requested
    // State 101 is an allowed transition only while position mode is pending.
    d.m_State[0].m_CurState=d.m_State[1].m_CurState=101;
    update(drag,4,1035); assert(ops.healthy(1035)); assert(!ops.position_ready(1035));
    // SDK reaches position before the passive sample does: still wait.
    d.m_State[0].m_CurState=d.m_State[1].m_CurState=1;
    d.m_Out[0].m_OutFrameSerial=5; d.m_Out[1].m_OutFrameSerial=5;
    assert(!ops.position_ready(1038));
    update(drag,6,1040); assert(ops.position_ready(1040)); assert(ops.healthy(1040));
    double target[2][7]={}; target[0][0]=0.001;
    commit_clock = 1060;
    assert(ops.validate_target(target,1060)); assert(ops.send_target(target,1060)==Submit::Accepted);
    assert(std::fabs(command_deg[0][0]-0.0572957795)<1e-7);
    assert(!ops.at_target(1060)); // wait until SDK send slot is clear
    d.m_Out[0].m_FB_Joint_Pos[0]=command_deg[0][0]; update(drag,7,1070);
    assert(!ops.at_target(1070)); // fresh target feedback starts the settle interval
    assert(!ops.at_target(1275)); // a frozen frame cannot prove continuous feedback
    update(drag,8,1280); assert(ops.at_target(1280));
    assert(ops.snapshot(1280).safe_for_motion());
    const int before = sdk_sends;
    commit_clock = 1280;
    busy = true;
    assert(ops.send_target(target,1280)==Submit::Busy);
    busy = false;
    revoke_during_staging = &live;
    assert(ops.send_target(target,1280)==Submit::RejectedBeforeSend && sdk_sends==before);
    revoke_during_staging = nullptr;
    live = true;
    ops.set_write_deadline(1280);
    assert(ops.send_target(target,1280)==Submit::RejectedBeforeSend && sdk_sends==before);
    assert(!send_arm_drag_on(log,0,{}) && !send_arm_drag_off(log,1,{}) && sdk_sends==before);
    const WriteFence drag_exit = [](const SdkWrite& write) {
        return write() ? Submit::Accepted : Submit::OutcomeUnknown;
    };
    assert(send_arm_drag_off(log,1,drag_exit) && sdk_sends==before+1);
    assert(ops.complete_marker()); assert(arbiter.state()==State::Motion); assert(access(marker,F_OK)!=0);
    assert(arbiter.accept_frame("x",1,1)==FrameDecision::Accepted);
    assert(arbiter.finish_motion("x",1,2,MotionResult::Confirmed,ops.snapshot(1280),1280));
    d.m_State[1].m_CurState=100;
    d.m_Out[0].m_OutFrameSerial=d.m_Out[1].m_OutFrameSerial=9;
    assert(!ops.healthy(1290)); // SDK fault mode cannot hide behind an older passive sample
    assert(!ops.snapshot(1290).arms[1].error_free);

    // Real coordinator, SDK adapter, passive samples and file-backed marker;
    // only vendor calls are substituted. No joint command in this session.
    d.m_State[0].m_CurState=d.m_State[1].m_CurState=0;
    SdkMotionOps empty(drag,arbiter,[](std::uint64_t g,const SdkWrite& write) {
        assert(g==2); return write() ? Submit::Accepted : Submit::OutcomeUnknown;
    },[&]{return commit_clock;},limits,marker,drag_marker,log);
    int replies=0;
    ControlCoordinator c(arbiter,empty,[&](const control_protocol::Result& r,std::uint64_t){
        assert(r.status==control_protocol::ResultStatus::ACCEPTED); ++replies; return true;
    },6000,&log);
    const int initial_sends=sdk_sends;
    update(drag,10,1300); empty.observe(1300);
    update(drag,11,1310); commit_clock=1310;
    control_protocol::Command begin; begin.session_id="empty"; c.request(begin,2,1310);
    for(int i=0;i<3;++i) { commit_clock+=10; update(drag,12+i,commit_clock); c.tick(commit_clock); }
    assert(replies==1 && sdk_sends==initial_sends+2 && !arbiter.accepted_frames());
    c.disconnect(2);
    assert(sdk_stops==1 && !c.drag_allowed() && access(marker,F_OK)==0);
    for (int i=0;i<10;++i) {
        d.m_State[0].m_CurState=d.m_State[1].m_CurState=i<3 ? ARM_STATE_TRANS_TO_IDLE : ARM_STATE_IDLE;
        commit_clock+=100; update(drag,15+i,commit_clock);
        busy=i==8; c.tick(commit_clock);
        if(i<9) assert(!c.drag_allowed() && access(marker,F_OK)==0);
    }
    assert(c.drag_allowed() && access(marker,F_OK)!=0 && replies==1);
    assert(sdk_stops==1 && sdk_sends==initial_sends+2);
}
