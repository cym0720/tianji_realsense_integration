#define main original_sdk_main
#include "tests/test_control_motion_sdk.cpp"
#undef main
#include "control_coordinator.hpp"
#include <iostream>
using namespace control_protocol;
int probe(int gap,int lost_arm){
    std::memset(&d,0,sizeof(d));DragOps dragops; std::ostringstream log;ControlArbiter arbiter;drag_svc::Options options;drag_svc::DragService drag(arbiter,dragops,log,options);
    char marker[]="/tmp/tj_gap_XXXXXX";int fd=mkstemp(marker);assert(fd>=0);close(fd);unlink(marker);
    JointLimits limits={};limits.speed_percent=2;limits.acceleration_percent=2;
    for(int a=0;a<2;++a)for(int j=0;j<7;++j){limits.lower_rad[a][j]=-3;limits.upper_rad[a][j]=3;limits.max_velocity_rad_s[a][j]=0.1;}
    std::uint64_t now=0;
    SdkMotionOps ops(drag,arbiter,[](std::uint64_t generation,const SdkWrite& write) {
        if(generation != 1) return Submit::RejectedBeforeSend;
        return write() ? Submit::Accepted : Submit::OutcomeUnknown;
    },[&] { return now; },limits,marker,std::string(marker)+".drag",log);
    int completed=0;ControlCoordinator c(arbiter,ops,[&](const Result&r,uint64_t){if(r.status==ResultStatus::COMPLETED)++completed;return true;},6000,&log);
    int serial=0;auto feed=[&](int t,bool held){now=t;++serial;for(int a=0;a<2;++a){d.m_Out[a].m_OutFrameSerial=serial;tianji_passive::ArmSample s={serial,d.m_State[a].m_CurState,0,0,0,0,0};s.button=(a==lost_arm&&held);if(a!=lost_arm || t<=1270 || t>=1270+gap)drag.on_passive_sample(a,s,t);}};
    feed(1000,false);ops.observe(1000);feed(1010,false);Command cmd={};cmd.kind=CommandKind::BEGIN;cmd.session_id="probe";c.request(cmd,1,1010);c.tick(1010);feed(1020,false);c.tick(1020);feed(1030,false);c.tick(1030);
    cmd.kind=CommandKind::TARGET;cmd.sequence=1;std::memset(cmd.positions_rad,0,sizeof(cmd.positions_rad));feed(1050,false);c.request(cmd,1,1050);
    cmd.kind=CommandKind::END;cmd.sequence=2;c.request(cmd,1,1060);c.tick(1060);
    for(int t=1070;t<=1270;t+=10){feed(t,true);c.tick(t);}
    assert(completed==1 && arbiter.state()==State::Motion && access(marker,F_OK)!=0);c.disconnect(1);
    const int sends_after_end=sdk_sends, stops_after_end=sdk_stops;
    for(int t=1280;t<1270+gap;t+=10){feed(t,false);c.tick(t);}
    for(int t=1270+gap;t<=1270+gap+10000;t+=10){feed(t,false);c.tick(t);}
    tianji_passive::ArmSample sample;bool fresh=drag.passive_snapshot(lost_arm,1270+gap+10000,sample,200);
    std::cout<<"lost_arm="<<lost_arm<<" gap_ms="<<gap<<" completed="<<completed<<" idle="<<(arbiter.state()==State::Idle)<<" motion="<<(arbiter.state()==State::Motion)<<" fault="<<(arbiter.state()==State::FaultLatched)<<" passive_fresh="<<fresh<<" marker="<<(access(marker,F_OK)==0)<<" log_bytes="<<log.str().size()<<std::endl;
    const auto expected=static_cast<unsigned>(gap)>options.passive_stale_ms ? State::FaultLatched : State::Idle;
    if (completed!=1 || sdk_sends!=sends_after_end || sdk_stops!=stops_after_end || !fresh ||
        access(marker,F_OK)==0 || arbiter.state()!=expected)
        return 1;
    if (expected==State::FaultLatched) {
        drag.on_passive(lost_arm,tianji_passive::PRESSED,now);
        cmd.kind=CommandKind::BEGIN;
        c.request(cmd,2,now);
        if (sdk_sends!=sends_after_end || sdk_stops!=stops_after_end || arbiter.state()!=expected ||
            log.str().find("reason=passive_continuity_lost")==std::string::npos) return 1;
    }
    return 0;
}
int main(){int n=0;for(int gap:{100,500,1000,1010,2000})for(int a:{0,1})n+=probe(gap,a);return n?1:0;}
