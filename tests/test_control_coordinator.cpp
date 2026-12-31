#include "control_coordinator.hpp"
#include <cassert>
#include <vector>
using namespace control;
using namespace control_protocol;
struct Ops : MotionOps {
    bool marked=false, prepared=false, ready=false, healthy_value=true, target_ok=true, at=false, button_held=false;
    bool marker_ok=true, completion_ok=true, send_ok=true, queue_drained=true, stationary=true, advancing=true, error_free=true, grip_ready=true; int sends=0, attempts=0, stops=0, busy=0, serial=0, mode=0, grip_arm=-1, grip_raw=-1;
    GripperResult grip_result=GripperResult::Pending;
    Snapshot snapshot(std::uint64_t) { Snapshot s; if (advancing) ++serial; for(int i=0;i<2;i++) { s.arms[i].feedback_fresh=s.arms[i].button_released=s.arms[i].state_available=true; s.arms[i].error_free=error_free; s.arms[i].stationary=stationary; s.arms[i].mode=mode; s.arms[i].sdk_serial=s.arms[i].passive_serial=serial; } s.arms[0].button_released=!button_held; return s; }
    bool begin_marker() { marked=marker_ok; return marker_ok; }
    bool complete_marker() { if (!completion_ok) return false; marked=false; return true; }
    bool prepare_position() { prepared=true; return true; }
    bool position_ready(std::uint64_t) { return ready; }
    bool healthy(std::uint64_t) { return healthy_value; }
    bool validate_target(const double[2][7],std::uint64_t) { return target_ok; }
    Submit send_target(const double[2][7],std::uint64_t) { ++attempts; if(busy>0){--busy;return Submit::Busy;} ++sends; return send_ok ? Submit::Accepted : Submit::OutcomeUnknown; }
    bool at_target(std::uint64_t) { return at; }
    bool motion_may_have_started() const { return prepared; }
    void request_stop() { ++stops; }
    bool stopped_queue_drained() { return queue_drained; }
    bool queue_gripper(int arm,unsigned short raw,std::uint64_t) { if(!grip_ready)return false;grip_arm=arm;grip_raw=raw;return true; }
    GripperResult poll_gripper(int) { return grip_result; }
};
static Command command(CommandKind kind,unsigned long long seq=0) { Command c; c.kind=kind; c.session_id="session"; c.sequence=seq; return c; }
// A lost connection is recoverable only after BEGIN was acknowledged and
// before any frame entered the executor. The original lease still bounds it.
static void test_empty_disconnect() {
    for(int scenario=0;scenario<12;++scenario) {
        Ops ops; ops.ready=true; ControlArbiter arbiter; std::vector<Result> replies;
        ControlCoordinator c(arbiter,ops,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},2000);
        c.request(command(CommandKind::BEGIN),17,100); c.tick(477);
        assert(replies.back().status==ResultStatus::ACCEPTED);
        c.disconnect(16); assert(!ops.stops);
        if(scenario==1 || scenario==2) {
            if(scenario==2) ops.busy=1;
            c.request(command(CommandKind::TARGET,1),17,480);
            c.disconnect(17);
            assert(c.state()==State::FaultLatched && ops.marked && ops.stops==1);
            continue;
        }
        c.disconnect(17); c.disconnect(17);
        assert(ops.marked && ops.stops==1 && !c.drag_allowed() && !ops.attempts);
        c.request(command(CommandKind::BEGIN),18,490);
        assert(replies.back().reason=="motion_recovering");
        c.request(command(CommandKind::TARGET,1),17,491);
        assert(replies.back().status==ResultStatus::REJECTED && !ops.attempts);
        ops.mode=1; c.tick(500); ops.mode=0;
        ops.advancing=scenario!=3; ops.error_free=scenario!=4; ops.stationary=scenario!=5;
        ops.button_held=scenario==6; ops.queue_drained=scenario!=7; ops.completion_ok=scenario!=8;
        if(scenario==9) ops.mode=1;
        for(int t=600;t<=1000;t+=100) c.tick(t);
        assert(ops.marked && !c.drag_allowed());
        if(scenario==10) { c.tick(1400); assert(ops.marked && !c.drag_allowed()); }
        else if(scenario==11) c.tick(2477);
        else c.tick(1100);
        if(!scenario) {
            assert(c.drag_allowed() && !ops.marked && ops.stops==1 && !ops.attempts);
            c.request(command(CommandKind::BEGIN),18,1110,1102,1099);
            assert(replies.back().status==ResultStatus::REJECTED);
            c.request(command(CommandKind::BEGIN),17,1111);
            assert(replies.back().reason=="connection_reused");
            c.request(command(CommandKind::BEGIN),19,1112); c.tick(1113);
            assert(replies.back().status==ResultStatus::ACCEPTED && !ops.sends);
        } else {
            c.tick(2477);
            assert(c.state()==State::FaultLatched && ops.marked && !ops.attempts);
        }
    }
}

static void test_empty_cancel() {
    for (int scenario=0;scenario<6;++scenario) {
        Ops ops; ops.ready=true; ControlArbiter arbiter; std::vector<Result> replies;
        ControlCoordinator c(arbiter,ops,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},2000);
        c.request(command(CommandKind::BEGIN),1,10); c.tick(20);
        if (scenario==4) {
            c.disconnect(1,true);
            assert(c.state()==State::FaultLatched && ops.marked && ops.stops==1);
            continue;
        }
        if (scenario==5) c.request(command(CommandKind::TARGET,1),1,30);
        Command cancel=command(CommandKind::CANCEL,1); cancel.trace_id=77;
        c.request(cancel,1,40);
        if (scenario==5) {
            assert(c.state()==State::FaultLatched && ops.marked && replies.back().reason=="invalid_cancel");
            continue;
        }
        assert(ops.stops==1 && ops.marked && replies.size()==1 && !ops.attempts);
        if (scenario==1) c.disconnect(1);
        if (scenario==2) ops.queue_drained=false;
        if (scenario==3) ops.error_free=false;
        for(int t=50;t<550;t+=100) c.tick(t);
        assert(ops.marked && !c.drag_allowed());
        c.tick(550); c.tick(2020);
        assert(!ops.attempts && ops.stops==1);
        if (scenario>=2) {
            assert(ops.marked && c.state()==State::FaultLatched && replies.size()==2);
            assert(replies.back().status==ResultStatus::OUTCOME_UNKNOWN);
        } else {
            assert(!ops.marked && c.drag_allowed());
            if(scenario==1) assert(replies.size()==1);
            else assert(replies.size()==2 && replies.back().trace_id==77 && replies.back().sequence==1 &&
                        replies.back().status==ResultStatus::COMPLETED && replies.back().reason=="cancelled_before_target");
        }
    }
}

int main() {
    test_empty_cancel();
    test_empty_disconnect();
    Ops ops; std::vector<Result> responses;
    ControlArbiter arbiter_c;
    ControlCoordinator c(arbiter_c,ops,[&](const Result& r,std::uint64_t g){ assert(g==7);responses.push_back(r);return true; },1000);
    c.request(command(CommandKind::BEGIN),7,10); assert(ops.marked && ops.prepared && !c.drag_allowed());
    assert(responses.empty()); c.tick(20); assert(responses.empty());
    ops.ready=true; c.tick(30); assert(responses.back().status==ResultStatus::ACCEPTED);
    c.request(command(CommandKind::TARGET,1),7,40); assert(ops.sends==1 && responses.back().sequence==1);
    c.request(command(CommandKind::END,2),7,50); c.tick(60); assert(ops.marked);
    ops.at=true; ops.button_held=true; c.tick(70);
    assert(!c.drag_allowed() && !ops.marked && ops.stops==0 && responses.back().status==ResultStatus::COMPLETED);
    ops.button_held=false; c.tick(80); assert(c.drag_allowed() && !ops.marked && responses.back().status==ResultStatus::COMPLETED);
    for (std::uint64_t release : {1049,1050,1051,9000}) {
        Ops held; held.ready=true; std::vector<Result> replies;
        ControlArbiter arbiter_pending;
        ControlCoordinator pending(arbiter_pending,held,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000);
        pending.request(command(CommandKind::BEGIN),1,10); pending.tick(20);
        pending.request(command(CommandKind::TARGET,1),1,40);
        pending.request(command(CommandKind::END,2),1,50);
        held.button_held=true; held.at=true; pending.tick(60);
        assert(replies.size()==3 && replies.back().sequence==2 && replies.back().status==ResultStatus::COMPLETED);
        pending.disconnect(1);
        pending.request(command(CommandKind::BEGIN),2,70);
        assert(replies.back().status==ResultStatus::REJECTED);
        pending.tick(release-1);
        assert(!pending.drag_allowed() && !held.marked && held.stops==0 && held.sends==1);
        held.button_held=false; pending.tick(release);
        assert(pending.drag_allowed() && held.stops==0 && replies.size()==4);
    }
    for (int scenario=0;scenario<5;++scenario) {
        Ops end; end.ready=true; std::vector<Result> replies;
        ControlArbiter arbiter_closing;
        ControlCoordinator closing(arbiter_closing,end,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000);
        closing.request(command(CommandKind::BEGIN),1,10); closing.tick(20);
        closing.request(command(CommandKind::TARGET,1),1,40);
        closing.request(command(CommandKind::END,2),1,50);
        end.button_held=true;
        end.at=scenario!=0;
        end.completion_ok=scenario!=1;
        end.error_free=scenario!=2;
        end.stationary=scenario!=3;
        if (scenario==4) closing.disconnect(1);
        else {closing.tick(60); closing.tick(1050);}
        assert(closing.state()==State::FaultLatched && end.marked && end.stops==1);
        if (scenario!=4) assert(replies.back().status==ResultStatus::OUTCOME_UNKNOWN);
    }
    Ops lost; ControlArbiter arbiter_d; ControlCoordinator d(arbiter_d,lost,[](const Result&,std::uint64_t){return true;},1000);
    d.request(command(CommandKind::BEGIN),1,10); d.disconnect(2); assert(d.state()==State::Motion);
    d.disconnect(1); assert(d.state()==State::FaultLatched && lost.marked && lost.stops==1);
    Ops bad; ControlArbiter arbiter_e; ControlCoordinator e(arbiter_e,bad,[](const Result&,std::uint64_t){return true;},1000);
    e.request(command(CommandKind::BEGIN),1,10); bad.ready=true; e.tick(20);
    e.request(command(CommandKind::TARGET,2),1,30); assert(bad.sends==0 && bad.stops==1 && bad.marked);
    Ops timeout; ControlArbiter arbiter_f; ControlCoordinator f(arbiter_f,timeout,[](const Result&,std::uint64_t){return true;},1000);
    f.request(command(CommandKind::BEGIN),1,10); f.tick(1010); assert(timeout.stops==1 && timeout.marked);
    Ops queued; ControlArbiter arbiter_q; ControlCoordinator q(arbiter_q,queued,[](const Result&,std::uint64_t){return true;},1000);
    q.request(command(CommandKind::BEGIN),1,10); queued.ready=true; q.tick(20);
    queued.busy=2; q.request(command(CommandKind::TARGET,1),1,30);
    q.tick(31); assert(queued.sends==0); q.tick(32); assert(queued.sends==1);
    Ops bad_end; ControlArbiter arbiter_z; ControlCoordinator z(arbiter_z,bad_end,[](const Result&,std::uint64_t){return true;},1000);
    z.request(command(CommandKind::BEGIN),1,10); bad_end.ready=true; z.tick(20);
    z.request(command(CommandKind::TARGET,1),1,30);
    z.request(command(CommandKind::END,9),1,40);
    assert(z.state()==State::FaultLatched && bad_end.marked && bad_end.stops==1);
    Ops unhealthy; ControlArbiter arbiter_u; ControlCoordinator u(arbiter_u,unhealthy,[](const Result&,std::uint64_t){return true;},1000);
    u.request(command(CommandKind::BEGIN),1,10); unhealthy.ready=true; u.tick(20);
    unhealthy.healthy_value=false; u.request(command(CommandKind::TARGET,1),1,30);
    assert(unhealthy.sends==0 && unhealthy.stops==1 && unhealthy.marked);
    Ops failed; failed.marker_ok=false; ControlArbiter arbiter_h; ControlCoordinator h(arbiter_h,failed,[](const Result&,std::uint64_t){return true;},1000);
    h.request(command(CommandKind::BEGIN),1,10); assert(!failed.prepared && failed.stops==0 && h.state()==State::FaultLatched);

    // A target rejected before SDK submission must stop, observe advancing
    // stationary feedback, and hand ownership back even if the client leaves.
    Ops rejected; ControlArbiter arbiter_r; ControlCoordinator r(arbiter_r,rejected,[](const Result&,std::uint64_t){return true;},2000);
    r.request(command(CommandKind::BEGIN),1,10); rejected.ready=true; r.tick(20);
    r.request(command(CommandKind::TARGET,1),1,30); rejected.target_ok=false;
    r.request(command(CommandKind::TARGET,2),1,40);
    assert(rejected.stops==1 && rejected.marked && !r.drag_allowed());
    r.disconnect(1);
    rejected.button_held=true; r.tick(140); r.tick(240); assert(!r.drag_allowed());
    rejected.button_held=false; rejected.queue_drained=false;
    for(int t=340;t<=940;t+=100) r.tick(t);
    assert(!r.drag_allowed() && rejected.marked);
    rejected.queue_drained=true; r.tick(1040);
    assert(r.drag_allowed() && !rejected.marked);
    r.request(command(CommandKind::BEGIN),2,1050);
    assert(rejected.marked && r.state()==State::Motion);

    // Stale/frozen frames cannot establish a stable stopped interval.
    Ops frozen; ControlArbiter arbiter_v; ControlCoordinator v(arbiter_v,frozen,[](const Result&,std::uint64_t){return true;},1000);
    v.request(command(CommandKind::BEGIN),1,10); frozen.ready=true; v.tick(20);
    frozen.target_ok=false; v.request(command(CommandKind::TARGET,1),1,30); frozen.advancing=false;
    for(int t=130;t<1030;t+=100) v.tick(t);
    v.tick(1030); assert(v.state()==State::FaultLatched && frozen.marked);

    Ops actual_fault; ControlArbiter arbiter_x; ControlCoordinator x(arbiter_x,actual_fault,[](const Result&,std::uint64_t){return true;},1000);
    x.request(command(CommandKind::BEGIN),1,10); actual_fault.ready=true; x.tick(20);
    actual_fault.target_ok=false; x.request(command(CommandKind::TARGET,1),1,30);
    actual_fault.error_free=false;
    for(int t=130;t<=1030;t+=100) x.tick(t);
    assert(x.state()==State::FaultLatched && actual_fault.marked);

    // A submitted command with an unknown SDK result must remain locked.
    Ops unknown; ControlArbiter arbiter_w; ControlCoordinator w(arbiter_w,unknown,[](const Result&,std::uint64_t){return true;},1000);
    w.request(command(CommandKind::BEGIN),1,10); unknown.ready=true; w.tick(20);
    unknown.send_ok=false; w.request(command(CommandKind::TARGET,1),1,30);
    for(int t=130;t<1030;t+=100) w.tick(t);
    assert(w.state()==State::FaultLatched && unknown.marked && !w.drag_allowed());

    Ops grip; std::vector<Result> grip_replies;
    ControlArbiter arbiter_gc;
    ControlCoordinator gc(arbiter_gc,grip,[&](const Result& reply,std::uint64_t){grip_replies.push_back(reply);return true;},2000);
    gc.request(command(CommandKind::BEGIN),1,10); grip.ready=true; gc.tick(20);
    Command gr=command(CommandKind::GRIPPER,1); gr.gripper_arm=0; gr.gripper_position=950;
    gc.request(gr,1,30); assert(grip_replies.back().reason=="joint_target_required" && grip.grip_arm==-1);
    gc.request(command(CommandKind::TARGET,1),1,40);
    gr.sequence=2; grip.grip_ready=false; gc.request(gr,1,50);
    assert(grip_replies.back().reason=="gripper_not_ready" && gc.state()==State::Motion);
    grip.grip_ready=true; gc.request(gr,1,60); assert(grip.grip_arm==0 && grip.grip_raw==950);
    const std::size_t before=grip_replies.size(); gc.tick(70); assert(grip_replies.size()==before);
    grip.grip_result=GripperResult::Accepted; gc.tick(80);
    assert(grip_replies.back().sequence==2 && grip_replies.back().status==ResultStatus::ACCEPTED);
    gc.request(command(CommandKind::END,3),1,90); grip.at=true; gc.tick(100); assert(gc.drag_allowed());

    // The target lease starts at transport receipt, not at dequeuing.
    for (std::uint64_t retry : {128,129,130}) {
        Ops lease; lease.busy=1; std::vector<Result> replies;
        ControlArbiter arbiter_c;
        ControlCoordinator c(arbiter_c,lease,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000);
        c.request(command(CommandKind::BEGIN),1,10); lease.ready=true; c.tick(20);
        c.request(command(CommandKind::TARGET,1),1,90,29);
        assert(lease.attempts==1); c.tick(retry);
        assert(lease.attempts==(retry<129 ? 2 : 1));
        assert(replies.back().sequence==1);
        assert(replies.back().status==(retry<129 ? ResultStatus::ACCEPTED : ResultStatus::REJECTED));
    }
    for (bool healthy : {false,true}) {
        Ops changed; changed.busy=1; std::vector<Result> replies;
        ControlArbiter arbiter_c;
        ControlCoordinator c(arbiter_c,changed,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000);
        c.request(command(CommandKind::BEGIN),1,10); changed.ready=true; c.tick(20);
        c.request(command(CommandKind::TARGET,1),1,30);
        changed.target_ok=false; changed.healthy_value=healthy; c.tick(31);
        assert(changed.attempts==1 && replies.back().sequence==1 && changed.marked);
        assert(replies.back().status==(healthy ? ResultStatus::REJECTED : ResultStatus::OUTCOME_UNKNOWN));
    }
    for (bool late_end : {false,true}) {
        Ops expired; std::vector<Result> replies; std::uint64_t dropped=0;
        ControlArbiter arbiter_c;
        ControlCoordinator c(arbiter_c,expired,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000,NULL,
                             [&](std::uint64_t gen){dropped=gen;});
        c.request(command(CommandKind::BEGIN),1,10); expired.ready=true; c.tick(20);
        c.request(command(CommandKind::TARGET,1),1,30); expired.at=true;
        if (late_end) c.request(command(CommandKind::END,2),1,1030);
        c.tick(1030);
        assert(expired.marked && expired.stops==1 && c.state()==State::FaultLatched);
        if (late_end) assert(dropped==0 && replies.size()==3 && replies.back().sequence==2 && replies.back().status==ResultStatus::OUTCOME_UNKNOWN);
        else assert(dropped==1 && replies.size()==2 && replies.back().sequence==1);
    }

    Ops grip_unknown; ControlArbiter arbiter_gu; ControlCoordinator gu(arbiter_gu,grip_unknown,[](const Result&,std::uint64_t){return true;},1000);
    gu.request(command(CommandKind::BEGIN),1,10); grip_unknown.ready=true; gu.tick(20);
    gu.request(command(CommandKind::TARGET,1),1,30); gr.sequence=2; gu.request(gr,1,40);
    grip_unknown.grip_result=GripperResult::Unknown; gu.tick(50);
    assert(gu.state()==State::FaultLatched && grip_unknown.marked && grip_unknown.stops==1);

    // A definitive server-side END does not imply the client saw its reply.
    // Missing delivery must not turn a held button into a new drag request.
    {
        Ops stopped; stopped.ready=true; ControlArbiter arbiter;
        unsigned completed=0, dropped=0;
        ControlCoordinator service(arbiter,stopped,[&](const Result& reply,std::uint64_t){
            if (reply.status!=ResultStatus::COMPLETED) return true;
            assert(reply.sequence==2 && !stopped.marked);
            ++completed; return false;
        },1000,nullptr,[&](std::uint64_t generation){assert(generation==1); ++dropped;});
        service.request(command(CommandKind::BEGIN),1,10); service.tick(20);
        service.request(command(CommandKind::TARGET,1),1,30);
        service.request(command(CommandKind::END,2),1,40);
        stopped.at=true; stopped.button_held=true; service.tick(50); service.disconnect(1);
        assert(completed==1 && dropped==1 && !service.drag_allowed() && stopped.stops==0);
        stopped.healthy_value=false; stopped.button_held=false; service.tick(55);
        assert(!service.drag_allowed());
        stopped.healthy_value=true; service.tick(60);
        assert(service.drag_allowed() && completed==1 && stopped.sends==1 && stopped.stops==0);
        service.request(command(CommandKind::BEGIN),1,70); // old generation cannot be reused
        assert(service.drag_allowed() && !stopped.marked);
    }

    // When the gripper echo is unresolved, no following TARGET/END is sent
    // or considered completed. An unknown write stops once and stays latched.
    {
        Ops pending; pending.ready=true; ControlArbiter arbiter;
        std::vector<Result> replies;
        ControlCoordinator service(arbiter,pending,[&](const Result& r,std::uint64_t){replies.push_back(r);return true;},1000);
        service.request(command(CommandKind::BEGIN),1,10); service.tick(20);
        service.request(command(CommandKind::TARGET,1),1,30);
        service.request(gr,1,40);
        service.request(command(CommandKind::TARGET,3),1,50);
        assert(replies.back().sequence==3 && replies.back().status==ResultStatus::REJECTED);
        service.request(command(CommandKind::END,3),1,60);
        assert(replies.back().sequence==3 && replies.back().status==ResultStatus::REJECTED);
        pending.grip_result=GripperResult::Unknown; pending.at=true;
        service.tick(80); service.tick(100); service.disconnect(1); service.shutdown();
        assert(replies.size()==5 && replies.back().sequence==2 && replies.back().status==ResultStatus::OUTCOME_UNKNOWN);
        assert(pending.marked && !service.drag_allowed() && pending.stops==1 && pending.sends==1);
    }
}
