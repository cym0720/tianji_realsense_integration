#include "control_coordinator.hpp"
#include <cassert>
#include <vector>
using namespace control;
using namespace control_protocol;
struct Ops : MotionOps {
    bool marked=false, prepared=false, ready=false, healthy_value=true, target_ok=true, at=false, button_held=false;
    bool marker_ok=true, send_ok=true; int sends=0, stops=0, busy=0;
    Snapshot snapshot(std::uint64_t) { Snapshot s; for(int i=0;i<2;i++) s.arms[i].feedback_fresh=s.arms[i].error_free=s.arms[i].button_released=s.arms[i].state_available=s.arms[i].stationary=true; s.arms[0].button_released=!button_held; return s; }
    bool drag_observing() const { return true; } bool drag_idle() const { return true; }
    bool begin_marker() { marked=marker_ok; return marker_ok; }
    bool complete_marker() { marked=false; return true; }
    bool prepare_position() { prepared=true; return true; }
    bool position_ready(std::uint64_t) { return ready; }
    bool healthy(std::uint64_t) { return healthy_value; }
    bool validate_target(const double[2][7],std::uint64_t) { return target_ok; }
    Submit send_target(const double[2][7],std::uint64_t) { if(busy>0){--busy;return Submit::Busy;} ++sends; return send_ok ? Submit::Accepted : Submit::OutcomeUnknown; }
    bool at_target(std::uint64_t) { return at; }
    bool motion_may_have_started() const { return prepared; }
    void request_stop() { ++stops; }
};
static Command command(CommandKind kind,unsigned long long seq=0) { Command c; c.kind=kind; c.session_id="session"; c.sequence=seq; return c; }
int main() {
    Ops ops; std::vector<Result> responses;
    ControlCoordinator c(ops,[&](const Result& r,std::uint64_t g){ assert(g==7);responses.push_back(r);return true; },1000);
    c.request(command(CommandKind::BEGIN),7,10); assert(ops.marked && ops.prepared && !c.drag_allowed());
    assert(responses.empty()); c.tick(20); assert(responses.empty());
    ops.ready=true; c.tick(30); assert(responses.back().status==ResultStatus::ACCEPTED);
    c.request(command(CommandKind::TARGET,1),7,40); assert(ops.sends==1 && responses.back().sequence==1);
    c.request(command(CommandKind::END,2),7,50); c.tick(60); assert(ops.marked);
    ops.at=true; ops.button_held=true; c.tick(70);
    assert(!c.drag_allowed() && ops.marked && ops.stops==0);
    ops.button_held=false; c.tick(80); assert(c.drag_allowed() && !ops.marked && responses.back().status==ResultStatus::COMPLETED);
    Ops lost; ControlCoordinator d(lost,[](const Result&,std::uint64_t){return true;},1000);
    d.request(command(CommandKind::BEGIN),1,10); d.disconnect(2); assert(d.state()==State::Motion);
    d.disconnect(1); assert(d.state()==State::FaultLatched && lost.marked && lost.stops==1);
    Ops bad; ControlCoordinator e(bad,[](const Result&,std::uint64_t){return true;},1000);
    e.request(command(CommandKind::BEGIN),1,10); bad.ready=true; e.tick(20);
    e.request(command(CommandKind::TARGET,2),1,30); assert(bad.sends==0 && bad.stops==1 && bad.marked);
    Ops timeout; ControlCoordinator f(timeout,[](const Result&,std::uint64_t){return true;},1000);
    f.request(command(CommandKind::BEGIN),1,10); f.tick(1010); assert(timeout.stops==1 && timeout.marked);
    Ops queued; ControlCoordinator q(queued,[](const Result&,std::uint64_t){return true;},1000);
    q.request(command(CommandKind::BEGIN),1,10); queued.ready=true; q.tick(20);
    queued.busy=2; q.request(command(CommandKind::TARGET,1),1,30);
    q.tick(31); assert(queued.sends==0); q.tick(32); assert(queued.sends==1);
    Ops bad_end; ControlCoordinator z(bad_end,[](const Result&,std::uint64_t){return true;},1000);
    z.request(command(CommandKind::BEGIN),1,10); bad_end.ready=true; z.tick(20);
    z.request(command(CommandKind::TARGET,1),1,30);
    z.request(command(CommandKind::END,9),1,40);
    assert(z.state()==State::FaultLatched && bad_end.marked && bad_end.stops==1);
    Ops unhealthy; ControlCoordinator u(unhealthy,[](const Result&,std::uint64_t){return true;},1000);
    u.request(command(CommandKind::BEGIN),1,10); unhealthy.ready=true; u.tick(20);
    unhealthy.healthy_value=false; u.request(command(CommandKind::TARGET,1),1,30);
    assert(unhealthy.sends==0 && unhealthy.stops==1 && unhealthy.marked);
    Ops failed; failed.marker_ok=false; ControlCoordinator h(failed,[](const Result&,std::uint64_t){return true;},1000);
    h.request(command(CommandKind::BEGIN),1,10); assert(!failed.prepared && failed.stops==0 && h.state()==State::FaultLatched);
}
