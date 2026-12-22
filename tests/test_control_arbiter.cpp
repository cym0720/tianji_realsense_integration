#include "control_arbiter.hpp"
#include <cassert>
#include <iostream>
using namespace control;
static Snapshot safe() { Snapshot s; for (int i=0;i<2;++i) s.arms[i].feedback_fresh=s.arms[i].error_free=s.arms[i].button_released=s.arms[i].state_available=s.arms[i].stationary=true; return s; }
int main() {
    ControlArbiter a; Snapshot s=safe(); Snapshot bad=s; bad.arms[1].feedback_fresh=false;
    assert(a.begin_motion("x",1,bad,true,true)==BeginResult::UnsafeSnapshot);
    assert(a.begin_motion("x",1,s,false,true)==BeginResult::Busy);
    assert(a.begin_motion("x",1,s,true,true)==BeginResult::Accepted);
    assert(a.on_button_event()==ButtonDecision::Busy);
    assert(a.begin_motion("x",1,s,true,true)==BeginResult::Duplicate);
    assert(a.begin_motion("y",2,s,true,true)==BeginResult::Busy);
    assert(a.accept_frame("x",2,1)==FrameDecision::NotInSession);
    assert(a.accept_frame("x",1,2)==FrameDecision::OutOfOrder);
    assert(a.accept_frame("x",1,1)==FrameDecision::Accepted);
    assert(a.accept_frame("x",1,1)==FrameDecision::OutOfOrder);
    assert(!a.finish_motion("x",1,1,MotionResult::Confirmed,s));
    assert(a.finish_motion("x",1,2,MotionResult::Confirmed,s));
    assert(a.begin_motion("x",1,s,true,true)==BeginResult::Duplicate);
    // Long-running service supports more than 256 distinct connections.
    for (std::uint64_t g=2;g<1002;++g) {
        assert(a.begin_motion("x",g,s,true,true)==BeginResult::Accepted);
        assert(a.accept_frame("x",g,1)==FrameDecision::Accepted);
        assert(a.finish_motion("x",g,2,MotionResult::Confirmed,s));
    }
    assert(a.begin_motion("x",1002,s,true,true)==BeginResult::Accepted);
    a.on_disconnect(1001); assert(a.state()==State::Motion);
    a.on_disconnect(1002); assert(a.state()==State::FaultLatched);
    assert(a.begin_motion("x",1003,s,true,true)==BeginResult::FaultLatched);
    ControlArbiter b; assert(b.begin_motion("x",1,s,true,true)==BeginResult::Accepted);
    assert(b.accept_frame("x",1,1)==FrameDecision::Accepted);
    assert(!b.finish_motion("x",1,2,MotionResult::Confirmed,bad));
    assert(b.state()==State::FaultLatched);
    std::cout << "control arbiter tests passed\n";
}
