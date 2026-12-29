#include "control_arbiter.hpp"
#include <cassert>
#include <iostream>
using namespace control;
static Snapshot safe() { Snapshot s; for (int i=0;i<2;++i) s.arms[i].feedback_fresh=s.arms[i].error_free=s.arms[i].button_released=s.arms[i].state_available=s.arms[i].stationary=true; return s; }
int main() {
    ControlArbiter a; Snapshot s=safe(); Snapshot bad=s; bad.arms[1].feedback_fresh=false;
    assert(a.begin_motion("x",1,bad)==BeginResult::UnsafeSnapshot);
    assert(a.on_button_event()==ButtonDecision::AllowDragProcessing);
    assert(a.state()==State::Drag);
    assert(a.begin_motion("x",1,s)==BeginResult::Busy);
    assert(a.start_drag_handoff());
    assert(a.on_button_event()==ButtonDecision::Busy);
    assert(!a.finish_drag(bad,100));
    assert(a.finish_drag(s,101));
    assert(a.predates_last_handoff(101) && !a.predates_last_handoff(102));
    assert(a.begin_motion("x",1,s)==BeginResult::Accepted);
    assert(a.on_button_event()==ButtonDecision::Busy);
    assert(a.begin_motion("x",1,s)==BeginResult::Duplicate);
    assert(a.begin_motion("y",2,s)==BeginResult::Busy);
    assert(a.accept_frame("x",2,1)==FrameDecision::NotInSession);
    assert(a.accept_frame("x",1,2)==FrameDecision::OutOfOrder);
    assert(a.accept_frame("x",1,1)==FrameDecision::Accepted);
    assert(a.accept_frame("x",1,1)==FrameDecision::OutOfOrder);
    assert(!a.finish_motion("x",1,1,MotionResult::Confirmed,s,200));
    assert(a.finish_motion("x",1,2,MotionResult::Confirmed,s,200));
    assert(a.begin_motion("x",1,s)==BeginResult::Duplicate);
    // Long-running service supports more than 256 distinct connections.
    for (std::uint64_t g=2;g<1002;++g) {
        assert(a.begin_motion("x",g,s)==BeginResult::Accepted);
        assert(a.accept_frame("x",g,1)==FrameDecision::Accepted);
        assert(a.finish_motion("x",g,2,MotionResult::Confirmed,s,200));
    }
    assert(a.begin_motion("x",1002,s)==BeginResult::Accepted);
    a.on_disconnect(1001); assert(a.state()==State::Motion);
    a.on_disconnect(1002); assert(a.state()==State::FaultLatched);
    assert(a.begin_motion("x",1003,s)==BeginResult::FaultLatched);
    ControlArbiter b; assert(b.begin_motion("x",1,s)==BeginResult::Accepted);
    assert(b.accept_frame("x",1,1)==FrameDecision::Accepted);
    assert(!b.finish_motion("x",1,2,MotionResult::Confirmed,bad,200));
    assert(b.state()==State::FaultLatched);
    std::cout << "control arbiter tests passed\n";
}
