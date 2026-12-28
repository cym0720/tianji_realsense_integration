#include "reboot_recovery.hpp"
#include <cassert>
#include <limits>
#include <vector>

using namespace reboot_recovery;
static Arm safe(int serial) { return {serial,0,0,0,0,0.0}; }
static void feed(Gate& gate, int i, bool right_frozen=false) {
    gate.observe(0,safe(999998+i>=1000000 ? i-2 : 999998+i),100+i*100);
    gate.observe(1,safe(right_frozen ? 123 : 400+i),100+i*100);
    gate.tick(100+i*100);
}
int main() {
    for (bool pass : {false,true}) for (bool fenced : {false,true}) {
        unsigned writes=0;
        Gate gate(pass,fenced,MarkerState::PreviousBoot,MarkerState::PreviousBoot,
                  [&](const char*) { ++writes; return true; });
        assert(gate.reason());
        for(int i=0;i<=5;++i) feed(gate,i);
        assert(writes==(pass && fenced ? 2u : 0u));
        assert(bool(gate.reason())==!(pass && fenced));
    }
    for(auto state : {MarkerState::CurrentBoot,MarkerState::Unverified}) {
        Gate gate(true,true,state,MarkerState::PreviousBoot,[](const char*) { assert(false); return false; });
        for(int i=0;i<=8;++i) feed(gate,i);
        assert(gate.reason());
    }
    for (int condition=0; condition<8; ++condition) {
        int writes=0;
        Gate gate(true,true,MarkerState::PreviousBoot,MarkerState::Missing,[&](const char*) { ++writes; return true; });
        for(int i=0;i<5;++i) feed(gate,i);
        Arm right=safe(405);
        if(condition==0) right.mode=1;
        if(condition==1) right.error=6;
        if(condition==2) right.button=1;
        if(condition==3) right.drag=1;
        if(condition==4) right.velocity=1;
        if(condition==5) right.velocity=std::numeric_limits<double>::quiet_NaN();
        if(condition==6) right.serial=404;
        if(condition==7) right.serial=403;
        gate.observe(0,safe(3),600); gate.observe(1,right,600); gate.tick(600);
        assert(writes==0 && gate.reason());
        for(int i=6;i<=12;++i) feed(gate,i);
        assert(writes==1 && !gate.reason());
    }
    Gate frozen(true,true,MarkerState::Missing,MarkerState::PreviousBoot,[](const char*) { assert(false); return true; });
    for(int i=0;i<=15;++i) feed(frozen,i,true);
    assert(frozen.reason());
    Gate gap(true,true,MarkerState::PreviousBoot,MarkerState::Missing,[](const char*) { assert(false); return true; });
    for(int i=0;i<5;++i) feed(gap,i);
    feed(gap,8); assert(gap.reason());
    std::vector<std::string> attempts;
    Gate failure(true,true,MarkerState::PreviousBoot,MarkerState::PreviousBoot,[&](const char* kind) {
        attempts.push_back(kind); return attempts.back()=="drag";
    });
    for(int i=0;i<=12;++i) feed(failure,i);
    assert(failure.reason() && attempts.size()==2 && attempts[0]=="drag" && attempts[1]=="move");
    Gate no_marker(true,false,MarkerState::Missing,MarkerState::Missing,[](const char*) { assert(false); return false; });
    assert(!no_marker.reason());
}
