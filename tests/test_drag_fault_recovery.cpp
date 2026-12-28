#include "drag_fault_recovery.hpp"
#include <cassert>
using namespace drag_svc;
int main() {
    RecoveryObservation a[2];
    for (int i=0;i<2;++i) { a[i].fresh=a[i].advancing=a[i].button_released=a[i].stationary=a[i].queue_drained=true; a[i].mode=0; a[i].error=0; }
    a[0].mode=100; a[0].error=6;
    DragFaultRecovery r; r.begin(0,true,true);
    for (int i=0;i<5;++i) { a[0].serial=a[1].serial=i; r.observe(100+i*125,a); }
    assert(r.state()==DragFaultRecovery::READY_TO_RESET);
    assert(r.reset_sent(true,700));
    a[0].mode=0; a[0].error=0;
    for (int i=0;i<5;++i) { a[0].serial=a[1].serial=10+i; r.observe(800+i*125,a); }
    assert(r.state()==DragFaultRecovery::RECOVERED);
    r.begin(0,true,true); a[0].mode=100; a[0].error=6; a[1].button_released=false;
    for (int i=0;i<10;++i) r.observe(100+i*125,a);
    assert(r.state()==DragFaultRecovery::OBSERVING);
    r.begin(0,true,false); assert(r.state()==DragFaultRecovery::BLOCKED);
    r.begin(0,true,true); a[1].button_released=true; a[0].error=2;
    for (int i=0;i<10;++i) r.observe(100+i*125,a);
    assert(r.state()==DragFaultRecovery::OBSERVING);
}
