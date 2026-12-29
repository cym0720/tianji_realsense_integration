#include "control_sdk.hpp"
#include "MarvinSDK.h"
#include <unistd.h>
namespace control {
namespace {
// Vendor header asks for at least 1 ms between SDK API calls. These sleeps
// bound neither scheduling jitter nor end-to-end control latency.
bool spaced(bool result) { usleep(1000); return result; }
}
bool SdkJointOps::clear_batch() { return spaced(OnClearSet()); }
bool SdkJointOps::set_limits(int arm,int vel,int acc) {
    if(arm!=0 && arm!=1) return false;
    return spaced(arm==0 ? OnSetJointLmt_A(vel,acc) : OnSetJointLmt_B(vel,acc));
}
bool SdkJointOps::set_position_mode(int arm) {
    if(arm!=0 && arm!=1) return false;
    return spaced(arm==0 ? OnSetTargetState_A(1) : OnSetTargetState_B(1));
}
bool SdkJointOps::set_joint_degrees(int arm,const double values[7]) {
    if(arm!=0 && arm!=1) return false;
    double copy[7]; for(int i=0;i<7;++i) copy[i]=values[i];
    return spaced(arm==0 ? OnSetJointCmdPos_A(copy) : OnSetJointCmdPos_B(copy));
}
Submit SdkJointOps::submit_batch() {
    const Submit result = submit_write(fence_, [] { return OnSetSend(); });
    if (result != Submit::RejectedBeforeSend) usleep(1000);
    return result;
}
} // namespace control
