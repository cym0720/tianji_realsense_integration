#include "control_executor.hpp"
#include <cassert>
#include <cmath>
using namespace control;
struct Sdk:JointSdk {
    int sends=0,sets=0; bool result=true; double degrees[2][7]={};
    bool clear_batch(){return result;} bool set_limits(int,int,int){return result;}
    bool set_position_mode(int){return result;}
    bool set_joint_degrees(int a,const double v[7]){++sets; for(int j=0;j<7;++j)degrees[a][j]=v[j]; return result;}
    bool send_batch(){++sends;return result;}
};
int main() {
    JointLimits lim={}; lim.speed_percent=2; lim.acceleration_percent=2;
    for(int a=0;a<2;++a)for(int j=0;j<7;++j){lim.lower_rad[a][j]=-3;lim.upper_rad[a][j]=3;lim.max_velocity_rad_s[a][j]=1;}
    Sdk sdk; ControlExecutor e(sdk,lim); assert(e.valid());
    double origin[2][7]={}, target[2][7]={}; assert(e.initialise(origin,100));
    target[0][0]=0.2; TargetViolation detail;
    assert(!e.validate(target,200,&detail));
    assert(detail.reason==TargetViolation::VELOCITY && detail.arm==0 && detail.joint==0 && detail.elapsed_ms==100);
    assert(std::fabs(detail.velocity_rad_s-2.0)<1e-9 && sdk.sends==0);
    assert(e.validate(target,301)); assert(e.send(target,301)==Submit::Accepted);
    assert(std::fabs(sdk.degrees[0][0]-11.4591559026)<1e-8);
    assert(!e.validate(target,301)); target[1][6]=4; assert(!e.validate(target,1000));
    target[1][6]=0; target[0][0]=NAN; assert(!e.validate(target,1000));
    lim.max_velocity_rad_s[0][0]=0; ControlExecutor invalid(sdk,lim); assert(!invalid.valid());
}
