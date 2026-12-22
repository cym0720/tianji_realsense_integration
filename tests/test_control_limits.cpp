#include "control_limits.hpp"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <unistd.h>
using namespace control;
int main() {
    char path[]="/tmp/tianji_limits_XXXXXX"; int fd=mkstemp(path); assert(fd>=0); close(fd);
    {std::ofstream f(path); for(int a=0;a<2;++a)for(int j=0;j<7;++j) f<<"[R.A"<<a<<".L"<<j<<".BASIC]\nLimitNeg=-170\nLimitPos=170\nVelMax=180\n";}
    JointLimits l={}; std::string error;
    assert(load_controller_limits(path,2,2,l,error));
    assert(std::fabs(l.max_velocity_rad_s[0][0]-0.06283185307)<1e-8);
    {std::ofstream f(path,std::ios::app); f<<"LimitPos=170\n";}
    assert(!load_controller_limits(path,2,2,l,error));
    assert(!load_controller_limits(path,0,2,l,error));
    std::remove(path);
}
