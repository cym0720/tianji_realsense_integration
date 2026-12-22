#include "state.hpp"
#include "FxRtCSDef.h"
#include <arpa/inet.h>
#include <cassert>
#include <cstring>
#include <limits>
#include <vector>
using namespace tianji_passive;
static void put16(std::vector<uint8_t>& p, size_t at, unsigned v) { p[at]=v>>8; p[at+1]=v&255; }
static std::vector<uint8_t> packet() {
    std::vector<uint8_t> p(14+20+8+2+sizeof(DCSS),0);
    put16(p,12,0x800); p[14]=0x45; put16(p,16,p.size()-14); p[23]=17;
    in_addr source; assert(inet_pton(AF_INET,"192.168.1.190",&source)==1); std::memcpy(&p[26],&source.s_addr,4);
    put16(p,36,4730); put16(p,38,8+2+sizeof(DCSS)); p[42]='F';p[43]='X';
    DCSS state; std::memset(&state,0,sizeof(state));
    state.m_Out[0].m_OutFrameSerial=999999; state.m_Out[0].m_TipDI=1;
    state.m_Out[1].m_OutFrameSerial=10; state.m_State[1].m_CurState=3;
    std::memcpy(&p[44],&state,sizeof(state)); return p;
}
int main() {
    in_addr source; assert(inet_pton(AF_INET,"192.168.1.190",&source)==1);
    std::vector<uint8_t> p=packet(); Sample s;
    assert(decode_ethernet(p.data(),p.size(),source.s_addr,s));
    assert(s.arms[0].serial==999999 && s.arms[0].button==1 && s.arms[1].mode==3);
    assert(!decode_ethernet(p.data(),p.size()-1,source.s_addr,s));
    assert(!decode_ethernet(p.data(),p.size(),source.s_addr+1,s));
    p[20]=0x20; assert(!decode_ethernet(p.data(),p.size(),source.s_addr,s));
    p=packet(); p[42]='Z'; assert(!decode_ethernet(p.data(),p.size(),source.s_addr,s));
    p=packet(); put16(p,36,4729); assert(!decode_ethernet(p.data(),p.size(),source.s_addr,s));
    p=packet(); p[44+760+308]=2; assert(!decode_ethernet(p.data(),p.size(),source.s_addr,s));
    p=packet(); DCSS invalid; std::memcpy(&invalid, p.data()+44, sizeof(invalid));
    invalid.m_Out[0].m_FB_Joint_Vel[3] = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(p.data()+44, &invalid, sizeof(invalid));
    assert(!decode_ethernet(p.data(),p.size(),source.s_addr,s));
    ButtonTracker t(1000); ArmSample a={999999,3,0,1,0,0,0.f};
    assert(t.update(a,100)==NONE); // one frame alone cannot establish live feedback
    assert(t.update(a,101)==NONE); // duplicates cannot establish freshness
    a.serial=0; assert(t.update(a,102)==HELD_AT_START); // wrap, but no synthetic press
    assert(t.update(a,900)==NONE); // duplicate cannot extend freshness
    assert(t.expire(1103)==STALE);
    assert(t.update(a,1200)==NONE);
    assert(t.update(a,1201)==NONE); // repeated stale frame cannot recover
    a.serial=1; assert(t.update(a,1202)==HELD_AT_START);
    a.serial=2; a.button=0; assert(t.update(a,1203)==RELEASED);
    a.serial=3; a.button=1; assert(t.update(a,1204)==NONE);
    a.serial=4; assert(t.update(a,1210)==NONE);
    a.serial=5; a.button=0; assert(t.update(a,1211)==NONE); // short pulse ignored
    a.serial=6; a.button=1; assert(t.update(a,1212)==NONE);
    assert(t.update(a,1245)==NONE); // duplicate cannot confirm the press
    a.serial=7; assert(t.update(a,1245)==NONE); // two frames are insufficient
    a.serial=8; assert(t.update(a,1246)==PRESSED);
    a.serial=999998; a.button=0; assert(t.update(a,1203)==NONE); // stale reordered frame
    assert(t.expire(2247)==STALE);
    a.serial=9; a.button=1; assert(t.update(a,2300)==NONE);
    a.serial=10; assert(t.update(a,2301)==HELD_AT_START); // no synthetic press after loss
    ButtonTracker gap(1000); ArmSample b={1,0,0,0,0,0,0.f};
    assert(gap.update(b,0)==NONE);
    b.serial=2; assert(gap.update(b,1)==INITIAL_RELEASED);
    b.serial=3; b.button=1; assert(gap.update(b,2)==NONE);
    b.serial=4; assert(gap.update(b,200)==NONE); // missing interval resets candidate
    b.serial=5; assert(gap.update(b,220)==NONE);
    b.serial=6; assert(gap.update(b,235)==PRESSED);
    return 0;
}
