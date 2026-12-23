#include "ag_recovery.hpp"
#include "MarvinSDK.h"
#include <cassert>
#include <cstring>
#include <sstream>
#include <string>
#include <vector>
#include <unistd.h>

static std::vector<unsigned char> responses[2];
static unsigned short position_raw[2] = {1000,1000};
static bool drop_write_reply = false;
static unsigned short crc16(const unsigned char* data, unsigned n) {
    unsigned short crc=0xffff;
    for(unsigned i=0;i<n;++i) { crc^=data[i]; for(int b=0;b<8;++b) crc=(crc&1)?(crc>>1)^0xa001:crc>>1; }
    return crc;
}
static long receive(int arm,unsigned char* data,long* channel) {
    *channel=2; const long n=static_cast<long>(responses[arm].size());
    for(long i=0;i<n;++i)data[i]=responses[arm][i]; responses[arm].clear(); return n;
}
static bool send(int arm,unsigned char* data,long length,long channel) {
    assert(length==8 && channel==2 && responses[arm].empty());
    if(data[1]==3) {
        unsigned count=(unsigned(data[4])<<8)|data[5]; assert(count>=1 && count<=3);
        std::vector<unsigned char> reply; reply.push_back(1); reply.push_back(3); reply.push_back(2*count);
        const unsigned short values[3]={1,1,position_raw[arm]};
        for(unsigned i=0;i<count;++i){ reply.push_back(values[i]>>8);reply.push_back(values[i]&255); }
        const unsigned short crc=crc16(reply.data(),reply.size());reply.push_back(crc&255);reply.push_back(crc>>8);
        responses[arm]=reply;
    } else {
        assert(data[1]==6 && data[2]==1 && data[3]==3);
        position_raw[arm]=(unsigned(data[4])<<8)|data[5];
        if(!drop_write_reply)responses[arm]=std::vector<unsigned char>(data,data+8);
    }
    return true;
}
extern "C" {
long OnGetChDataA(unsigned char* d,long* c){return receive(0,d,c);}
long OnGetChDataB(unsigned char* d,long* c){return receive(1,d,c);}
bool OnSetChDataA(unsigned char* d,long n,long c){return send(0,d,n,c);}
bool OnSetChDataB(unsigned char* d,long n,long c){return send(1,d,n,c);}
}
int main() {
    std::ostringstream log;char marker[]="/tmp/ag_recovery_test_XXXXXX";
    int fd=mkstemp(marker);assert(fd>=0);close(fd);unlink(marker);
    std::string move_marker=std::string(marker)+".position";
    AgRecovery g('A',log,marker);std::uint64_t now=1;
    assert(!g.request_position(950,now));
    for(;now<6000 && g.state()!=AgRecovery::READY;now+=10)g.tick(now);
    assert(g.state()==AgRecovery::READY);
    // A full three-register read produces fresh position before commands are allowed.
    for(;now<8000 && !g.received_ms();now+=10)g.tick(now);
    assert(g.received_ms() && g.request_position(950,now));
    assert(!g.request_position(900,now));
    for(int n=0;n<200 && g.position_result()!=AgRecovery::POSITION_ACK;++n,now+=10)g.tick(now);
    assert(g.take_position_result()==AgRecovery::POSITION_ACK && position_raw[0]==950);
    assert(access(move_marker.c_str(),F_OK)!=0);
    for(int n=0;n<200 && g.position()!=950;++n,now+=10)g.tick(now);
    assert(g.position()==950);
    drop_write_reply=true;
    assert(g.request_position(1000,now));
    for(int n=0;n<250 && g.position_result()!=AgRecovery::POSITION_UNKNOWN;++n,now+=10)g.tick(now);
    assert(g.position_result()==AgRecovery::POSITION_UNKNOWN && g.state()==AgRecovery::FAULT);
    assert(access(move_marker.c_str(),F_OK)==0);
    AgRecovery restarted('A',log,marker);assert(restarted.state()==AgRecovery::FAULT);
    unlink(move_marker.c_str());
}
