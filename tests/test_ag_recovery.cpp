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
static bool drop_write_reply = false, drop_read_reply = false;
static unsigned home_writes[2] = {};
static unsigned short initialization[2] = {1,0};
static unsigned reads[2] = {}, writes[2] = {};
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
        ++reads[arm];
        if (drop_read_reply) return true;
        unsigned count=(unsigned(data[4])<<8)|data[5]; assert(count>=1 && count<=3);
        std::vector<unsigned char> reply; reply.push_back(1); reply.push_back(3); reply.push_back(2*count);
        const unsigned short values[3]={initialization[arm],1,position_raw[arm]};
        for(unsigned i=0;i<count;++i){ reply.push_back(values[i]>>8);reply.push_back(values[i]&255); }
        const unsigned short crc=crc16(reply.data(),reply.size());reply.push_back(crc&255);reply.push_back(crc>>8);
        responses[arm]=reply;
    } else {
        assert(data[1]==6 && data[2]==1);
        if (data[3]==0) {
            assert(data[4]==0 && data[5]==1);
            ++home_writes[arm];
            if (!drop_write_reply) responses[arm]=std::vector<unsigned char>(data,data+8);
            return true;
        }
        assert(data[3]==3);
        ++writes[arm];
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
    bool live = true;
    const control::WriteFence fence = [&](const control::SdkWrite& write) {
        if (!live) return control::Submit::RejectedBeforeSend;
        return write() ? control::Submit::Accepted : control::Submit::OutcomeUnknown;
    };
    assert(!g.request_position(950,now,fence));
    for(;now<6000 && g.state()!=AgRecovery::READY;now+=10)g.tick(now);
    assert(g.state()==AgRecovery::READY);
    // A full three-register read produces fresh position before commands are allowed.
    for(;now<8000 && !g.received_ms();now+=10)g.tick(now);
    assert(g.received_ms() && !g.request_position(950,now));
    assert(g.request_position(950,now,fence));
    live = false;
    g.tick(now);
    assert(g.take_position_result()==AgRecovery::POSITION_NOT_SENT);
    assert(writes[0]==0 && access(move_marker.c_str(),F_OK)!=0);
    live = true;
    assert(g.request_position(950,now,fence));
    assert(!g.request_position(900,now,fence));
    for(int n=0;n<200 && g.position_result()!=AgRecovery::POSITION_ACK;++n,now+=10)g.tick(now);
    assert(g.take_position_result()==AgRecovery::POSITION_ACK && position_raw[0]==950);
    assert(access(move_marker.c_str(),F_OK)!=0);
    for(int n=0;n<200 && g.position()!=950;++n,now+=10)g.tick(now);
    assert(g.position()==950);
    drop_write_reply=true;
    assert(g.request_position(1000,now,fence));
    for(int n=0;n<250 && g.position_result()!=AgRecovery::POSITION_UNKNOWN;++n,now+=10)g.tick(now);
    assert(g.position_result()==AgRecovery::POSITION_UNKNOWN && g.state()==AgRecovery::FAULT);
    assert(access(move_marker.c_str(),F_OK)==0);
    AgRecovery restarted('A',log,marker);assert(restarted.state()==AgRecovery::FAULT);
    unlink(move_marker.c_str());
    assert(writes[0]==2); // confirmed write + one uncertain write, never resent
    const std::string right_marker = std::string(marker) + ".right";
    AgRecovery uninitialized('B',log,right_marker);
    for(std::uint64_t t=1; t<10000; t+=10) uninitialized.tick(t);
    assert(uninitialized.state()==AgRecovery::VERIFYING && reads[1]>=3 && writes[1]==0);
    assert(access(right_marker.c_str(),F_OK)!=0);
    const auto diagnostics = log.str();
    assert(diagnostics.find("gripper=B read_seq=1 sdk_accepted=1 reply_valid=1 elapsed_ms=10 detail=reply_valid registers=0,") != std::string::npos);
    assert(diagnostics.find("gripper=A read_seq=1 sdk_accepted=1 reply_valid=1 elapsed_ms=10 detail=reply_valid registers=1,") != std::string::npos);
    const auto run = [&](AgRecovery& device, unsigned first, unsigned last) {
        for (unsigned t=first; t<last; t+=10) device.tick(t, fence);
    };
    const std::string home = std::string(marker) + ".home";
    const std::string boot = home + ".boot";
    initialization[1]=2;
    drop_write_reply=false;
    AgRecovery auto_home('B',log,home,boot);
    run(auto_home,1,5001);
    assert(home_writes[1]==0 && auto_home.state()==AgRecovery::VERIFYING);
    initialization[1]=0;
    live=false;
    run(auto_home,5001,9001);
    assert(home_writes[1]==0 && access(boot.c_str(),F_OK)!=0);
    live=true;
    run(auto_home,9001,12001);
    assert(home_writes[1]==1 && auto_home.home_active() && !auto_home.received_ms());
    initialization[1]=1;
    run(auto_home,12001,16001);
    assert(auto_home.state()==AgRecovery::READY && auto_home.received_ms() && !auto_home.home_active());
    assert(access(home.c_str(),F_OK)!=0 && access(boot.c_str(),F_OK)==0);
    initialization[1]=0;
    AgRecovery restarted_home('B',log,home,boot);
    run(restarted_home,1,10001);
    assert(home_writes[1]==1 && restarted_home.state()==AgRecovery::VERIFYING);
    unlink(boot.c_str());
    AgRecovery no_reply('B',log,home,boot);
    drop_read_reply=true;
    run(no_reply,1,9001);
    assert(home_writes[1]==1 && access(boot.c_str(),F_OK)!=0);
    drop_read_reply=false;
    drop_write_reply=true;
    run(no_reply,9001,18001);
    assert(home_writes[1]==2 && no_reply.home_uncertain() && access(home.c_str(),F_OK)==0);
    AgRecovery no_ack_restart('B',log,home,boot);
    run(no_ack_restart,1,10001);
    assert(home_writes[1]==2 && no_ack_restart.state()==AgRecovery::FAULT);
    unlink(home.c_str()); unlink(boot.c_str());
    drop_write_reply=false;
    AgRecovery never_ready('B',log,home,boot);
    run(never_ready,1,25001);
    assert(home_writes[1]==3 && never_ready.home_uncertain() && access(home.c_str(),F_OK)==0);
    unlink(home.c_str()); unlink(boot.c_str());
    initialization[1]=1;
    AgRecovery already_ready('B',log,home,boot);
    run(already_ready,1,8001);
    assert(home_writes[1]==3 && already_ready.state()==AgRecovery::READY && access(boot.c_str(),F_OK)!=0);
}
