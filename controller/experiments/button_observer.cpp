// Passive observation only: no SDK connection and no control datagrams.
#include "state.hpp"
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <poll.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
volatile sig_atomic_t done = 0;
void stop(int) { done = 1; }
uint64_t ms(clockid_t clock) { timespec t; clock_gettime(clock, &t); return uint64_t(t.tv_sec) * 1000 + t.tv_nsec / 1000000; }
const char* label(tianji_passive::Event e) {
    switch (e) {
    case tianji_passive::INITIAL_RELEASED: return "initial_released";
    case tianji_passive::HELD_AT_START: return "held_on_start_or_recovery";
    case tianji_passive::PRESSED: return "press_request";
    case tianji_passive::RELEASED: return "released";
    case tianji_passive::STALE: return "unknown_stale";
    default: return "none";
    }
}
void emit(int arm, tianji_passive::Event event, uint64_t now) {
    if (event != tianji_passive::NONE) {
        std::printf("monotonic_ms=%llu arm=%s event=%s\n", static_cast<unsigned long long>(now), arm == 0 ? "left/A" : "right/B", label(event));
        std::fflush(stdout);
    }
}
bool number(const char* s, long low, long high, long& result) {
    errno=0; char* end=NULL; long n=std::strtol(s,&end,10);
    if (errno || !s[0] || !end || *end || n<low || n>high) return false;
    result=n; return true;
}
}
int main(int argc, char** argv) {
    const char* source="192.168.1.190"; const char* iface="any";
    long stale_ms=1000, duration_s=0;
    for (int i=1;i<argc;++i) {
        if (!std::strcmp(argv[i],"--source") && i+1<argc) source=argv[++i];
        else if (!std::strcmp(argv[i],"--interface") && i+1<argc) iface=argv[++i];
        else if (!std::strcmp(argv[i],"--stale-ms") && i+1<argc) { if (!number(argv[++i],50,60000,stale_ms)) return 2; }
        else if (!std::strcmp(argv[i],"--duration") && i+1<argc) { if (!number(argv[++i],1,86400,duration_s)) return 2; }
        else if (!std::strcmp(argv[i],"--help")) {
            std::puts("Usage: button_observer [--source IPv4] [--interface any|NAME] [--stale-ms N] [--duration S]"); return 0;
        } else { std::fprintf(stderr,"Invalid argument; use --help\n"); return 2; }
    }
    in_addr source_addr;
    if (inet_pton(AF_INET,source,&source_addr)!=1) { std::fprintf(stderr,"Invalid source IPv4\n"); return 2; }
    const uint32_t endian=1;
    if (*reinterpret_cast<const uint8_t*>(&endian)!=1) { std::fprintf(stderr,"Unsupported byte order\n"); return 2; }
    int fd=socket(AF_PACKET,SOCK_RAW,htons(ETH_P_ALL));
    if (fd<0) { std::perror("socket (requires CAP_NET_RAW)"); return 1; }
    sockaddr_ll addr; std::memset(&addr,0,sizeof(addr)); addr.sll_family=AF_PACKET; addr.sll_protocol=htons(ETH_P_ALL);
    if (std::strcmp(iface,"any")!=0) { addr.sll_ifindex=if_nametoindex(iface); if (!addr.sll_ifindex) { std::fprintf(stderr,"Unknown interface\n"); close(fd); return 2; } }
    if (bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))<0) { std::perror("bind");close(fd);return 1; }
    int enabled=1;
    if (setsockopt(fd,SOL_SOCKET,SO_TIMESTAMPNS,&enabled,sizeof(enabled))<0) { std::perror("SO_TIMESTAMPNS");close(fd);return 1; }
    ::signal(SIGINT,stop); ::signal(SIGTERM,stop);
    std::printf("observing source=%s interface=%s stale_ms=%ld; no control commands\n",source,iface,stale_ms); std::fflush(stdout);
    tianji_passive::ButtonTracker trackers[2] = {tianji_passive::ButtonTracker(stale_ms),tianji_passive::ButtonTracker(stale_ms)};
    const uint64_t start=ms(CLOCK_MONOTONIC);
    // Explicitly report unknown at startup; lack of traffic is not a release.
    std::printf("monotonic_ms=%llu arm=both event=unknown_initial\n",static_cast<unsigned long long>(start)); std::fflush(stdout);
    while (!done) {
        uint64_t now=ms(CLOCK_MONOTONIC);
        if (duration_s && now-start >= uint64_t(duration_s)*1000) break;
        for (int i=0;i<2;++i) emit(i,trackers[i].expire(now),now);
        pollfd pfd={fd,POLLIN,0}; int rc=poll(&pfd,1,100);
        if (rc<0) { if (errno==EINTR) continue; std::perror("poll"); close(fd); return 1; }
        if (rc==0) continue;
        if (!(pfd.revents & POLLIN)) { std::fprintf(stderr,"packet socket error\n"); close(fd); return 1; }
        uint8_t bytes[65536]; char ancillary[CMSG_SPACE(sizeof(timespec))];
        iovec iov={bytes,sizeof(bytes)}; msghdr msg; std::memset(&msg,0,sizeof(msg));
        msg.msg_iov=&iov; msg.msg_iovlen=1; msg.msg_control=ancillary; msg.msg_controllen=sizeof(ancillary);
        ssize_t count=recvmsg(fd,&msg,0);
        if (count<0) { if (errno==EINTR) continue; std::perror("recvmsg");close(fd);return 1; }
        if (msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) continue;
        bool has_timestamp=false; uint64_t packet_ms=0;
        for (cmsghdr* c=CMSG_FIRSTHDR(&msg);c;c=CMSG_NXTHDR(&msg,c)) {
            if (c->cmsg_level==SOL_SOCKET && c->cmsg_type==SCM_TIMESTAMPNS && c->cmsg_len>=CMSG_LEN(sizeof(timespec))) {
                timespec t; std::memcpy(&t,CMSG_DATA(c),sizeof(t));
                if (t.tv_sec>=0 && t.tv_nsec>=0 && t.tv_nsec<1000000000) { packet_ms=uint64_t(t.tv_sec)*1000+t.tv_nsec/1000000; has_timestamp=true; }
            }
        }
        const uint64_t realtime=ms(CLOCK_REALTIME);
        // Kernel receive timestamps discard stale buffered data; realtime jumps yield unknown.
        if (!has_timestamp || packet_ms>realtime || realtime-packet_ms>uint64_t(stale_ms)) continue;
        tianji_passive::Sample sample;
        if (!tianji_passive::decode_ethernet(bytes,static_cast<std::size_t>(count),source_addr.s_addr,sample)) continue;
        now=ms(CLOCK_MONOTONIC);
        for (int i=0;i<2;++i) { emit(i,trackers[i].expire(now),now); emit(i,trackers[i].update(sample.arms[i],now),now); }
    }
    close(fd);
    std::puts("observer stopped; no mode command sent");
    return 0;
}
