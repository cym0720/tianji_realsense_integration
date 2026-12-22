// Experimental passive packet observer; no SDK connection or transmitted packets.
#include "FxRtCSDef.h"
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#include <ctime>
#include <cstdio>
#include <cstring>
#include <cstdint>

int main() {
    setvbuf(stdout, NULL, _IONBF, 0);
    int fd=socket(AF_PACKET,SOCK_RAW,htons(ETH_P_ALL));
    if (fd<0) {perror("socket");return 1;}
    sockaddr_ll addr; std::memset(&addr,0,sizeof(addr)); addr.sll_family=AF_PACKET; addr.sll_protocol=htons(ETH_P_ALL); addr.sll_ifindex=0;
    if (bind(fd,(sockaddr*)&addr,sizeof(addr))<0) {perror("bind all interfaces");close(fd);return 1;}
    timeval tv={1,0}; setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&tv,sizeof(tv));
    unsigned char pkt[65536]; int prev[2]={-1,-1}, first[2]={-1,-1}; bool changed[2]={false,false}; int count=0;
    timespec start,now; clock_gettime(CLOCK_MONOTONIC,&start);
    std::printf("LISTENING passive only on all interfaces for 120 seconds\n");
    for (;;) {
        clock_gettime(CLOCK_MONOTONIC,&now); if (now.tv_sec-start.tv_sec>=120) break;
        ssize_t n=recv(fd,pkt,sizeof(pkt),0); if (n<0) continue;
        if (n<42 || pkt[12]!=0x08 || pkt[13]!=0x00) continue;
        const size_t ip=14; unsigned ihl=(pkt[ip]&15)*4;
        if ((pkt[ip]>>4)!=4 || ihl<20 || pkt[ip+9]!=17 || n<(ssize_t)(ip+ihl+8)) continue;
        const size_t u=ip+ihl; unsigned dst=(pkt[u+2]<<8)|pkt[u+3]; unsigned len=(pkt[u+4]<<8)|pkt[u+5];
        size_t off=u+8; if (dst!=4730 || len!=sizeof(DCSS)+10 || n<(ssize_t)(off+sizeof(DCSS)+2) || pkt[off]!='F' || pkt[off+1]!='X') continue;
        DCSS d; std::memcpy(&d,pkt+off+2,sizeof(d)); ++count;
        for (int i=0;i<2;i++) {
            int serial=d.m_Out[i].m_OutFrameSerial, button=d.m_Out[i].m_TipDI;
            if (first[i]<0) first[i]=serial; else if (serial!=first[i]) changed[i]=true;
            if (button!=prev[i]) {
                std::printf("elapsed=%ld arm=%c button=%d serial=%d mode=%d error=%d src=%u.%u.%u.%u dst=%u.%u.%u.%u\n",(long)(now.tv_sec-start.tv_sec),'A'+i,button,serial,d.m_State[i].m_CurState,d.m_State[i].m_ERRCode,pkt[ip+12],pkt[ip+13],pkt[ip+14],pkt[ip+15],pkt[ip+16],pkt[ip+17],pkt[ip+18],pkt[ip+19]);
                prev[i]=button;
            }
        }
    }
    close(fd); std::printf("frames=%d advanced_A=%d advanced_B=%d\n",count,changed[0],changed[1]); return count && changed[0] && changed[1] ? 0:2;
}
