// Read-only temporary probe: controller monotonic receive time and FX frame ID.
#include "state.hpp"
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <net/ethernet.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#include <cstdio>
#include <cstdint>

static uint64_t now_ns() {
    timespec t; clock_gettime(CLOCK_MONOTONIC, &t);
    return uint64_t(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}
int main() {
    // Stream records to a reader; file-oriented buffering delays live joins.
    std::setvbuf(stdout, NULL, _IOLBF, 0);
    in_addr src;
    if (inet_pton(AF_INET, "192.168.1.190", &src) != 1) return 2;
    int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) { std::perror("socket"); return 1; }
    const uint64_t end = now_ns() + 60000000000ULL;
    int last = -1;
    while (now_ns() < end) {
        pollfd p = {fd, POLLIN, 0};
        int ready = poll(&p, 1, 100);
        if (ready < 0) { std::perror("poll"); close(fd); return 1; }
        if (ready == 0) continue;
        unsigned char buf[65536];
        ssize_t n = recv(fd, buf, sizeof(buf), 0);
        const uint64_t stamp = now_ns();
        if (n < 0) { std::perror("recv"); close(fd); return 1; }
        tianji_passive::Sample sample;
        if (!tianji_passive::decode_ethernet(buf, size_t(n), src.s_addr, sample)) continue;
        const int seq = sample.arms[0].serial;
        if (seq == last) continue;
        last = seq;
        std::printf("%d %llu\n", seq, static_cast<unsigned long long>(stamp));
    }
    close(fd);
    return std::ferror(stdout) ? 1 : 0;
}
