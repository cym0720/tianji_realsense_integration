// Field utility: watch the live FX/DCSS stream the drag service sees and
// simulate fingertip button presses without touching the robot.
//
//   button_sim state [seconds]
//   button_sim press left|right|both [hold_ms]
//
// press copies the newest real status frame and republishes it over local
// UDP with the frame serial running ahead of the real stream (lead 800,
// i.e. 800 ms at the controller's 1 kHz frame rate). The service tracker
// then sees our press edges while real frames fall behind and are ignored
// as stale; after the hold, an explicit button-0 stream delivers the
// release edge with no feedback gap. Nothing here talks to the SDK; the
// arms are untouched.
#include "FxRtCSDef.h"
#include "state.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <linux/if_ether.h>
#include <linux/if_packet.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {
static_assert(sizeof(DCSS) == 1428, "DCSS layout mismatch");
const int32_t SERIAL_MODULUS = 1000000;
// Generous enough to survive scheduler stalls on the controller while
// still landing inside stale_ms (1000) after the hold ends, so the
// release edge arrives as a normal edge and never as a stale gap.
const int32_t SERIAL_LEAD = 800;
const std::size_t OFF_SERIAL[2] = {
    offsetof(DCSS, m_Out[0].m_OutFrameSerial),
    offsetof(DCSS, m_Out[1].m_OutFrameSerial),
};
const std::size_t OFF_BUTTON[2] = {
    offsetof(DCSS, m_Out[0].m_TipDI),
    offsetof(DCSS, m_Out[1].m_TipDI),
};

uint64_t now_ms() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000u + ts.tv_nsec / 1000000u;
}

int open_sniffer() {
    const int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) {
        std::perror("socket (requires CAP_NET_RAW)");
        return -1;
    }
    sockaddr_ll addr;
    std::memset(&addr, 0, sizeof(addr));
    addr.sll_family = AF_PACKET;
    addr.sll_protocol = htons(ETH_P_ALL);
    addr.sll_ifindex = static_cast<int>(if_nametoindex("lo"));
    if (!addr.sll_ifindex ||
        bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::perror("bind lo");
        close(fd);
        return -1;
    }
    timeval tv = {0, 200000};  // recv timeout keeps the loops responsive
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    return fd;
}

// Offset of the FX/DCSS body inside an Ethernet frame, or -1 when the
// frame is not a controller status datagram on UDP 4730.
long dcss_offset(const uint8_t* b, std::size_t n) {
    if (n < 14 + 20 + 8 + 2 + sizeof(DCSS)) return -1;
    if (b[12] != 0x08 || b[13] != 0x00) return -1;
    const std::size_t ip = 14;
    if ((b[ip] >> 4) != 4 || b[ip + 9] != 17) return -1;
    const std::size_t ihl = (b[ip] & 15) * 4;
    if (ihl < 20 || n < ip + ihl + 8 + 2 + sizeof(DCSS)) return -1;
    const std::size_t udp = ip + ihl;
    if (b[udp + 2] != 0x12 || b[udp + 3] != 0x7a) return -1;  // UDP 4730
    const std::size_t data = udp + 8;
    if (b[data] != 'F' || b[data + 1] != 'X') return -1;
    return static_cast<long>(data + 2);
}

int run_state(int fd, int seconds) {
    const uint32_t source = inet_addr("192.168.1.190");
    uint8_t buf[65536];
    int32_t printed[2] = {-1, -1};
    const uint64_t deadline =
        now_ms() + static_cast<uint64_t>(seconds) * 1000u;
    while (now_ms() < deadline) {
        const ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            std::perror("recv");
            return 1;
        }
        tianji_passive::Sample s;
        if (!tianji_passive::decode_ethernet(buf, static_cast<std::size_t>(n),
                                             source, s))
            continue;
        for (int i = 0; i < 2; ++i) {
            const tianji_passive::ArmSample& a = s.arms[i];
            if (a.serial == printed[i]) continue;
            if (printed[i] >= 0 &&
                (a.serial - printed[i] + SERIAL_MODULUS) % SERIAL_MODULUS < 500)
                continue;
            std::printf("arm%d state=%d err=%d serial=%d button=%d imp=%d "
                        "drag=%d velmax=%.4f\n",
                        i, a.mode, a.error, a.serial, a.button, a.imp, a.drag,
                        a.vel_max);
            printed[i] = a.serial;
        }
        std::fflush(stdout);
    }
    return 0;
}

int run_press(int fd, int which, unsigned hold_ms) {
    const uint32_t source = inet_addr("192.168.1.190");
    const int udp = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp < 0) {
        std::perror("socket");
        return 1;
    }
    const int yes = 1;
    if (setsockopt(udp, SOL_SOCKET, SO_BROADCAST, &yes, sizeof(yes)) < 0) {
        std::perror("SO_BROADCAST");
        close(udp);
        return 1;
    }
    // The live stream loops back on lo (src=dst=our address). Send to
    // the br0 broadcast instead: our frames leave on br0, the lo
    // sniffer only ever sees real frames, and the service (interface
    // any) receives both. Broadcast also draws no ICMP unreachable.
    sockaddr_in dst;
    std::memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(4730);
    dst.sin_addr.s_addr = inet_addr("192.168.1.255");
    sockaddr_in local;
    std::memset(&local, 0, sizeof(local));
    local.sin_family = AF_INET;
    local.sin_addr.s_addr = source;
    if (bind(udp, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0) {
        std::perror("bind source");
        close(udp);
        return 1;
    }

    uint8_t out[2 + sizeof(DCSS)];
    out[0] = 'F';
    out[1] = 'X';
    uint8_t buf[65536];
    int32_t next_serial[2] = {-1, -1};
    int sent_hold = 0;
    int sent_release = 0;
    int failed = 0;

    // Phase 1: hold. Republish at a fixed ~1 ms cadence with our serial
    // running SERIAL_LEAD ahead of the live stream. Sending is
    // time-driven, not sniff-driven: if the live stream pauses (or the
    // sniffer is starved of CPU), our serial must keep advancing — the
    // service's drag monitor treats a frozen serial as a dead feed and
    // latches the session. Sniffing only refreshes the payload base and
    // the lead reference; on a stale base the monotonic guard keeps our
    // stream moving forward.
    const uint64_t hold_end = now_ms() + hold_ms;
    int32_t last_real[2] = {-1, -1};
    bool have_base = false;
    while (!have_base) {
        if (now_ms() >= hold_end) break;
        const ssize_t n = recv(fd, buf, sizeof(buf), 0);
        if (n < 0) {
            if (errno == EAGAIN || errno == EINTR) continue;
            std::perror("recv");
            break;
        }
        const long off = dcss_offset(buf, static_cast<std::size_t>(n));
        if (off < 0) continue;
        tianji_passive::Sample s;
        if (!tianji_passive::decode_ethernet(buf, static_cast<std::size_t>(n),
                                             source, s))
            continue;
        std::memcpy(out + 2, buf + off, sizeof(DCSS));
        for (int i = 0; i < 2; ++i) {
            last_real[i] = s.arms[i].serial;
            const int32_t lead = (last_real[i] + SERIAL_LEAD) % SERIAL_MODULUS;
            std::memcpy(out + 2 + OFF_SERIAL[i], &lead, sizeof(lead));
            next_serial[i] = lead;
        }
        have_base = true;
    }
    while (have_base && now_ms() < hold_end) {
        // Drain anything newer the sniffer has (non-blocking) so the
        // payload tracks live state and the lead tracks live serials.
        for (;;) {
            pollfd p = {fd, POLLIN, 0};
            if (poll(&p, 1, 0) <= 0 || !(p.revents & POLLIN)) break;
            const ssize_t n = recv(fd, buf, sizeof(buf), 0);
            if (n <= 0) break;
            const long off = dcss_offset(buf, static_cast<std::size_t>(n));
            if (off < 0) continue;
            tianji_passive::Sample s;
            if (!tianji_passive::decode_ethernet(buf,
                                                 static_cast<std::size_t>(n),
                                                 source, s))
                continue;
            std::memcpy(out + 2, buf + off, sizeof(DCSS));
            for (int i = 0; i < 2; ++i) last_real[i] = s.arms[i].serial;
        }
        for (int i = 0; i < 2; ++i) {
            int32_t lead = (last_real[i] + SERIAL_LEAD) % SERIAL_MODULUS;
            // A stale live stream must never move our stream backwards.
            if ((lead - next_serial[i] + SERIAL_MODULUS) % SERIAL_MODULUS >
                SERIAL_MODULUS / 2)
                lead = (next_serial[i] + 1) % SERIAL_MODULUS;
            std::memcpy(out + 2 + OFF_SERIAL[i], &lead, sizeof(lead));
            next_serial[i] = lead;
        }
        out[2 + OFF_BUTTON[0]] = (which != 1) ? 1 : 0;
        out[2 + OFF_BUTTON[1]] = (which != 0) ? 1 : 0;
        if (sendto(udp, out, sizeof(out), 0,
                   reinterpret_cast<sockaddr*>(&dst), sizeof(dst)) < 0)
            ++failed;
        ++sent_hold;
        usleep(1000);
    }
    if (sent_hold == 0 || next_serial[0] < 0 || next_serial[1] < 0) {
        std::printf("press %s: no live frame to hold against; nothing sent\n",
                    which == 0 ? "left" : which == 1 ? "right" : "both");
        close(udp);
        return 1;
    }

    // Phase 2: explicit release. Keep the serial advancing with button 0
    // so the tracker sees a clean release edge immediately instead of
    // waiting out a feedback gap (which would look like a stale stream).
    const uint64_t release_end = now_ms() + hold_ms;
    while (now_ms() < release_end) {
        for (int i = 0; i < 2; ++i) {
            const int32_t next = (next_serial[i] + 1) % SERIAL_MODULUS;
            std::memcpy(out + 2 + OFF_SERIAL[i], &next, sizeof(next));
            next_serial[i] = next;
        }
        out[2 + OFF_BUTTON[0]] = 0;
        out[2 + OFF_BUTTON[1]] = 0;
        if (sendto(udp, out, sizeof(out), 0,
                   reinterpret_cast<sockaddr*>(&dst), sizeof(dst)) < 0)
            ++failed;
        ++sent_release;
        usleep(1000);
    }
    std::printf("press %s: %d hold + %d release frames over %u ms each "
                "(serial lead %d, %d send errors)\n",
                which == 0 ? "left" : which == 1 ? "right" : "both", sent_hold,
                sent_release, hold_ms, SERIAL_LEAD, failed);
 close(udp);
 return 0;
}
}  // namespace

int main(int argc, char** argv) {
    if (argc >= 2 && !std::strcmp(argv[1], "state")) {
        int seconds = 10;
        if (argc >= 3) seconds = std::atoi(argv[2]);
        if (seconds < 1 || seconds > 3600) {
            std::fprintf(stderr, "usage: button_sim state [1..3600]\n");
            return 2;
        }
        const int fd = open_sniffer();
        if (fd < 0) return 1;
        const int rc = run_state(fd, seconds);
        close(fd);
        return rc;
    }
    if (argc >= 3 && !std::strcmp(argv[1], "press")) {
        int which;
        if (!std::strcmp(argv[2], "left"))
            which = 0;
        else if (!std::strcmp(argv[2], "right"))
            which = 1;
        else if (!std::strcmp(argv[2], "both"))
            which = 2;
        else {
            std::fprintf(stderr,
                         "usage: button_sim press left|right|both [hold_ms]\n");
            return 2;
        }
        unsigned hold = 1500;
        if (argc >= 4) {
            char* end = 0;
            const unsigned long v = std::strtoul(argv[3], &end, 10);
            if (!end || *end || v < 100 || v > 60000) {
                std::fprintf(stderr, "hold_ms must be 100..60000\n");
                return 2;
            }
            hold = static_cast<unsigned>(v);
        }
        const int fd = open_sniffer();
        if (fd < 0) return 1;
        const int rc = run_press(fd, which, hold);
        close(fd);
        return rc;
    }
    std::fprintf(stderr,
                 "usage: button_sim state [seconds]\n"
                 "       button_sim press left|right|both [hold_ms]\n");
    return 2;
}
