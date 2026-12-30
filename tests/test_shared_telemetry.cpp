// Production SharedTelemetry + StatusServer; replace only SDK read/bus symbols.
#define main status_server_test_main
#include "test_status_server.cpp"
#undef main
#include "shared_telemetry.hpp"
#include "schedule_trace.hpp"
#include "MarvinSDK.h"
#include <iostream>
#include <limits>
#include <sstream>

static DCSS feedback = {};
static bool available = true;
bool OnGetBuf(DCSS* out) { if (!available) return false; *out = feedback; return true; }
extern "C" {
long OnGetChDataA(unsigned char*, long*) { assert(false); return 0; }
long OnGetChDataB(unsigned char*, long*) { assert(false); return 0; }
bool OnSetChDataA(unsigned char*, long, long) { assert(false); return false; }
bool OnSetChDataB(unsigned char*, long, long) { assert(false); return false; }
}

static void run_rate_probe() {
    control::ScheduleTrace trace(16000);
    std::ostringstream log;
    AgRecovery left('A', log, ""), right('B', log, "");
    SharedTelemetry service("127.0.0.1", 0, left, right);
    service.set_trace(&trace);
    service.start();
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    const timeval timeout = {1, 0};
    assert(::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(service.bound_port());
    assert(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    unsigned received = 0;
    std::thread receiver([&] {
        while (true) {
            std::uint32_t len;
            if (!recv_exact(fd, reinterpret_cast<char*>(&len), sizeof(len))) break;
            std::string json(ntohl(len), '\0');
            if (!recv_exact(fd, &json[0], json.size())) break;
            ++received;
        }
    });
    using namespace std::chrono;
    std::this_thread::sleep_for(milliseconds(20));
    const auto start = steady_clock::now();
    // Pace hardware substitutes at 1 kHz. No duplicate or catch-up sends.
    for (int i = 0; i < 3000; ++i) {
        std::this_thread::sleep_until(start + milliseconds(i));
        const auto now = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
        feedback.m_Out[0].m_OutFrameSerial = feedback.m_Out[1].m_OutFrameSerial = (now - 1) % 1000000;
        assert(service.tick(now));
    }
    std::this_thread::sleep_for(milliseconds(20));
    service.stop();
    receiver.join();
    ::close(fd);
    std::fprintf(stderr, "shared telemetry loopback: target=500Hz duration=3s complete_received=%u\n", received);
    trace.dump(std::cout);
}

int main(int argc, char**) {
    if (argc > 1) { run_rate_probe(); return 0; }
    for (int side = 0; side < 2; ++side) {
        control::ScheduleTrace trace(1024);
        std::ostringstream log;
        AgRecovery left('A', log, ""), right('B', log, "");
        SharedTelemetry service("127.0.0.1", 0, left, right, 500);
        service.set_trace(&trace);
        service.start();
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        assert(fd >= 0);
        const timeval timeout = {2, 0};
        assert(::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
        sockaddr_in addr = {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(service.bound_port());
        assert(::connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
        feedback = DCSS(); available = true;
        int serial[2] = {100,100};
        std::uint64_t now = 1000;
        const auto send = [&]() {
            feedback.m_Out[0].m_OutFrameSerial = serial[0];
            feedback.m_Out[1].m_OutFrameSerial = serial[1];
            assert(service.tick(now));
            return recv_frame(fd);
        };
        const std::string bad = side == 0 ? "\"left\":null" : "\"right\":null";
        const std::string good = side == 0 ? "\"right\":{" : "\"left\":{";
        bool connected = false;
        for (int i = 0; i < 20 && !connected; ++i, now += 2) {
            feedback.m_Out[0].m_OutFrameSerial = feedback.m_Out[1].m_OutFrameSerial = 100;
            assert(service.tick(now));
            pollfd input = {fd, POLLIN, 0};
            connected = ::poll(&input, 1, 20) == 1;
        }
        assert(connected && recv_frame(fd).find("\"arms\":{\"left\":null,\"right\":null}") != std::string::npos);
        ++serial[0]; ++serial[1];
        const auto advanced = send();
        assert(advanced.find("\"arms\":{\"left\":{") != std::string::npos);
        now += 2; ++serial[1-side];
        const auto repeat = send();
        assert(repeat.find("\"controller_receive_ns\":" + std::to_string((now-2)*1000000)) != std::string::npos);
        now += 2; ++serial[1-side];
        feedback.m_Out[side].m_FB_Joint_Pos[0] = std::numeric_limits<float>::quiet_NaN();
        auto json = send();
        const auto arms = [](const std::string& s) { return s.substr(0, s.find("\"grippers\"")); };
        assert(arms(json).find(bad) != std::string::npos && arms(json).find(good) != std::string::npos);
        for (int n = 0; n < 3; ++n) { now += 1000; ++serial[1-side]; json = send(); }
        assert(arms(json).find(bad) != std::string::npos && arms(json).find(good) != std::string::npos);
        feedback.m_Out[side].m_FB_Joint_Pos[0] = 0;
        now += 2; ++serial[1-side]; serial[side] = 999999;  // first legal packet re-seeds
        assert(arms(send()).find(bad) != std::string::npos);
        now += 2; ++serial[1-side]; serial[side] = 0;       // legal wrap provides progress
        assert(arms(send()).find(bad) == std::string::npos);
        now += 3000; ++serial[1-side]; ++serial[side];     // no intermediate tick
        assert(arms(send()).find("\"arms\":{\"left\":null,\"right\":null}") != std::string::npos);
        now += 2; ++serial[0]; ++serial[1];
        assert(arms(send()).find(bad) == std::string::npos);
        ::close(fd);
        // Wait for the network writer before reading its event buffer.
        service.stop();
        std::ostringstream csv;
        trace.dump(csv);
        const auto events = csv.str();
        assert(events.find("status_sdk_read,") != std::string::npos);
        assert(events.find("status_snapshot,") != std::string::npos);
        assert(events.find("status_write_begin,") != std::string::npos);
        assert(events.find("status_write_complete,") != std::string::npos);
        assert(events.find("status_periods_skipped,") != std::string::npos);
    }
}
