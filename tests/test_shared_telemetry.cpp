// Production SharedTelemetry + StatusServer; replace only SDK read/bus symbols.
#define main status_server_test_main
#include "test_status_server.cpp"
#undef main
#include "shared_telemetry.hpp"
#include "schedule_trace.hpp"
#include "service_runtime.hpp"
#include "MarvinSDK.h"
#include <iostream>
#include <limits>
#include <sstream>

static DCSS feedback = {};
static bool available = true;
static unsigned reply_count[2] = {};
bool OnGetBuf(DCSS* out) { if (!available) return false; *out = feedback; return true; }
static long read_reply(int side, unsigned char* out, long* channel) {
    assert(*channel == 2);
    const unsigned count = reply_count[side];
    reply_count[side] = 0;
    if (!count) return 0;
    const unsigned length = count * 2 + 3;
    const unsigned char reply[] = {1, 3, static_cast<unsigned char>(count * 2), 0, 1, 0, 1, 1, 244};
    std::memcpy(out, reply, length);
    unsigned crc = 0xffff;
    for (unsigned i = 0; i < length; ++i) {
        crc ^= out[i];
        for (int bit = 0; bit < 8; ++bit) crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
    out[length] = crc & 0xff;
    out[length + 1] = crc >> 8;
    return length + 2;
}
static bool request_reply(int side, unsigned char* request, long len, long channel) {
    assert(len == 8 && channel == 2 && request[0] == 1 && request[1] == 3 &&
           request[2] == 2 && request[3] == 0 && request[4] == 0 && request[5] >= 1 && request[5] <= 3);
    assert(reply_count[side] == 0);
    reply_count[side] = request[5];
    return true;
}
extern "C" {
long OnGetChDataA(unsigned char* out, long* channel) { return read_reply(0, out, channel); }
long OnGetChDataB(unsigned char* out, long* channel) { return read_reply(1, out, channel); }
bool OnSetChDataA(unsigned char* r, long len, long channel) { return request_reply(0, r, len, channel); }
bool OnSetChDataB(unsigned char* r, long len, long channel) { return request_reply(1, r, len, channel); }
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

// Real owner scheduling loop and external Python subscriber; all devices are substitutes.
static void runtime_probe(unsigned duration_ms) {
    control::ScheduleTrace trace(duration_ms * 16);
    std::ostringstream log;
    AgRecovery left('A', log, ""), right('B', log, "");
    SharedTelemetry service("127.0.0.1", 0, left, right);
    service.set_trace(&trace);
    service.start();
    std::printf("READY %u\n", service.bound_port());
    std::fflush(stdout);
    auto clock = [] { return control::trace_us() / 1000; };
    const auto start = clock();
    bool stalled = false;
    control::RuntimeHooks h;
    h.trace = &trace;
    h.clock = clock;
    h.stopping = [] { return false; };
    h.poll_passive = [&](int timeout, bool) {
        assert(timeout == 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(timeout));
        auto elapsed = clock() - start;
        if (!stalled && elapsed >= 1500) {
            stalled = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
            elapsed = clock() - start;
        }
        feedback.m_Out[0].m_OutFrameSerial = elapsed % 1000000;
        if (elapsed < 3000 || elapsed >= 5600)
            feedback.m_Out[1].m_OutFrameSerial = elapsed % 1000000;
        return 0;
    };
    h.recover_startup = h.tick_control = h.tick_drag = h.shutdown_drag = [](std::uint64_t) {};
    h.tick_grippers = [&](std::uint64_t ms) { left.tick(ms); right.tick(ms); };
    h.start_telemetry = [] { return true; };
    h.publish_telemetry = [&](std::uint64_t ms) { return service.tick(ms); };
    h.stop_telemetry = [&] { service.stop(); };
    h.control_available = [] { return true; };
    h.observe_idle_motion = [](std::uint64_t) { return true; };
    h.consume_disconnect = h.dispatch = h.shutdown_control = h.stop_control = [] {};
    h.release_sdk = [] { return true; };
    control::ServiceRuntime runtime(h);
    assert(runtime.run(duration_ms) == 0);
    assert(left.state() == AgRecovery::READY && right.state() == AgRecovery::READY && stalled);
    trace.dump(std::cout);
}

int main(int argc, char** argv) {
    if (argc == 2 && std::strcmp(argv[1], "--rate-probe") == 0) { run_rate_probe(); return 0; }
    if (argc == 2 && std::strcmp(argv[1], "--runtime-probe") == 0) { runtime_probe(8000); return 0; }
    if (argc != 1) return 2;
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
