#include "telemetry_sdk.hpp"
#include "telemetry_service.hpp"
#include "status_server.hpp"
#include "ag_sdk_bus.hpp"
#include "MarvinSDK.h"
#include <arpa/inet.h>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <time.h>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t stopping = 0;
std::uint64_t now_ns() {
    timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t) != 0) throw std::runtime_error("monotonic clock failed");
    return static_cast<std::uint64_t>(t.tv_sec) * 1000000000ULL + t.tv_nsec;
}
struct Reader : TelemetryReader {
    bool read_arms(DCSS& data) { return OnGetBuf(&data); }
};
struct Publisher : TelemetryPublisher {
    StatusServer& server;
    explicit Publisher(StatusServer& s) : server(s) {}
    bool publish(const std::string& json) { return server.publish(json); }
};
}

void stop_telemetry_readonly() { stopping = 1; }

int run_telemetry_readonly(const std::string& listen_ip, unsigned short port, unsigned duration_s) {
    if (duration_s == 0 || duration_s > 3600 || port == 0) return 2;
    in_addr address;
    if (inet_pton(AF_INET, listen_ip.c_str(), &address) != 1) {
        std::cerr << "Invalid IPv4 listen address\n";
        return 2;
    }
    stopping = 0;
    int order = -1;
    if (CheckSDKTypeCompat(&order) < 0) {
        std::cerr << "SDK layout check failed\n";
        return 1;
    }
    if (!OnLinkTo(192, 168, 1, 190)) {
        std::cerr << "SDK connection failed\n";
        return 1;
    }
    int result = 0;
    try {
        StatusServer server(listen_ip, port);
        server.start();
        Reader reader;
        Publisher publisher(server);
        const AgMonitor::BusFactory left = []() {
            return std::unique_ptr<AgRegisters>(new AgSdkBus('A', 2, 1, std::cerr));
        };
        const AgMonitor::BusFactory right = []() {
            return std::unique_ptr<AgRegisters>(new AgSdkBus('B', 2, 1, std::cerr));
        };
        TelemetryService service(reader, publisher, left, right, now_ns);
        std::cerr << "Read-only telemetry listening on " << listen_ip << ':' << port << '\n';
        const std::uint64_t start = now_ns();
        while (!stopping && now_ns() - start < static_cast<std::uint64_t>(duration_s) * 1000000000ULL) {
            if (!service.tick()) { std::cerr << "Telemetry publish failed\n"; result = 1; break; }
            usleep(20000);
        }
        server.stop();
    } catch (const std::exception& e) {
        std::cerr << "Telemetry error: " << e.what() << '\n';
        result = 1;
    }
    if (!OnRelease()) { std::cerr << "SDK release failed\n"; result = 1; }
    return result;
}
