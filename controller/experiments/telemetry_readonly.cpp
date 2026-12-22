// Explicit entry point: never starts SDK or network for --help.
#include "telemetry_sdk.hpp"
#include <cerrno>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace {
void stop(int) { stop_telemetry_readonly(); }
bool number(const char* value, long low, long high, long& result) {
    char* end = NULL; errno = 0;
    const long parsed = std::strtol(value, &end, 10);
    if (errno || !value[0] || !end || *end || parsed < low || parsed > high) return false;
    result = parsed;
    return true;
}
}
int main(int argc, char** argv) {
    std::string listen = "127.0.0.1";
    long port = 5761, duration = 30;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--help") == 0) {
            std::cout << "Usage: telemetry_readonly [--listen IPv4] [--port 1..65535] [--duration 1..3600]\n"
                         "Read-only SDK session; do not run concurrently with Platform or another SDK client.\n"
                         "No authentication: use only a trusted network.\n";
            return 0;
        }
        if (std::strcmp(argv[i], "--listen") == 0 && i + 1 < argc) listen = argv[++i];
        else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            if (!number(argv[++i], 1, 65535, port)) return 2;
        } else if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            if (!number(argv[++i], 1, 3600, duration)) return 2;
        } else return 2;
    }
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    return run_telemetry_readonly(listen, static_cast<unsigned short>(port), static_cast<unsigned>(duration));
}
