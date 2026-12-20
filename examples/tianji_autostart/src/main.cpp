// Standalone real-SDK diagnostic and explicit dual-arm drag test.
#include "MarvinSDK.h"
#include "diagnostics.hpp"
#include "drag.hpp"
#include "ag_sdk_bus.hpp"
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <ostream>
#include <csignal>
#include <chrono>
#include <unistd.h>

namespace {
volatile std::sig_atomic_t stopping = 0;
void request_stop(int) { stopping = 1; }
bool wait_for_feedback(std::ostream& log) {
    DCSS feedback;
    std::memset(&feedback, 0, sizeof(feedback));
    long previous[2] = {-1, -1};
    bool advanced[2] = {false, false};
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
    while (std::chrono::steady_clock::now() < deadline) {
        if (OnGetBuf(&feedback)) {
            for (int i = 0; i < 2; ++i) {
                const long serial = feedback.m_Out[i].m_OutFrameSerial;
                if (serial > 0 && previous[i] > 0 && serial != previous[i]) advanced[i] = true;
                previous[i] = serial;
            }
            if (advanced[0] && advanced[1]) { log << "CHECK feedback ready\n"; return true; }
        }
        usleep(250000);
    }
    log << "ERROR feedback did not become ready within 90 seconds\n";
    return false;
}
}

int main(int argc, char** argv) {
    bool prepare = false;
    bool check_ag = false;
    const char* log_path = NULL;
    int duration = 90;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--prepare") == 0) prepare = true;
        else if (std::strcmp(argv[i], "--ag-com1") == 0) check_ag = true;
        else if (std::strcmp(argv[i], "--log") == 0 && i + 1 < argc) log_path = argv[++i];
        else if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            char* end = NULL; errno = 0; long n = std::strtol(argv[++i], &end, 10);
            if (errno || !end || *end || n < 1 || n > 3600) { std::cerr << "Invalid duration\n"; return 2; }
            duration = static_cast<int>(n);
        } else if (std::strcmp(argv[i], "--help") == 0) {
            std::cout << "Usage: tianji_check [--log FILE] [--ag-com1] [--prepare --duration SECONDS]\n"
                         "Default is read-only feedback and servo queries; --prepare is currently disabled.\n";
            return 0;
        } else { std::cerr << "Invalid argument; use --help\n"; return 2; }
    }
    // The old test unconditionally took control. Disable it until button
    // observation and exclusive control handoff are implemented and verified.
    if (prepare) {
        std::cerr << "Drag preparation is disabled pending button-driven control handoff.\n";
        return 2;
    }
    std::ofstream file;
    if (log_path) {
        file.open(log_path, std::ios::out | std::ios::app);
        if (!file) { std::cerr << "Cannot open log file\n"; return 2; }
        file.setf(std::ios::unitbuf);
    }
    std::ostream& log = log_path ? static_cast<std::ostream&>(file) : std::cout;
    std::time_t now = std::time(NULL);
    char timestamp[32] = {0};
    std::strftime(timestamp, sizeof(timestamp), "%Y-%m-%dT%H:%M:%S%z", std::localtime(&now));
    log << "START time=" << timestamp << " prepare=" << prepare << std::endl;
    int order = -1;
    int compat = CheckSDKTypeCompat(&order);
    if (compat < 0) { log << "ERROR SDK type compatibility=" << compat << std::endl; return 1; }
    if (!OnLinkTo(192, 168, 1, 190)) { log << "ERROR SDK connection failed" << std::endl; return 1; }
    bool success = wait_for_feedback(log) && run_self_check(log);
    if (success && check_ag) {
        AgSdkBus left('A', 2, 1, log);
        AgSdkBus right('B', 2, 1, log);
        log << "AG arm=left/A\n";
        success = ensure_ag_initialized(left, log);
        if (success) {
            log << "AG arm=right/B\n";
            success = ensure_ag_initialized(right, log);
        }
    }
    if (success && prepare) {
        std::signal(SIGTERM, request_stop);
        std::signal(SIGINT, request_stop);
        success = prepare_dual_drag(log);
        if (success) {
            success = monitor_dual_drag(log, duration, stopping);
            if (success) success = exit_dual_drag_to_idle(log);
        }
    }
    const bool released = OnRelease();
    log << "END result=" << (success ? "success" : "failed") << " sdk_released=" << released
        << " (failure or interruption may leave controller state unknown)" << std::endl;
    return success && released ? 0 : 1;
}
