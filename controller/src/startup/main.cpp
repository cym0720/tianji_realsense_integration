// Startup diagnostics. Drag and gripper recovery belong to the shared service.
#include "MarvinSDK.h"
#include "diagnostics.hpp"
#include "boot_fault_orchestrator.hpp"
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <ostream>
#include <chrono>
#include <unistd.h>

namespace {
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
    bool boot_retry = false;
    const char* log_path = NULL;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--boot-retry") == 0) boot_retry = true;
        else if (std::strcmp(argv[i], "--log") == 0 && i + 1 < argc) log_path = argv[++i];
        else if (std::strcmp(argv[i], "--help") == 0) {
            std::cout << "Usage: tianji_check [--log FILE] [--boot-retry]\n"
                         "Default is read-only; --boot-retry may clear verified 0xff51 faults.\n";
            return 0;
        } else { std::cerr << "Invalid argument; use --help\n"; return 2; }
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
    log << "START time=" << timestamp << std::endl;
    int order = -1;
    int compat = CheckSDKTypeCompat(&order);
    if (compat < 0) { log << "ERROR SDK type compatibility=" << compat << std::endl; return 1; }
    if (!OnLinkTo(192, 168, 1, 190)) { log << "ERROR SDK connection failed" << std::endl; return 1; }
    bool success = wait_for_feedback(log);
    if (success && boot_retry) {
        boot_fault_orchestrator::Ops ops;
        ops.snapshot = [&log]() { return read_self_check(log); };
        ops.wait_seconds = [](unsigned int seconds) {
            while (seconds != 0) seconds = sleep(seconds);
        };
        ops.clear = [&log](std::uint8_t mask) {
            for (int i = 0; i < 2; ++i) {
                if (!(mask & (1u << i))) continue;
                char name[30] = {0};
                std::snprintf(name, sizeof(name), "RESET%d", i);
                const long result = OnSetIntPara(name, 0);
                log << "CLEAR arm=" << (i == 0 ? "left/A" : "right/B")
                    << " parameter=" << name << " status=" << result << std::endl;
                if (result != 0) {
                    log << "ERROR stage=clear arm=" << (i == 0 ? "left/A" : "right/B")
                        << " status=" << result << " result=unknown\n";
                    return false;
                }
            }
            return true;
        };
        success = boot_fault_orchestrator::run(ops, log).status == boot_fault_orchestrator::Status::Success;
    } else if (success) {
        success = run_self_check(log);
    }
    const bool released = OnRelease();
    log << "END result=" << (success ? "success" : "failed") << " sdk_released=" << released
        << " (failure or interruption may leave controller state unknown)" << std::endl;
    return success && released ? 0 : 1;
}
