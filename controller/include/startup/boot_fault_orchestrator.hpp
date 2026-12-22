#pragma once

#include "boot_fault_retry.hpp"

#include <functional>
#include <iosfwd>
#include <cstdint>

namespace boot_fault_orchestrator {

struct Ops {
    std::function<boot_fault_retry::Snapshot()> snapshot;
    std::function<void(unsigned int)> wait_seconds;
    std::function<bool(std::uint8_t)> clear;
};

enum class Status { Success, InvalidSnapshot, Exhausted, ClearResultUnknown };

struct Result {
    Status status;
    boot_fault_retry::Reason reason;
    unsigned int clears_attempted;
};

// Runs the bounded boot recovery sequence. A failed clear has an unknown
// controller-side outcome, so it is never retried by this function.
Result run(const Ops& ops, std::ostream& log);

}  // namespace boot_fault_orchestrator
