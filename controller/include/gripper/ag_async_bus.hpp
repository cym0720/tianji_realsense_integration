#pragma once

#include "write_fence.hpp"
#include <cstdint>
#include <vector>

// One outstanding transaction per arm. All calls are serialized by the SDK owner.
// A failed transaction poisons the instance: a late response must not be
// attributed to a later request without independently verified isolation.
class AgAsyncBus {
public:
    enum Result { IDLE, PENDING, COMPLETE, FAILED };

    AgAsyncBus(char arm, int channel, int slave);
    bool start_read(unsigned short reg, unsigned short count,
                    std::uint64_t now_ms, std::uint64_t timeout_ms);
    control::Submit start_position(unsigned short value, std::uint64_t now_ms, std::uint64_t timeout_ms,
                                   const control::WriteFence& fence);
    control::Submit start_home(std::uint64_t now_ms, std::uint64_t timeout_ms,
                               const control::WriteFence& fence);
    Result poll(std::uint64_t now_ms);
    const char* diagnostic() const { return diagnostic_; }
    unsigned short value() const { return value_; }
    const std::vector<unsigned short>& values() const { return values_; }

private:
    Result fail(const char* reason);
    const char* diagnostic_ = "idle";
    control::Submit start(unsigned char function, unsigned short reg, unsigned short argument,
                          std::uint64_t now_ms, std::uint64_t timeout_ms, const control::WriteFence& fence);
    char arm_;
    int channel_, slave_;
    Result result_;
    std::uint64_t deadline_ms_;
    unsigned short value_;
    unsigned short count_;
    unsigned char function_;
    unsigned char request_[8];
    std::vector<unsigned char> reply_;
    std::vector<unsigned short> values_;
};
