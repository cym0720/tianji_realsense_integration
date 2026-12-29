#pragma once
#include <functional>

namespace control {
enum class Submit { Accepted, Busy, RejectedBeforeSend, OutcomeUnknown };
using SdkWrite = std::function<bool()>;
// Synchronous, owner-thread-only. Invoke exactly once if authorized. A false
// SDK return does not prove the device received nothing.
using WriteFence = std::function<Submit(const SdkWrite&)>;
inline Submit submit_write(const WriteFence& fence, const SdkWrite& write) {
    return fence ? fence(write) : Submit::RejectedBeforeSend;
}
}
