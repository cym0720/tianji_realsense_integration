#pragma once
#include <cstddef>
#include <cstdint>

namespace tianji_passive {
struct ArmSample { int32_t serial; int32_t mode; int32_t error; uint8_t button; };
struct Sample { ArmSample arms[2]; };
// Ethernet + IPv4 + UDP + FX/DCSS; validates protocol and controller source.
bool decode_ethernet(const uint8_t* bytes, std::size_t size, uint32_t source_network_order, Sample& out);

enum Event { NONE, INITIAL_RELEASED, HELD_AT_START, PRESSED, RELEASED, STALE };
class ButtonTracker {
public:
    explicit ButtonTracker(uint64_t stale_ms);
    Event update(const ArmSample& sample, uint64_t monotonic_ms);
    Event expire(uint64_t monotonic_ms);
private:
    uint64_t stale_ms_, last_advance_ms_;
    int32_t serial_;
    bool synchronized_, pending_, button_;
};
}
