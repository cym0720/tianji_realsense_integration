#include "state.hpp"
#include "FxRtCSDef.h"
#include <arpa/inet.h>
#include <cmath>
#include <cstring>

namespace tianji_passive {
static_assert(sizeof(DCSS) == 1428, "Unsupported DCSS layout; verify the SDK version");
namespace {
uint16_t be16(const uint8_t* p) { return static_cast<uint16_t>((p[0] << 8) | p[1]); }
const int32_t FRAME_MODULUS = 1000000;
const uint64_t PRESS_DEBOUNCE_MS = 30;
const uint64_t PRESS_MAX_GAP_MS = 100;
const unsigned PRESS_MIN_SAMPLES = 3;
}

bool decode_ethernet(const uint8_t* b, std::size_t n, uint32_t source, Sample& out) {
    if (!b || n < 14 + 20 + 8 || be16(b + 12) != 0x0800) return false;
    const std::size_t ip = 14;
    if ((b[ip] >> 4) != 4 || b[ip + 9] != 17) return false;
    const std::size_t ihl = (b[ip] & 15) * 4;
    if (ihl < 20 || n < ip + ihl + 8) return false;
    const uint16_t total = be16(b + ip + 2);
    const uint16_t fragment = be16(b + ip + 6);
    if ((fragment & 0x3fff) != 0 || total < ihl + 8 || n < ip + total) return false;
    uint32_t actual_source; std::memcpy(&actual_source, b + ip + 12, sizeof(actual_source));
    if (actual_source != source) return false;
    const std::size_t udp = ip + ihl;
    const uint16_t udp_len = be16(b + udp + 4);
    if (be16(b + udp + 2) != 4730 || udp_len != sizeof(DCSS) + 10 || total != ihl + udp_len) return false;
    const std::size_t data = udp + 8;
    if (b[data] != 'F' || b[data + 1] != 'X') return false;
    DCSS d; std::memcpy(&d, b + data + 2, sizeof(d));
    Sample parsed;
    for (int i = 0; i < 2; ++i) {
        const int32_t serial = d.m_Out[i].m_OutFrameSerial;
        const uint8_t button = d.m_Out[i].m_TipDI;
        if (serial < 0 || serial >= FRAME_MODULUS || button > 1) return false;
        float vel_max = 0.f;
        for (int j = 0; j < 7; ++j) {
            const float v = std::fabs(d.m_Out[i].m_FB_Joint_Vel[j]);
            // NaN comparisons are false; without this check NaN can appear
            // to be zero velocity and incorrectly pass the stillness gate.
            if (!std::isfinite(v)) return false;
            if (v > vel_max) vel_max = v;
        }
        parsed.arms[i] = {serial, d.m_State[i].m_CurState, d.m_State[i].m_ERRCode, button,
                          d.m_In[i].m_ImpType, d.m_In[i].m_DragSpType, vel_max};
    }
    out = parsed;
    return true;
}

ButtonTracker::ButtonTracker(uint64_t ms)
    : stale_ms_(ms), last_advance_ms_(0), press_since_ms_(0), press_last_ms_(0),
      press_samples_(0), serial_(0),
      synchronized_(false), pending_(false), button_(false), press_candidate_(false) {}
Event ButtonTracker::expire(uint64_t now) {
    if (synchronized_ && now >= last_advance_ms_ && now - last_advance_ms_ > stale_ms_) {
        synchronized_ = false;
        pending_ = false;
        press_candidate_ = false;
        return STALE;
    }
    if (pending_ && now >= last_advance_ms_ && now - last_advance_ms_ > stale_ms_) pending_ = false;
    return NONE;
}
Event ButtonTracker::update(const ArmSample& sample, uint64_t now) {
    if (sample.serial < 0 || sample.serial >= FRAME_MODULUS || sample.button > 1) return NONE;
    if (synchronized_) {
        const int32_t delta = (sample.serial - serial_ + FRAME_MODULUS) % FRAME_MODULUS;
        if (delta == 0 || delta > FRAME_MODULUS / 2) return NONE; // duplicate or old packet
        serial_ = sample.serial;
        last_advance_ms_ = now;
        const bool next = sample.button == 1;
        // Release immediately, but require a sustained, advancing press.
        // Duplicate packets never extend or confirm a candidate.
        if (!next) {
            press_candidate_ = false;
            press_samples_ = 0;
            if (!button_) return NONE;
            button_ = false;
            return RELEASED;
        }
        if (button_) return NONE;
        const uint64_t max_gap = stale_ms_ < PRESS_MAX_GAP_MS ? stale_ms_ : PRESS_MAX_GAP_MS;
        if (!press_candidate_ || now < press_last_ms_ || now - press_last_ms_ > max_gap) {
            press_candidate_ = true;
            press_since_ms_ = now;
            press_last_ms_ = now;
            press_samples_ = 1;
            return NONE;
        }
        press_last_ms_ = now;
        if (press_samples_ < PRESS_MIN_SAMPLES) ++press_samples_;
        if (press_samples_ < PRESS_MIN_SAMPLES || now < press_since_ms_ ||
            now - press_since_ms_ < PRESS_DEBOUNCE_MS) return NONE;
        press_candidate_ = false;
        button_ = true;
        return PRESSED;
    }
    if (!pending_) {
        pending_ = true;
        serial_ = sample.serial;
        last_advance_ms_ = now;
        return NONE;
    }
    const int32_t delta = (sample.serial - serial_ + FRAME_MODULUS) % FRAME_MODULUS;
    if (delta == 0 || delta > FRAME_MODULUS / 2) return NONE;
    synchronized_ = true;
    pending_ = false;
    serial_ = sample.serial;
    last_advance_ms_ = now;
    button_ = sample.button == 1;
    press_candidate_ = false;
    // A button already held on startup/recovery is never a new press.
    return button_ ? HELD_AT_START : INITIAL_RELEASED;
}
}
