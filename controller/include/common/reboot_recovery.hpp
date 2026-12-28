#pragma once

#include "session_marker.hpp"
#include <cmath>
#include <cstdint>
#include <functional>

namespace reboot_recovery {
using ::MarkerState;
struct Arm { int serial, mode, error, button, drag; double velocity; };

// Called only by the SDK-owner thread, before accepting any session.
class Gate {
public:
    using Archive = std::function<bool(const char*)>;
    Gate(bool passed, bool fenced, MarkerState drag, MarkerState move, const Archive& archive)
        : archive_(archive), markers_{drag, move}, reason_(nullptr), live_(false), arms_{} {
        if (drag == MarkerState::Missing && move == MarkerState::Missing) return;
        if (drag == MarkerState::Unverified || move == MarkerState::Unverified) reason_ = "unverified_marker";
        else if (drag == MarkerState::CurrentBoot || move == MarkerState::CurrentBoot) reason_ = "same_boot_marker";
        else if (!passed) reason_ = "startup_pass_missing";
        else if (!fenced) reason_ = "reboot_command_invalidation_unverified";
        else { reason_ = "awaiting_both_arms_idle"; live_ = true; }
    }
    const char* reason() const { return reason_; }
    void observe(int arm, const Arm& a, std::uint64_t at) {
        if (!live_ || arm < 0 || arm > 1) return;
        Window& w = arms_[arm];
        if (a.serial < 0 || a.serial >= 1000000 || a.mode || a.error || a.button || a.drag ||
            !std::isfinite(a.velocity) || a.velocity < 0 || a.velocity > 0.5) {
            w = Window{};
            return;
        }
        if (w.samples) {
            const int delta = (a.serial - w.serial + 1000000) % 1000000;
            if (at < w.latest || delta >= 500000) { w = Window{}; return; }
            if (!delta) return; // A duplicate never extends the window.
            if (at - w.latest > max_gap_ms) w = Window{};
        }
        if (!w.samples) w.first = at;
        w.latest = at;
        w.serial = a.serial;
        if (w.samples < 5) ++w.samples;
    }
    void tick(std::uint64_t now) {
        if (!live_) return;
        for (const Window& w : arms_) {
            if (w.samples < 5 || w.latest - w.first < 500 || now < w.latest || now - w.latest > max_gap_ms)
                return;
        }
        const std::uint64_t first = arms_[0].first > arms_[1].first ? arms_[0].first : arms_[1].first;
        const std::uint64_t latest = arms_[0].latest < arms_[1].latest ? arms_[0].latest : arms_[1].latest;
        if (latest < first || latest - first < 500) return;
        live_ = false;
        for (int i = 0; i < 2; ++i) {
            if (markers_[i] == MarkerState::PreviousBoot && !archive_(i == 0 ? "drag" : "move")) {
                reason_ = "marker_archive_failed";
                return;
            }
        }
        reason_ = nullptr;
    }
private:
    static constexpr std::uint64_t max_gap_ms = 200;
    struct Window { std::uint64_t first, latest; int serial; unsigned samples; };
    Archive archive_;
    MarkerState markers_[2];
    const char* reason_;
    bool live_;
    Window arms_[2];
};
} // namespace reboot_recovery
