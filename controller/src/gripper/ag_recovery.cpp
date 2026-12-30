#include "ag_recovery.hpp"
#include "MarvinSDK.h"
#include <ostream>
#include <unistd.h>

namespace {
const std::uint64_t QUIET_MS = 2000;
const std::uint64_t TIMEOUT_MS = 1000;
const std::uint64_t VERIFY_POLL_MS = 500;
const std::uint64_t READY_POLL_MS = 50;
const char* name(AgRecovery::State s) {
    switch (s) {
    case AgRecovery::QUARANTINE: return "quarantine";
    case AgRecovery::VERIFYING: return "verifying";
    case AgRecovery::READY: return "ready";
    case AgRecovery::FAULT: return "fault";
    }
    return "unknown";
}
}

AgRecovery::AgRecovery(char arm, std::ostream& log, const std::string& marker_path)
    : arm_(arm), log_(log), bus_(arm, 2, 1), position_marker_(marker_path + ".position"), state_(QUARANTINE),
      verified_init_(0), position_(0), grasp_(0), verification_count_(0),
      pending_(false), position_result_(POSITION_IDLE), requested_position_(0), next_ms_(0), quiet_since_ms_(0),
      received_ms_(0), last_retry_log_ms_(0) {
    if (access(marker_path.c_str(), F_OK) == 0)
        transition(FAULT, "previous home outcome unknown", 0);
    if (access((marker_path + ".position").c_str(), F_OK) == 0)
        transition(FAULT, "previous position command outcome unknown", 0);
}

bool AgRecovery::request_position(unsigned short raw, std::uint64_t now, const control::WriteFence& fence) {
    if (!fence || raw > 1000 || state_ != READY || position_result_ != POSITION_IDLE ||
        !received_ms_ || now < received_ms_ || now - received_ms_ > 500) return false;
    requested_position_ = raw;
    position_fence_ = fence;
    position_result_ = POSITION_QUEUED;
    return true;
}

AgRecovery::PositionResult AgRecovery::take_position_result() {
    const PositionResult result = position_result_;
    if (result == POSITION_ACK || result == POSITION_NOT_SENT || result == POSITION_UNKNOWN) {
        position_result_ = POSITION_IDLE;
        position_fence_ = {};
    }
    return result;
}

void AgRecovery::transition(State next, const char* reason, std::uint64_t now) {
    const bool retry = (state_ == QUARANTINE && next == VERIFYING) ||
                       (state_ == VERIFYING && next == QUARANTINE);
    if (!retry || !last_retry_log_ms_ || now - last_retry_log_ms_ >= 30000) {
        log_ << "monotonic_ms=" << now << " gripper=" << arm_ << " state=" << name(state_)
             << "->" << name(next) << " reason=" << reason << '\n';
        if (retry) last_retry_log_ms_ = now;
    }
    state_ = next;
}

void AgRecovery::quarantine(const char* reason, std::uint64_t now) {
    pending_ = false;
    verification_count_ = 0;
    received_ms_ = 0;
    quiet_since_ms_ = now;
    transition(QUARANTINE, reason, now);
}

bool AgRecovery::drain() {
    unsigned char data[256] = {};
    long channel = 2;
    long n = arm_ == 'A' ? OnGetChDataA(data, &channel) : OnGetChDataB(data, &channel);
    return n != 0;
}

void AgRecovery::log_read(std::uint64_t now, bool sent, bool valid) {
    if (!read_sample_) return;
    log_ << "monotonic_ms=" << now << " gripper=" << arm_
         << " read_seq=" << read_count_ << " sdk_accepted=" << sent
         << " reply_valid=" << valid << " elapsed_ms=" << (now - read_start_ms_)
         << " detail=" << bus_.diagnostic() << " registers=";
    if (!valid) log_ << "unavailable";
    else for (const auto value : bus_.values()) log_ << value << ",";
    log_ << '\n';
}

void AgRecovery::tick(std::uint64_t now) {
    if (state_ == FAULT) return;
    if (state_ == QUARANTINE) {
        if (!quiet_since_ms_ || drain()) quiet_since_ms_ = now;
        if (now - quiet_since_ms_ < QUIET_MS) return;
        bus_ = AgAsyncBus(arm_, 2, 1);
        verification_count_ = 0;
        next_ms_ = now;
        transition(VERIFYING, "receive queue quiet", now);
    }
    if (pending_) {
        const AgAsyncBus::Result result = bus_.poll(now);
        if (result == AgAsyncBus::PENDING) return;
        pending_ = false;
        if (position_result_ != POSITION_WAITING) {
            log_read(now, true, result == AgAsyncBus::COMPLETE);
            read_sample_ = false;
        }
        if (result != AgAsyncBus::COMPLETE) {
            if (position_result_ == POSITION_WAITING) {
                position_result_ = POSITION_UNKNOWN;
                transition(FAULT, "position write outcome unknown", now);
                return;
            }
            if (position_result_ == POSITION_QUEUED) position_result_ = POSITION_NOT_SENT;
            quarantine("read failed", now);
            return;
        }
        if (position_result_ == POSITION_WAITING) {
            if (!position_marker_.complete()) {
                position_result_ = POSITION_UNKNOWN;
                transition(FAULT, "position marker removal failed", now);
                return;
            }
            position_result_ = POSITION_ACK;
            next_ms_ = now;
            return;
        }
        const std::vector<unsigned short>& values = bus_.values();
        const unsigned short init = values[0];
        if (init > 2) {
            if (position_result_ == POSITION_QUEUED) position_result_ = POSITION_NOT_SENT;
            quarantine("invalid initialization state", now); return;
        }
        if (values.size() == 3 && init == 1) {
            grasp_ = values[1]; position_ = values[2]; received_ms_ = now;
        }
        if (state_ == READY && init != 1) {
            if (position_result_ == POSITION_QUEUED) position_result_ = POSITION_NOT_SENT;
            verification_count_ = 0;
            received_ms_ = 0;
            transition(VERIFYING, "initialization changed", now);
        }
        if (state_ == VERIFYING) {
            if (!verification_count_ || init != verified_init_) {
                verified_init_ = init;
                verification_count_ = 1;
            } else ++verification_count_;
            if (verification_count_ >= 3) {
                if (init == 1) {
                    transition(READY, "initialized and verified", now);
                } // No shared-service home authority: continue read-only probes.
            }
        }
        next_ms_ = now + (state_ == READY ? READY_POLL_MS : VERIFY_POLL_MS);
    }
    if (state_ == READY && position_result_ == POSITION_QUEUED && !pending_) {
        if (!received_ms_ || now < received_ms_ || now - received_ms_ > 500) {
            position_result_ = POSITION_NOT_SENT;
            return;
        }
        if (!position_marker_.begin()) {
            position_result_ = POSITION_NOT_SENT;
            transition(FAULT, "could not persist position marker", now);
            return;
        }
        const auto result = bus_.start_position(requested_position_, now, TIMEOUT_MS, position_fence_);
        if (result == control::Submit::RejectedBeforeSend) {
            position_result_ = POSITION_NOT_SENT;
            if (!position_marker_.complete()) transition(FAULT, "unsent position marker cleanup failed", now);
            return;
        }
        if (result != control::Submit::Accepted) {
            position_result_ = POSITION_UNKNOWN;
            transition(FAULT, "position write could not be confirmed", now);
            return;
        }
        position_result_ = POSITION_WAITING;
        pending_ = true;
        return;
    }
    if (now < next_ms_ || pending_) return;
    const unsigned short count = state_ == VERIFYING
        ? static_cast<unsigned short>(verification_count_ % 3 + 1) : 3;
    read_start_ms_ = now;
    ++read_count_;
    // Bound synchronous logging in the shared owner: startup samples, then one per 30 s.
    read_sample_ = read_count_ <= 12 || now - last_read_log_ms_ >= 30000;
    if (read_sample_) last_read_log_ms_ = now;
    if (!bus_.start_read(0x0200, count, now, TIMEOUT_MS)) {
        log_read(now, false, false);
        read_sample_ = false;
        quarantine("read could not be sent", now);
        return;
    }
    pending_ = true;
}
