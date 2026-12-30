#include "ag_recovery.hpp"
#include "MarvinSDK.h"
#include <ostream>
#include <unistd.h>
#include <sys/stat.h>
#include <cerrno>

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

AgRecovery::AgRecovery(char arm, std::ostream& log, const std::string& marker_path,
                       const std::string& boot_attempt_path)
    : arm_(arm), log_(log), bus_(arm, 2, 1), position_marker_(marker_path + ".position"), home_marker_(marker_path),
      boot_attempt_(boot_attempt_path), boot_attempt_available_(!boot_attempt_path.empty()), state_(QUARANTINE),
      verified_init_(0), position_(0), grasp_(0), verification_count_(0),
      pending_(false), position_result_(POSITION_IDLE), requested_position_(0), next_ms_(0), quiet_since_ms_(0),
      received_ms_(0), last_retry_log_ms_(0) {
    const auto absent = [](const std::string& path) {
        struct stat st;
        return lstat(path.c_str(), &st) != 0 && errno == ENOENT;
    };
    home_attempted_ = !boot_attempt_available_ || !absent(boot_attempt_path);
    unknown_on_entry_ = !absent(marker_path) || !absent(marker_path + ".position");
    if (unknown_on_entry_) transition(FAULT, "previous gripper action outcome unknown", 0);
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

void AgRecovery::fail_home(const char* reason, std::uint64_t now) {
    home_deadline_ms_ = 0;
    received_ms_ = 0;
    transition(FAULT, reason, now);  // Keep the durable marker; never retry.
}

void AgRecovery::tick(std::uint64_t now, const control::WriteFence& home_permission) {
    if (state_ == FAULT) return;
    if (home_active() && now >= home_deadline_ms_) {
        fail_home("home completion timeout", now);
        return;
    }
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
        if (home_ack_pending_) {
            home_ack_pending_ = false;
            if (result != AgAsyncBus::COMPLETE) {
                fail_home(bus_.diagnostic(), now);
                return;
            }
            log_ << "monotonic_ms=" << now << " gripper=" << arm_ << " home_ack=valid awaiting_feedback=1\n";
            next_ms_ = now;
            return;
        }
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
            if (home_active()) fail_home(bus_.diagnostic(), now);
            else quarantine("read failed", now);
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
        if (init > 2 || (values.size() == 3 && init == 1 && values[2] > 1000)) {
            if (position_result_ == POSITION_QUEUED) position_result_ = POSITION_NOT_SENT;
            if (home_active()) fail_home("invalid home status or position", now);
            else quarantine("invalid initialization state or position", now);
            return;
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
            if (verification_count_ >= 3 && init == 1 && values.size() == 3) {
                if (home_active()) {
                    if (!home_marker_.complete()) {
                        fail_home("could not durably complete home marker", now);
                        return;
                    }
                    home_deadline_ms_ = 0;
                }
                transition(READY, "initialized and fresh position verified", now);
            } else if (verification_count_ >= 3 && init == 0 && !home_attempted_ && home_permission) {
                const auto fenced = [&](const control::SdkWrite& write) {
                    return home_permission([&] {
                        home_attempted_ = true;
                        if (!boot_attempt_.begin() || !home_marker_.begin()) return false;
                        home_deadline_ms_ = now + 15000;
                        return write();
                    });
                };
                const auto submit = bus_.start_home(now, TIMEOUT_MS, fenced);
                if (submit == control::Submit::Accepted) {
                    home_ack_pending_ = pending_ = true;
                    verification_count_ = 0;
                    log_ << "monotonic_ms=" << now << " gripper=" << arm_ << " home_send=accepted\n";
                    return;
                }
                if (submit == control::Submit::OutcomeUnknown || home_attempted_) {
                    fail_home("home send or durable marker not confirmed", now);
                    return;
                }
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
        if (home_active()) fail_home(bus_.diagnostic(), now);
        else quarantine("read could not be sent", now);
        return;
    }
    pending_ = true;
}
