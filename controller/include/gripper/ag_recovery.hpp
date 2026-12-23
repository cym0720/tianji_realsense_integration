#pragma once
#include "ag_async_bus.hpp"
#include "session_marker.hpp"
#include <cstdint>
#include <iosfwd>
#include <string>

// One manager per gripper, called from the single SDK-owning event loop.
// A quiet interval and three differently sized reads reduce stale-reply risk;
// they are not a vendor-guaranteed maximum delivery time.
class AgRecovery {
public:
    enum State { QUARANTINE, VERIFYING, READY, HOME_ACK, HOMING, FAULT };
    enum PositionResult { POSITION_IDLE, POSITION_QUEUED, POSITION_WAITING, POSITION_ACK, POSITION_UNKNOWN };
    AgRecovery(char arm, std::ostream& log, const std::string& marker_path);
    void tick(std::uint64_t now_ms);
    State state() const { return state_; }
    unsigned short position() const { return position_; }
    unsigned short grasp() const { return grasp_; }
    std::uint64_t received_ms() const { return received_ms_; }
    // Owner thread only: acceptance is a queued write, not physical arrival.
    bool request_position(unsigned short raw, std::uint64_t now_ms);
    PositionResult position_result() const { return position_result_; }
    PositionResult take_position_result();
private:
    void transition(State next, const char* reason, std::uint64_t now);
    void quarantine(const char* reason, std::uint64_t now);
    bool drain();
    char arm_;
    std::ostream& log_;
    AgAsyncBus bus_;
    SessionMarker marker_;
    SessionMarker position_marker_;
    State state_;
    unsigned short verified_init_, position_, grasp_;
    unsigned verification_count_;
    bool pending_, seen_busy_;
    PositionResult position_result_;
    unsigned short requested_position_;
    std::uint64_t next_ms_, quiet_since_ms_, home_deadline_ms_, received_ms_, last_retry_log_ms_;
};
