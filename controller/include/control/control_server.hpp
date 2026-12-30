#pragma once

#include "write_fence.hpp"
#include "schedule_trace.hpp"
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <utility>
#include <mutex>
#include <string>
#include <thread>

// Line transport only. It does not parse commands or call any robot SDK.
class ControlServer {
public:
    static const std::size_t kMaxLineBytes = 512;
    static const std::size_t kMaxPendingRequests = 8;
    static const std::size_t kMaxPendingResults = 8;

    using Clock = std::function<std::uint64_t()>;
    // Optional monotonic clock for exact age-boundary regression. Production
    // leaves it unset and uses CLOCK_MONOTONIC, as before.
    explicit ControlServer(std::uint16_t port, const std::string& listen_address = "127.0.0.1",
                           Clock receive_clock = Clock());
    ~ControlServer();
    ControlServer(const ControlServer&) = delete;
    ControlServer& operator=(const ControlServer&) = delete;

    void start();
    void stop();
    void disconnect_client();
    void disconnect_client(std::uint64_t generation);
    // Immediately fence the issued connection (including partial input).
    // A new HELLO token is issued only on a subsequent connection.
    void revoke_current_session();
    std::uint16_t bound_port() const;

    // Nonblocking. A line includes its terminating newline. The start is
    // stamped at the first socket read; received_ms is still the queue time.
    bool try_pop(std::string& line, std::uint64_t& generation, std::uint64_t* received_ms = NULL,
                 std::uint64_t* trace_id = NULL, std::uint64_t* started_ms = NULL);
    // Nonblocking; associates the result with the active connection generation.
    bool send_result(const std::string& line, std::uint64_t generation, std::uint64_t trace_id = 0);
    void set_trace(control::ScheduleTrace* trace) { trace_ = trace; } // before start() only
    control::ScheduleTrace* trace() const { return trace_; }
    // True once since the previous call that the active client disconnected.
    bool take_disconnect(std::uint64_t& generation);
    // Linearize one final SDK invocation against locally observed revocation.
    // The callback performs no server calls or persistence.
    control::Submit submit_for_connection(std::uint64_t generation, const control::SdkWrite& write);
    bool matches_session(std::uint64_t generation, const std::string& session) const;

private:
    void run();
    const std::string listen_address_;
    const std::uint16_t requested_port_;
    const Clock receive_clock_;
    mutable std::mutex mutex_;
    // Caller holds mutex_; keep queue mutations unchanged when tracing is off.
    void discard_requests();
    void discard_results();
    struct Request { std::uint64_t generation, received_ms, trace_id, started_ms; std::string line; };
    struct Reply { std::uint64_t generation, trace_id; std::string line; };
    std::deque<Request> requests_;
    std::deque<Reply> results_;
    control::ScheduleTrace* trace_ = nullptr;
    std::uint64_t next_trace_id_ = 0;
    std::uint64_t generation_;
    std::uint64_t disconnect_generation_;
    bool connected_;
    std::string session_token_;
    bool disconnect_pending_;
    bool started_;
    bool stopping_;
    bool drop_requested_;
    int listen_fd_;
    std::uint16_t bound_port_;
    std::thread worker_;
};
