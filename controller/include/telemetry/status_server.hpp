#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace control { class ScheduleTrace; }

// Read-only telemetry stream: uint32 network-order length + JSON object bytes.
// No controller SDK or motion-control dependency is used here. This prototype
// has no authentication; bind only to a trusted interface, never the public
// Internet. publish() checks size and outer braces only, not JSON validity.
class StatusServer {
public:
    static const std::size_t kMaxMessageBytes = 1024 * 1024;

    // The listen address must be an explicit IPv4 address (for example
    // "127.0.0.1" or "0.0.0.0"). Port zero requests an ephemeral test port.
    explicit StatusServer(const std::string& listen_address, std::uint16_t port);
    ~StatusServer();

    StatusServer(const StatusServer&) = delete;
    StatusServer& operator=(const StatusServer&) = delete;

    void set_trace(control::ScheduleTrace* trace); // before start only
    void start();
    void stop();
    std::uint64_t trace_instance() const { return trace_instance_; }

    // Stores a complete JSON object for the network thread to publish.
    // Returns false for oversized or obviously non-object input. JSON syntax
    // inside the braces is the caller's responsibility.
    bool publish(const std::string& json_object);

    std::uint16_t bound_port() const;

private:
    void run();
    bool send_frame(int client_fd, const std::string& payload);

    const std::string listen_address_;
    const std::uint16_t requested_port_;
    mutable std::mutex mutex_;
    std::string latest_json_;
    std::uint64_t sequence_;
    std::uint16_t bound_port_;
    int listen_fd_;
    int wake_fd_;
    bool started_;
    bool stopping_;
    std::thread worker_;
    control::ScheduleTrace* trace_ = nullptr;
    std::uint64_t trace_instance_ = 0;
};
