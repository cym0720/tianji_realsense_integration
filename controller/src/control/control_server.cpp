#include "control_server.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <chrono>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>
#include <time.h>

namespace {
std::uint64_t monotonic_ms() { timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return std::uint64_t(t.tv_sec)*1000 + t.tv_nsec/1000000; }
void close_fd(int& fd) { if (fd >= 0) { ::close(fd); fd = -1; } }
bool random_token(std::string& token) {
    unsigned char bytes[16]; int fd=::open("/dev/urandom", O_RDONLY | O_CLOEXEC);
    if(fd<0) return false;
    std::size_t done=0;
    while(done<sizeof(bytes)) {
        const ssize_t n=::read(fd,bytes+done,sizeof(bytes)-done);
        if(n<0 && errno==EINTR) continue;
        if(n<=0) { ::close(fd); return false; }
        done+=static_cast<std::size_t>(n);
    }
    ::close(fd); static const char hex[]="0123456789abcdef"; token.clear();
    for(std::size_t i=0;i<sizeof(bytes);++i) { token.push_back(hex[bytes[i]>>4]); token.push_back(hex[bytes[i]&15]); }
    return true;
}
bool nonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}
}

ControlServer::ControlServer(std::uint16_t port, const std::string& address, Clock receive_clock)
    : listen_address_(address), requested_port_(port), receive_clock_(std::move(receive_clock)), generation_(0), disconnect_generation_(0),
      connected_(false), disconnect_pending_(false),
      started_(false), stopping_(false), drop_requested_(false), listen_fd_(-1), bound_port_(0) {
    if (address != "127.0.0.1") throw std::invalid_argument("control server must bind to 127.0.0.1");
}
ControlServer::~ControlServer() { stop(); }

void ControlServer::start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (started_) throw std::logic_error("control server already started");
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    const int reuse=1;
    if (::setsockopt(fd,SOL_SOCKET,SO_REUSEADDR,&reuse,sizeof(reuse))<0) {
        const int e=errno; ::close(fd); throw std::runtime_error(std::string("setsockopt: ")+std::strerror(e));
    }
    sockaddr_in addr; std::memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET; addr.sin_port = htons(requested_port_);
    if (::inet_pton(AF_INET, listen_address_.c_str(), &addr.sin_addr) != 1) {
        ::close(fd); throw std::invalid_argument("listen address must be IPv4 literal");
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0 ||
        ::listen(fd, 1) < 0 || !nonblocking(fd)) {
        const int e = errno; ::close(fd);
        throw std::runtime_error(std::string("bind/listen: ") + std::strerror(e));
    }
    socklen_t n = sizeof(addr);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&addr), &n) < 0) {
        const int e = errno; ::close(fd);
        throw std::runtime_error(std::string("getsockname: ") + std::strerror(e));
    }
    listen_fd_ = fd; bound_port_ = ntohs(addr.sin_port); stopping_ = false; drop_requested_ = false;
    requests_.clear(); results_.clear(); disconnect_pending_ = false; started_ = true;
    try { worker_ = std::thread(&ControlServer::run, this); }
    catch (...) { close_fd(listen_fd_); started_ = false; throw; }
}

void ControlServer::stop() {
    { std::lock_guard<std::mutex> lock(mutex_); if (!started_) return; stopping_ = true; }
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_); close_fd(listen_fd_); started_ = false;
}
void ControlServer::discard_requests() {
    if (trace_) for (const auto& r : requests_) trace_->record("request_dropped", control::trace_us(), 0, r.generation, r.trace_id);
    requests_.clear();
}
void ControlServer::discard_results() {
    if (trace_) for (const auto& r : results_)
        if (r.trace_id) trace_->record("reply_dropped", control::trace_us(), 0, r.generation, r.trace_id);
    results_.clear();
}
void ControlServer::disconnect_client() { std::lock_guard<std::mutex> lock(mutex_); if (connected_) drop_requested_ = true; }
void ControlServer::disconnect_client(std::uint64_t generation) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (connected_ && generation_ == generation) { drop_requested_ = true; discard_requests(); }
}
std::uint16_t ControlServer::bound_port() const { std::lock_guard<std::mutex> lock(mutex_); return bound_port_; }
void ControlServer::revoke_current_session() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connected_) return;
    drop_requested_ = true;
    discard_requests();
    discard_results();
}
bool ControlServer::try_pop(std::string& line, std::uint64_t& generation, std::uint64_t* received_ms,
                            std::uint64_t* trace_id, std::uint64_t* started_ms) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (drop_requested_ || requests_.empty()) return false;
    generation = requests_.front().generation;
    if (received_ms) *received_ms = requests_.front().received_ms;
    if (trace_id) *trace_id = requests_.front().trace_id;
    if (started_ms) *started_ms = requests_.front().started_ms;
    line.swap(requests_.front().line); requests_.pop_front(); return true;
}
bool ControlServer::send_result(const std::string& line, std::uint64_t generation, std::uint64_t trace_id) {
    if (line.empty() || line.size() > kMaxLineBytes || line[line.size()-1] != '\n' ||
        line.find('\n') != line.size()-1 || line.find('\r') != std::string::npos) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!started_ || !connected_ || drop_requested_ || generation != generation_ || results_.size() >= kMaxPendingResults) return false;
    results_.push_back({generation_, trace_id, line});
    if (trace_ && trace_id) trace_->record("reply_queued", control::trace_us(), 0, generation, trace_id);
    return true;
}
control::Submit ControlServer::submit_for_connection(std::uint64_t generation, const control::SdkWrite& write) {
    const auto wanted = trace_ ? control::trace_us() : 0;
    std::lock_guard<std::mutex> lock(mutex_);
    if (trace_) {
        const auto acquired = control::trace_us();
        trace_->record("submit_lock_wait", acquired, acquired - wanted, generation);
    }
    if (!started_ || stopping_ || !connected_ || drop_requested_ || generation != generation_)
        return control::Submit::RejectedBeforeSend;
    // This call and generation revocation are ordered by mutex_. Do not
    // move the call outside the fence: checked is not the same as committed.
    control::TraceStep sdk(trace_, "connection_sdk_write", generation);
    return write() ? control::Submit::Accepted : control::Submit::OutcomeUnknown;
}
bool ControlServer::matches_session(std::uint64_t generation, const std::string& session) const {
    std::lock_guard<std::mutex> lock(mutex_);
    return connected_ && !drop_requested_ && generation==generation_ && session==session_token_;
}
bool ControlServer::take_disconnect(std::uint64_t& generation) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool value = disconnect_pending_;
    if (value) generation = disconnect_generation_;
    disconnect_pending_ = false; return value;
}

void ControlServer::run() {
    int client = -1;
    std::string input, output;
    std::uint64_t input_started_ms = 0;
    std::size_t output_offset = 0;
    std::uint64_t output_id = 0, output_generation = 0;
    while (true) {
        { std::lock_guard<std::mutex> lock(mutex_); if (stopping_) break; }
        if (client < 0) {
            bool pending;
            { std::lock_guard<std::mutex> lock(mutex_); pending = disconnect_pending_; }
            if (pending) { std::this_thread::sleep_for(std::chrono::milliseconds(5)); continue; }
            pollfd p = {listen_fd_, POLLIN, 0};
            if (::poll(&p, 1, 40) <= 0 || !(p.revents & POLLIN)) continue;
            client = ::accept(listen_fd_, NULL, NULL);
            if (client < 0) continue;
            if (!nonblocking(client)) { close_fd(client); continue; }
            std::string token;
            if (!random_token(token)) { close_fd(client); continue; }
            input.clear(); output = "HELLO " + token + "\n"; output_offset = 0; output_id = 0;
            std::lock_guard<std::mutex> lock(mutex_); ++generation_; session_token_ = token; connected_ = true;
        }
        bool drop = false;
        { std::lock_guard<std::mutex> lock(mutex_); drop = drop_requested_; }
        pollfd p = {client, static_cast<short>(POLLIN | (output.empty() ? 0 : POLLOUT)), 0};
        // Bound response wakeup latency while there is no socket activity.
        // This is not a real-time guarantee; runtime jitter is measured separately.
        const int ready = ::poll(&p, 1, 2);
        if (ready < 0 && errno != EINTR) drop = true;
        if (ready > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL))) drop = true;
        if (!drop && ready > 0 && (p.revents & POLLIN)) {
            char bytes[256];
            // Read the clock before recv: if scheduled across a handoff,
            // conservatively place this batch on the older side of it.
            const auto read_started_ms = receive_clock_ ? receive_clock_() : monotonic_ms();
            const ssize_t count = ::recv(client, bytes, sizeof(bytes), MSG_DONTWAIT);
            if (count == 0) drop = true;
            else if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) drop = true;
            else if (count > 0) {
                for (ssize_t i = 0; i < count && !drop; ++i) {
                    const char c = bytes[i];
                    if (input.empty()) input_started_ms = read_started_ms;
                    if (c == '\n') {
                        input.push_back(c);
                        const auto framed = trace_ ? control::trace_us() : 0;
                        std::lock_guard<std::mutex> lock(mutex_);
                        // Queue saturation disconnects the client; requests are never silently discarded.
                        if (drop_requested_ || requests_.size() >= kMaxPendingRequests) drop = true;
                        else {
                            const auto received = receive_clock_ ? receive_clock_() : monotonic_ms();
                            const auto id = trace_ ? ++next_trace_id_ : 0;
                            Request request{generation_, received, id, input_started_ms, {}};
                            request.line.swap(input); requests_.push_back(request);
                            if (trace_) {
                                const auto enqueued = control::trace_us();
                                trace_->record("request_framed", framed, 0, generation_, id);
                                trace_->record("request_enqueued", enqueued, 0, generation_, id);
                            }
                        }
                        input.clear();
                    } else if (c == '\r' || input.size() >= kMaxLineBytes - 1) drop = true;
                    else input.push_back(c);
                }
            }
        }
        if (!drop && output.empty()) {
            std::lock_guard<std::mutex> lock(mutex_);
            while (!results_.empty()) {
                output_generation = results_.front().generation;
                output_id = results_.front().trace_id;
                output.swap(results_.front().line); results_.pop_front();
                if (connected_ && output_generation == generation_) break;
                if (trace_ && output_id) trace_->record("reply_dropped", control::trace_us(), 0, output_generation, output_id);
                output.clear(); output_id = 0;
            }
            output_offset = 0;
        }
        if (!drop && !output.empty()) {
            const ssize_t sent = ::send(client, output.data() + output_offset, output.size() - output_offset,
                                         MSG_DONTWAIT | MSG_NOSIGNAL);
            if (sent > 0) {
                output_offset += static_cast<std::size_t>(sent);
                if (output_offset == output.size()) {
                    if (trace_ && output_id) trace_->record("reply_socket_written", control::trace_us(), 0, output_generation, output_id);
                    output.clear(); output_offset = 0; output_id = 0;
                }
            }
            else if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) drop = true;
        }
        if (drop) {
            close_fd(client); input.clear(); output.clear();
            std::lock_guard<std::mutex> lock(mutex_);
            connected_ = false; drop_requested_ = false; session_token_.clear();
            disconnect_generation_ = generation_; disconnect_pending_ = true;
            // Discard unclaimed requests and results; in-flight work is marked
            // unknown by the owner when it observes this generation's disconnect.
            if (trace_ && output_id) trace_->record("reply_dropped", control::trace_us(), 0, output_generation, output_id);
            output_id = 0;
            discard_requests();
            discard_results();
        }
    }
    close_fd(client);
    if (trace_) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (output_id) trace_->record("reply_dropped", control::trace_us(), 0, output_generation, output_id);
        // stop() previously left queues intact until start(); trace only.
        for (const auto& r : requests_) trace_->record("request_dropped", control::trace_us(), 0, r.generation, r.trace_id);
        for (const auto& r : results_) if (r.trace_id) trace_->record("reply_dropped", control::trace_us(), 0, r.generation, r.trace_id);
    }
}
