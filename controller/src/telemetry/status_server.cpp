#include "status_server.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <unistd.h>

namespace {

void close_fd(int& fd) {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

bool set_nonblocking(int fd) {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    return flags >= 0 && ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

}  // namespace

StatusServer::StatusServer(const std::string& listen_address, std::uint16_t port)
    : listen_address_(listen_address), requested_port_(port), sequence_(0),
      bound_port_(0), listen_fd_(-1), started_(false), stopping_(false) {
    if (listen_address_.empty()) {
        throw std::invalid_argument("listen address must be explicit");
    }
}

StatusServer::~StatusServer() { stop(); }

void StatusServer::start() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (started_) throw std::logic_error("status server already started");

    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
    int reuse = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    sockaddr_in address;
    std::memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_port = htons(requested_port_);
    if (::inet_pton(AF_INET, listen_address_.c_str(), &address.sin_addr) != 1) {
        ::close(fd);
        throw std::invalid_argument("listen address must be an IPv4 literal");
    }
    if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0 ||
        ::listen(fd, 1) < 0 || !set_nonblocking(fd)) {
        const int error = errno;
        ::close(fd);
        throw std::runtime_error(std::string("bind/listen: ") + std::strerror(error));
    }
    socklen_t address_size = sizeof(address);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &address_size) < 0) {
        const int error = errno;
        ::close(fd);
        throw std::runtime_error(std::string("getsockname: ") + std::strerror(error));
    }
    listen_fd_ = fd;
    bound_port_ = ntohs(address.sin_port);
    stopping_ = false;
    started_ = true;
    try {
        worker_ = std::thread(&StatusServer::run, this);
    } catch (...) {
        close_fd(listen_fd_);
        started_ = false;
        throw;
    }
}

void StatusServer::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!started_) return;
        stopping_ = true;
    }
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    close_fd(listen_fd_);
    started_ = false;
}

bool StatusServer::publish(const std::string& json_object) {
    if (json_object.size() > kMaxMessageBytes) return false;
    std::string::size_type first = json_object.find_first_not_of(" \t\r\n");
    std::string::size_type last = json_object.find_last_not_of(" \t\r\n");
    if (first == std::string::npos || json_object[first] != '{' || json_object[last] != '}') {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    latest_json_ = json_object;
    ++sequence_;
    return true;
}

std::uint16_t StatusServer::bound_port() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return bound_port_;
}

bool StatusServer::send_frame(int client_fd, const std::string& payload) {
    const std::uint32_t network_length = htonl(static_cast<std::uint32_t>(payload.size()));
    const char* parts[2] = {reinterpret_cast<const char*>(&network_length), payload.data()};
    std::size_t lengths[2] = {sizeof(network_length), payload.size()};
    std::size_t part = 0;
    std::size_t offset = 0;
    const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(500);

    while (part < 2) {
        const ssize_t sent = ::send(client_fd, parts[part] + offset, lengths[part] - offset,
                                    MSG_DONTWAIT | MSG_NOSIGNAL);
        if (sent > 0) {
            offset += static_cast<std::size_t>(sent);
            if (offset == lengths[part]) { ++part; offset = 0; }
            continue;
        }
        if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) return false;
        if (std::chrono::steady_clock::now() >= deadline) return false;
        pollfd descriptor;
        descriptor.fd = client_fd;
        descriptor.events = POLLOUT;
        descriptor.revents = 0;
        const int result = ::poll(&descriptor, 1, 50);
        if (result < 0 && errno != EINTR) return false;
        if (result > 0 && (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) return false;
    }
    return true;
}

void StatusServer::run() {
    int client_fd = -1;
    std::uint64_t sent_sequence = 0;
    while (true) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopping_) break;
        }
        if (client_fd < 0) {
            pollfd descriptor;
            descriptor.fd = listen_fd_;
            descriptor.events = POLLIN;
            descriptor.revents = 0;
            const int ready = ::poll(&descriptor, 1, 100);
            if (ready < 0 && errno != EINTR) break;
            if (ready <= 0 || !(descriptor.revents & POLLIN)) continue;
            client_fd = ::accept(listen_fd_, NULL, NULL);
            if (client_fd < 0) continue;
            if (!set_nonblocking(client_fd)) { close_fd(client_fd); continue; }
            // A new peer may only receive publications made after accept.
            // Replaying the cached state would refresh its host receive time
            // and make old telemetry look current.
            {
                std::lock_guard<std::mutex> lock(mutex_);
                sent_sequence = sequence_;
            }
        }

        std::string message;
        std::uint64_t current_sequence;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            message = latest_json_;
            current_sequence = sequence_;
        }
        if (!message.empty() && current_sequence != sent_sequence) {
            if (!send_frame(client_fd, message)) {
                close_fd(client_fd);
                continue;
            }
            sent_sequence = current_sequence;
            continue;
        }

        // Detect a closed peer even when no new state has been published.
        pollfd descriptor;
        descriptor.fd = client_fd;
        descriptor.events = POLLIN;
        descriptor.revents = 0;
        const int ready = ::poll(&descriptor, 1, 100);
        if (ready > 0 && descriptor.revents) {
            // The protocol is one-way. Any client input or socket error ends
            // this session; no inbound command is parsed or executed.
            close_fd(client_fd);
        }
    }
    close_fd(client_fd);
}
