#include "status_server.hpp"

#include <arpa/inet.h>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>
#include <string>

static bool recv_exact(int fd, char* output, std::size_t size) {
    std::size_t offset = 0;
    while (offset < size) {
        const ssize_t count = ::recv(fd, output + offset, size - offset, 0);
        if (count <= 0) return false;
        offset += static_cast<std::size_t>(count);
    }
    return true;
}

static std::string recv_frame(int fd) {
    std::uint32_t length = 0;
    assert(recv_exact(fd, reinterpret_cast<char*>(&length), sizeof(length)));
    const auto size = ntohl(length);
    assert(size > 0 && size <= StatusServer::kMaxMessageBytes);
    std::string frame(size, '\0');
    assert(recv_exact(fd, &frame[0], frame.size()));
    return frame;
}

static void test_unread_peer_skips_unsent_snapshots() {
    StatusServer server("127.0.0.1", 0);
    server.start();
    const int client = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(client >= 0);
    const int window_bytes = 32 * 1024;
    const timeval timeout = {2, 0};
    assert(::setsockopt(client, SOL_SOCKET, SO_RCVBUF, &window_bytes, sizeof(window_bytes)) == 0);
    assert(::setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in address = {};
    address.sin_family = AF_INET;
    address.sin_port = htons(server.bound_port());
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(::connect(client, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);

    const std::string handshake = "{\"ready\":true}";
    bool ready = false;
    for (int i = 0; i < 10 && !ready; ++i) {
        assert(server.publish(handshake));
        pollfd input = {client, POLLIN, 0};
        ready = ::poll(&input, 1, 20) == 1;
    }
    assert(ready && recv_frame(client) == handshake);

    // The client does not read during the burst. The aggregate payload is
    // deliberately larger than the receive window and normal TCP buffers.
    const int last = 31;
    const std::string padding = ",\"padding\":\"" + std::string(768 * 1024, 'x') + "\"}";
    for (int i = 0; i < last; ++i) {
        assert(server.publish("{\"sequence\":" + std::to_string(i) + padding));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    assert(server.publish("{\"sequence\":" + std::to_string(last) + "}"));
    int previous = -1;
    int received = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (previous < last && std::chrono::steady_clock::now() < deadline) {
        const std::string frame = recv_frame(client);
        if (frame == handshake) continue;
        assert(frame.compare(0, 12, "{\"sequence\":") == 0);
        const int sequence = std::stoi(frame.substr(12));
        assert(previous < sequence && sequence <= last);
        assert(frame == "{\"sequence\":" + std::to_string(sequence) + (sequence == last ? "}" : padding));
        previous = sequence;
        ++received;
    }
    assert(previous == last && received > 1 && received < last + 1);
    std::printf("X5 status TCP unread peer: published=%d complete=%d gaps=%d resumed=%d\n",
                last + 1, received, last + 1 - received, previous);
    ::close(client);
    server.stop();
}

int main() {
    StatusServer server("127.0.0.1", 0);
    assert(!server.publish("[1,2,3]"));
    assert(!server.publish(std::string(StatusServer::kMaxMessageBytes + 1, 'x')));
    server.start();
    assert(server.bound_port() != 0);

    const int client = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(client >= 0);
    sockaddr_in address;
    std::memset(&address, 0, sizeof(address));
    address.sin_family = AF_INET;
    address.sin_port = htons(server.bound_port());
    assert(::inet_pton(AF_INET, "127.0.0.1", &address.sin_addr) == 1);
    assert(::connect(client, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    assert(server.publish("{\"state\":\"ready\"}"));

    std::uint32_t network_length = 0;
    assert(recv_exact(client, reinterpret_cast<char*>(&network_length), sizeof(network_length)));
    const std::uint32_t length = ntohl(network_length);
    assert(length == std::string("{\"state\":\"ready\"}").size());
    std::string payload(length, '\0');
    assert(recv_exact(client, &payload[0], payload.size()));
    assert(payload == "{\"state\":\"ready\"}");

    // A reconnect starts at the current publish sequence and must not replay
    // the cached state from before the new client connected.
    ::close(client);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    const int reconnect = ::socket(AF_INET, SOCK_STREAM, 0);
    assert(reconnect >= 0);
    assert(::connect(reconnect, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    pollfd no_old_frame;
    no_old_frame.fd = reconnect;
    no_old_frame.events = POLLIN;
    no_old_frame.revents = 0;
    assert(::poll(&no_old_frame, 1, 100) == 0);

    assert(server.publish("{\"state\":\"updated\"}"));
    assert(recv_exact(reconnect, reinterpret_cast<char*>(&network_length), sizeof(network_length)));
    const std::uint32_t second_length = ntohl(network_length);
    std::string second(second_length, '\0');
    assert(recv_exact(reconnect, &second[0], second.size()));
    assert(second == "{\"state\":\"updated\"}");

    // Exercise the real TCP framing at a steady 200 Hz. The old 100 ms
    // polling loop would keep only the last of roughly twenty publications.
    const int frames = 400;
    const auto start = std::chrono::steady_clock::now();
    std::thread producer([&]() {
        for (int i = 0; i < frames; ++i) {
            std::this_thread::sleep_until(start + std::chrono::milliseconds(5 * (i + 1)));
            assert(server.publish("{\"sequence\":" + std::to_string(i) + "}"));
        }
    });
    int received = 0, previous = -1;
    while (previous < frames - 1) {
        pollfd input = {reconnect, POLLIN, 0};
        assert(::poll(&input, 1, 1000) == 1);
        assert(recv_exact(reconnect, reinterpret_cast<char*>(&network_length), sizeof(network_length)));
        const auto size = ntohl(network_length);
        assert(size >= 14 && size <= 17);
        std::string frame(size, '\0');
        assert(recv_exact(reconnect, &frame[0], frame.size()));
        assert(frame.compare(0, 12, "{\"sequence\":") == 0);
        const int sequence = std::stoi(frame.substr(12));
        assert(sequence > previous && sequence < frames);
        previous = sequence;
        ++received;
    }
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    producer.join();
    const double rate = received / elapsed;
    std::printf("200 Hz TCP test: %d/%d frames, %.2f frames/s\n", received, frames, rate);
    assert(rate >= 160.0);

    server.stop();
    char byte;
    assert(::recv(reconnect, &byte, 1, 0) == 0);
    ::close(reconnect);
    test_unread_peer_skips_unsent_snapshots();
    return 0;
}
