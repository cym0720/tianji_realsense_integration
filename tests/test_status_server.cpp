#include "status_server.hpp"

#include <arpa/inet.h>
#include <cassert>
#include <chrono>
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

    server.stop();
    char byte;
    assert(::recv(reconnect, &byte, 1, 0) == 0);
    ::close(reconnect);
    return 0;
}
