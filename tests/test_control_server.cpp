#include "control_server.hpp"

#include <arpa/inet.h>
#include <cassert>
#include <chrono>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

static int connect_to(ControlServer& s, std::string* token = NULL) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0); assert(fd >= 0);
    sockaddr_in a; std::memset(&a, 0, sizeof(a)); a.sin_family = AF_INET;
    a.sin_port = htons(s.bound_port()); assert(::inet_pton(AF_INET, "127.0.0.1", &a.sin_addr) == 1);
    assert(::connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof(a)) == 0);
    std::string hello; char ch=0;
    while (ch!='\n') { assert(::recv(fd,&ch,1,0)==1); hello.push_back(ch); assert(hello.size()<64); }
    assert(hello.substr(0,6)=="HELLO " && hello.size()==39);
    if (token) *token=hello.substr(6,32);
    return fd;
}
static bool wait_pop(ControlServer& s, std::string& out, std::uint64_t& generation) {
    for (int i = 0; i < 100; ++i) { if (s.try_pop(out, generation)) return true; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    return false;
}
static bool wait_disconnect(ControlServer& s, std::uint64_t& generation) {
    for (int i = 0; i < 100; ++i) { if (s.take_disconnect(generation)) return true; std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
    return false;
}
int main() {
    bool rejected = false;
    try { ControlServer unsafe(0, "0.0.0.0"); } catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    ControlServer s(0); s.start(); assert(s.bound_port() != 0);
    std::string first_token;
    int fd = connect_to(s, &first_token);
    assert(::send(fd, "HEL", 3, 0) == 3);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    assert(::send(fd, "LO\nNEXT\n", 8, 0) == 8);
    std::string line; std::uint64_t generation = 0;
    assert(wait_pop(s, line, generation) && line == "HELLO\n");
    assert(s.matches_session(generation, first_token));
    unsigned writes = 0;
    const auto sdk_write = [&] { ++writes; return true; };
    assert(s.submit_for_connection(generation+1,sdk_write)==control::Submit::RejectedBeforeSend);
    assert(s.submit_for_connection(generation,sdk_write)==control::Submit::Accepted && writes==1);
    assert(!s.matches_session(generation, "stale"));
    assert(wait_pop(s, line, generation) && line == "NEXT\n");
    assert(!s.try_pop(line, generation));
    assert(::send(fd, "RESP\n", 5, 0) == 5);
    assert(wait_pop(s, line, generation));
    assert(s.send_result("OK\n", generation));
    pollfd p = {fd, POLLIN, 0}; assert(::poll(&p, 1, 500) == 1);
    char reply[3]; assert(::recv(fd, reply, 3, 0) == 3 && std::string(reply, 3) == "OK\n");
    ::close(fd); assert(wait_disconnect(s, generation));
    assert(!s.matches_session(generation, first_token));

    std::string second_token; fd = connect_to(s, &second_token);
    assert(second_token != first_token);
    std::string too_long(ControlServer::kMaxLineBytes, 'x');
    assert(::send(fd, too_long.data(), too_long.size(), 0) == static_cast<ssize_t>(too_long.size()));
    assert(wait_disconnect(s, generation)); ::close(fd);

    fd = connect_to(s); assert(::send(fd, "STALE\n", 6, 0) == 6);
    ::close(fd);
    std::uint64_t stale_generation = 0;
    assert(wait_disconnect(s, stale_generation));
    fd = connect_to(s);
    assert(!s.try_pop(line, generation)); // queued request was cleared on disconnect
    assert(!s.send_result("OLD\n", stale_generation));
    pollfd nothing = {fd, POLLIN, 0}; assert(::poll(&nothing, 1, 100) == 0);
    assert(::send(fd, "BYE\n", 4, 0) == 4);
    assert(wait_pop(s, line, generation) && line == "BYE\n");
    s.revoke_current_session();
    assert(s.submit_for_connection(generation,sdk_write)==control::Submit::RejectedBeforeSend && writes==1);
    s.stop();
    p.fd = fd; p.events = POLLIN; p.revents = 0;
    assert(::poll(&p, 1, 500) == 1);
    ::close(fd);
    return 0;
}
