// R05: run this same loopback experiment against D1 and D2. The lock
// serializes commit and revoke; the measurement does not change that order.
#include "control_server.hpp"
#include "schedule_trace.hpp"
#include <arpa/inet.h>
#include <cassert>
#include <chrono>
#include <fstream>
#include <iostream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

using namespace control;
int main(int argc, char** argv) {
    ScheduleTrace trace(2048);
    ControlServer server(0);
    server.set_trace(&trace);
    server.start();
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    assert(fd >= 0);
    timeval timeout = {2, 0};
    assert(setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);
    sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(server.bound_port());
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    assert(connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    std::string hello;
    for (char ch = 0; ch != '\n';) { assert(recv(fd, &ch, 1, 0) == 1); hello += ch; }
    assert(hello.compare(0, 6, "HELLO ") == 0);
    const std::string token = hello.substr(6, 32), line = "BEGIN " + token + "\n";
    assert(server.matches_session(1, token));
    for (int i = 0; i < 10; ++i) {
        std::uint64_t started = 0, generation = 0, received_ms = 0, id = 0;
        assert(server.submit_for_connection(1, [&] {
            started = trace_us();
            assert(send(fd, line.data(), line.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(line.size()));
            std::this_thread::sleep_for(std::chrono::milliseconds(180));
            return true;
        }) == Submit::Accepted);
        std::string got;
        while (!server.try_pop(got, generation, &received_ms, &id)) {
            assert(trace_us() - started < 2000000);
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        const auto popped = trace_us();
        assert(got == line && generation == 1 && popped - started >= 180000);
        trace.record("probe_client_send", started, 0, generation, id);
        trace.record("request_dequeued", popped, (popped / 1000 - received_ms) * 1000, generation, id);
        std::cout << "client_send_to_dequeue_us=" << popped - started << '\n';
    }
    // FIN plus another request during an in-flight SDK callback. This callback
    // stands in for a blocking vendor SDK call and must not call the server.
    // Do not infer that EOF revocation takes effect at the client's FIN time.
    std::uint64_t sent_at = 0, returned_at = 0, revoked_at = 0, disconnected_generation = 0;
    unsigned commits = 0;
    assert(server.submit_for_connection(1, [&] {
        ++commits;
        sent_at = trace_us();
        assert(send(fd, line.data(), line.size(), MSG_NOSIGNAL) == static_cast<ssize_t>(line.size()));
        assert(shutdown(fd, SHUT_WR) == 0);
        std::this_thread::sleep_for(std::chrono::milliseconds(180));
        returned_at = trace_us();
        return true;
    }) == Submit::Accepted);
    while (!server.take_disconnect(disconnected_generation)) {
        assert(trace_us() - sent_at < 2000000);
        std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    revoked_at = trace_us();
    std::string old;
    std::uint64_t gen = 0;
    assert(disconnected_generation == 1 && !server.try_pop(old, gen));
    assert(server.submit_for_connection(1, [&] { ++commits; return true; }) == Submit::RejectedBeforeSend);
    assert(commits == 1 && revoked_at >= returned_at);
    std::cout << "injected_fin_to_observed_disconnect_us=" << revoked_at - sent_at
              << " sdk_callback_us=" << returned_at - sent_at << " sdk_commits=" << commits << '\n';
    // Explicit revoke remains fenced as well.
    server.revoke_current_session();
    assert(server.submit_for_connection(1, [] { assert(false); return false; }) == Submit::RejectedBeforeSend);
    close(fd);
    server.stop();
    if (argc == 2) {
        std::ofstream out(argv[1]);
        trace.dump(out);
        out.close();
        assert(out);
    }
}
