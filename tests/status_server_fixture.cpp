#include "status_server.hpp"

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    const int port = std::atoi(argv[1]);
    if (port <= 0 || port > 65535) return 2;

    try {
        StatusServer server("127.0.0.1", static_cast<std::uint16_t>(port));
        server.start();
        std::cout << "READY " << server.bound_port() << std::endl;

        // Give the Python client time to connect; the server deliberately
        // sends only publications made after accept.
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        if (!server.publish("{\"sequence\":42,\"source\":\"cpp_fixture\"}")) return 3;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        if (!server.publish("{\"sequence\":43,\"source\":\"cpp_fixture\"}")) return 4;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        server.stop();
    } catch (const std::exception& error) {
        std::cerr << error.what() << std::endl;
        return 5;
    }
    return 0;
}
