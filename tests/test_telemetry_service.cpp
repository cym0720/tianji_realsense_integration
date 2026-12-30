#include "telemetry_service.hpp"
#include <cassert>
#include <cstring>
#include <memory>
#include <limits>
#include <string>
struct Reader : TelemetryReader {
    int serial; bool valid, invalid_values;
    Reader() : serial(1), valid(true), invalid_values(false) {}
    bool read_arms(DCSS& d) {
        if (!valid) return false;
        std::memset(&d, 0, sizeof(d));
        d.m_Out[0].m_OutFrameSerial = d.m_Out[1].m_OutFrameSerial = serial;
        if (invalid_values) d.m_Out[0].m_FB_Joint_Pos[0] = std::numeric_limits<float>::quiet_NaN();
        return true;
    }
};
struct Publisher : TelemetryPublisher {
    std::string latest;
    bool publish(const std::string& value) { latest = value; return true; }
};
struct Gripper : AgRegisters {
    bool ok;
    explicit Gripper(bool good) : ok(good) {}
    bool read(unsigned short reg, unsigned short& value) {
        if (!ok) return false;
        value = reg == 0x0200 ? 1 : (reg == 0x0202 ? 1000 : 0);
        return true;
    }
    bool write(unsigned short, unsigned short) { assert(false); return false; }
    void pause_ms(unsigned int) {}
};
int main() {
    Reader reader; Publisher publisher; std::uint64_t now = 1000000000ULL;
    AgMonitor::BusFactory left = []() { return std::unique_ptr<AgRegisters>(new Gripper(false)); };
    AgMonitor::BusFactory right = []() { return std::unique_ptr<AgRegisters>(new Gripper(true)); };
    TelemetryService service(reader, publisher, left, right, [&]() { return now; });
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":null,\"right\":null}") != std::string::npos);
    assert(publisher.latest.find("\"grippers\":{\"left\":null,\"right\":{") != std::string::npos);
    reader.invalid_values = true;
    ++reader.serial; now += 10000000;
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":null,\"right\":{") != std::string::npos);
    reader.invalid_values = false;
    ++reader.serial; now += 10000000;
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":{") != std::string::npos);
    // No tick during this gap; first packet after the gap only seeds the baseline.
    now += 3000000000ULL; ++reader.serial;
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":null,\"right\":null}") != std::string::npos);
    ++reader.serial; now += 10000000;
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":{") != std::string::npos);
    reader.valid = false; now += 3000000000ULL;
    assert(service.tick());
    assert(publisher.latest.find("\"arms\":{\"left\":null,\"right\":null}") != std::string::npos);
}
