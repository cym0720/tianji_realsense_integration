#include "ag_monitor.hpp"
#include <cassert>
#include <memory>

struct Fake : AgRegisters {
    bool good;
    unsigned reads;
    unsigned writes;
    unsigned short init;

    Fake(bool ok, unsigned short initial = 1)
        : good(ok), reads(0), writes(0), init(initial) {}

    bool read(unsigned short reg, unsigned short& value) {
        ++reads;
        if (!good) return false;
        value = reg == 0x0200 ? init : (reg == 0x0201 ? 4 : 123);
        return true;
    }
    bool write(unsigned short, unsigned short) { ++writes; return true; }
    void pause_ms(unsigned int) {}
};

int main() {
    Fake* left_bus = 0;
    Fake* right_bus = 0;
    unsigned left_factories = 0;
    unsigned right_factories = 0;

    AgMonitor left([&]() {
        ++left_factories;
        std::unique_ptr<Fake> bus(new Fake(left_factories != 1, 0));
        left_bus = bus.get();
        return std::unique_ptr<AgRegisters>(bus.release());
    }, []() { return true; }, 10, 40, 20);

    AgMonitor right([&]() {
        ++right_factories;
        std::unique_ptr<Fake> bus(new Fake(true));
        right_bus = bus.get();
        return std::unique_ptr<AgRegisters>(bus.release());
    }, []() { return true; }, 10, 40, 20);

    left.tick(0);
    right.tick(0);
    assert(!left.snapshot().online);
    assert(left.snapshot().outcome_unknown);
    assert(left.snapshot().initialization == AgInitKnowledge::UNKNOWN);
    assert(right.snapshot().online && right.snapshot().position == 123);
    assert(right.snapshot().received_at_ms == 0 && !right.snapshot().stale);

    right_bus->good = false;
    right.tick(21);
    assert(right.snapshot().stale);
    left.tick(9);
    assert(left_factories == 1);
    left.tick(10);
    assert(left.snapshot().online);
    assert(left.snapshot().initialization == AgInitKnowledge::NEEDS_INIT);
    assert(!left.snapshot().outcome_unknown);
    assert(left_bus->writes == 0);

    unsigned creates = 0;
    unsigned reads = 0;
    AgMonitor unsafe([&]() {
        ++creates;
        struct Delayed : AgRegisters {
            unsigned* read_count;
            explicit Delayed(unsigned* count) : read_count(count) {}
            bool read(unsigned short, unsigned short&) { ++*read_count; return false; }
            bool write(unsigned short, unsigned short) { return false; }
            void pause_ms(unsigned int) {}
        };
        return std::unique_ptr<AgRegisters>(new Delayed(&reads));
    }, []() { return false; }, 5, 20);
    unsafe.tick(0);
    unsafe.tick(5);
    unsafe.tick(100);
    assert(creates == 1 && reads == 1);
    assert(unsafe.snapshot().outcome_unknown);

    AgMonitor throwing_factory([]() -> std::unique_ptr<AgRegisters> {
        throw 1;
    }, []() { throw 2; return true; }, 5, 20);
    throwing_factory.tick(0);
    throwing_factory.tick(5);
    assert(!throwing_factory.snapshot().online);
    assert(throwing_factory.snapshot().outcome_unknown);
}
