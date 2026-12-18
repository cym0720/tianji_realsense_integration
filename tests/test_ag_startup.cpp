#include "ag_startup.hpp"
#include <cassert>
#include <sstream>
#include <vector>

struct TestBus : AgRegisters {
    std::vector<unsigned short> states;
    unsigned int i = 0, writes = 0;
    bool write_ok = true;
    bool read(unsigned short reg, unsigned short& value) {
        assert(reg == 0x200);
        if (i >= states.size()) return false;
        value = states[i++]; return true;
    }
    bool write(unsigned short reg, unsigned short value) {
        assert(reg == 0x100 && value == 1); ++writes; return write_ok;
    }
    void pause_ms(unsigned int) {}
};

int main() {
    std::ostringstream log;
    TestBus ready; ready.states = {1};
    assert(ensure_ag_initialized(ready, log) && ready.writes == 0);
    TestBus cold; cold.states = {0, 2, 1};
    assert(ensure_ag_initialized(cold, log) && cold.writes == 1);
    TestBus busy; busy.states = {2, 1};
    assert(ensure_ag_initialized(busy, log) && busy.writes == 0);
    TestBus ambiguous; ambiguous.states = {0, 1, 1};
    assert(!ensure_ag_initialized(ambiguous, log, 2) && ambiguous.writes == 1);
    TestBus failed; failed.states = {0}; failed.write_ok = false;
    assert(!ensure_ag_initialized(failed, log) && failed.writes == 1);
    TestBus bad; bad.states = {7};
    assert(!ensure_ag_initialized(bad, log) && bad.writes == 0);
}
