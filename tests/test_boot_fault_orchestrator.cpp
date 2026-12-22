#include "boot_fault_orchestrator.hpp"

#include <cassert>
#include <sstream>
#include <vector>

using namespace boot_fault_retry;
using namespace boot_fault_orchestrator;

namespace {
Snapshot healthy() {
    Snapshot s = {};
    s.left.fresh = s.right.fresh = true;
    s.left.mode = s.right.mode = 1;
    for (unsigned int i = 0; i < kServoCount; ++i) {
        s.left.servos[i].read_ok = true;
        s.right.servos[i].read_ok = true;
    }
    return s;
}

Snapshot faulted(std::uint8_t mask = kLeftArmMask | kRightArmMask) {
    Snapshot s = healthy();
    ArmSnapshot* arms[] = {&s.left, &s.right};
    for (unsigned int arm = 0; arm < 2; ++arm) {
        if (!(mask & (1u << arm))) continue;
        arms[arm]->mode = 100;
        arms[arm]->arm_error = 2;
        arms[arm]->servos[3].code = kAllowedServoFault;
    }
    return s;
}

struct Fake {
    std::vector<Snapshot> snapshots;
    std::vector<unsigned int> waits;
    std::vector<std::uint8_t> masks;
    std::size_t next_snapshot;
    bool clear_ok;

    Fake() : next_snapshot(0), clear_ok(true) {}
    Snapshot snapshot() {
        const std::size_t i = next_snapshot++;
        assert(i < snapshots.size());
        return snapshots[i];
    }
    Ops ops() {
        Ops o;
        o.snapshot = [this]() { return snapshot(); };
        o.wait_seconds = [this](unsigned int n) { waits.push_back(n); };
        o.clear = [this](std::uint8_t m) { masks.push_back(m); return clear_ok; };
        return o;
    }
};
}

int main() {
    {
        Fake f; f.snapshots.push_back(healthy()); std::ostringstream log;
        Result r = run(f.ops(), log);
        assert(r.status == Status::Success && f.waits.empty() && f.masks.empty());
    }
    {
        Fake f; f.snapshots.push_back(faulted()); f.snapshots.push_back(healthy());
        std::ostringstream log; Result r = run(f.ops(), log);
        assert(r.status == Status::Success);
        assert(f.waits.size() == 1 && f.waits[0] == 10 && f.masks.empty());
    }
    {
        Fake f;
        f.snapshots.push_back(faulted());
        f.snapshots.push_back(faulted()); f.snapshots.push_back(faulted());
        f.snapshots.push_back(faulted()); f.snapshots.push_back(faulted());
        f.snapshots.push_back(faulted()); f.snapshots.push_back(faulted());
        f.snapshots.push_back(faulted()); f.snapshots.push_back(faulted());
        f.snapshots.push_back(faulted());
        std::ostringstream log; Result r = run(f.ops(), log);
        assert(r.status == Status::Exhausted && r.clears_attempted == 3);
        assert((f.waits == std::vector<unsigned int>{10, 20, 30}));
        assert(f.masks.size() == 3);
        assert(f.masks[0] == (kLeftArmMask | kRightArmMask));
    }
    {
        Fake f; Snapshot s = faulted();
        s.right.servos[0].code = 17;
        f.snapshots.push_back(s); std::ostringstream log;
        Result r = run(f.ops(), log);
        assert(r.status == Status::InvalidSnapshot && f.waits.empty() && f.masks.empty());
        assert(log.str().find("mixed or unknown fault") != std::string::npos);
    }
    {
        Fake f; f.clear_ok = false;
        f.snapshots.push_back(faulted()); f.snapshots.push_back(faulted());
        std::ostringstream log; Result r = run(f.ops(), log);
        assert(r.status == Status::ClearResultUnknown && r.clears_attempted == 1);
        assert(f.waits.size() == 1 && f.masks.size() == 1);
        assert(f.next_snapshot == 2);
    }
}
