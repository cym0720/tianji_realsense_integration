#pragma once
#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <ostream>
#include <vector>

namespace control {
inline std::uint64_t trace_us() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
}

// Optional fixed-capacity flight recorder. Never wait on another recorder,
// allocate, or perform I/O on the scheduling path.
class ScheduleTrace {
public:
    explicit ScheduleTrace(std::size_t capacity) : events_(capacity) {}
    void record(const char* name, std::uint64_t at, std::uint64_t elapsed = 0,
                std::uint64_t generation = 0, std::uint64_t id = 0, std::uint64_t sequence = 0) {
        if (events_.empty()) return;
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock) { dropped_.fetch_add(1, std::memory_order_relaxed); return; }
        events_[written_ % events_.size()] = {name, at, elapsed, generation, id, sequence};
        ++written_;
    }
    // Call only after the producer threads have stopped.
    void dump(std::ostream& out) const {
        const std::uint64_t first = written_ > events_.size() ? written_ - events_.size() : 0;
        out << "# overwritten=" << first << '\n';
        out << "# contention_dropped=" << dropped_.load(std::memory_order_relaxed) << '\n';
        out << "event,at_us,duration_us,generation,id,sequence\n";
        for (auto i = first; i < written_; ++i) {
            const auto& e = events_[i % events_.size()];
            out << e.name << ',' << e.at_us << ',' << e.duration_us << ',' << e.generation << ','
                << e.id << ',' << e.sequence << '\n';
        }
    }
private:
    struct Event {
        const char* name; // static strings only
        std::uint64_t at_us, duration_us, generation, id, sequence;
    };
    std::mutex mutex_;
    std::vector<Event> events_;
    std::uint64_t written_ = 0;
    std::atomic<unsigned> dropped_{0};
};

class TraceStep {
public:
    TraceStep(ScheduleTrace* trace, const char* phase, std::uint64_t generation = 0,
              std::uint64_t id = 0, std::uint64_t sequence = 0)
        : trace_(trace), phase_(phase), started_(trace ? trace_us() : 0),
          generation_(generation), id_(id), sequence_(sequence) {}
    ~TraceStep() {
        if (trace_) {
            const auto end = trace_us();
            trace_->record(phase_, end, end - started_, generation_, id_, sequence_);
        }
    }
    TraceStep(const TraceStep&) = delete;
    TraceStep& operator=(const TraceStep&) = delete;
private:
    ScheduleTrace* trace_;
    const char* phase_;
    std::uint64_t started_, generation_, id_, sequence_;
};
}
