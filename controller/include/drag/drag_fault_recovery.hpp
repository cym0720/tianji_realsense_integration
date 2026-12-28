#pragma once
#include <cstdint>

namespace drag_svc {
// Evidence used only for the explicitly identified mode-entry error 6.
struct RecoveryObservation {
    bool fresh, advancing, button_released, stationary, queue_drained;
    int mode, error, serial;
    RecoveryObservation() : fresh(false), advancing(false), button_released(false),
        stationary(false), queue_drained(false), mode(-1), error(-1), serial(-1) {}
};

class DragFaultRecovery {
public:
    enum State { BLOCKED, OBSERVING, READY_TO_RESET, VERIFYING, RECOVERED, FAILED };
    DragFaultRecovery();
    void begin(int arm, bool mode_entry_failed, bool marker_owned);
    State observe(std::uint64_t now_ms, const RecoveryObservation (&arms)[2]);
    bool reset_sent(bool submitted, std::uint64_t now_ms);
    State state() const { return state_; }
private:
    State state_;
    int arm_;
    std::uint64_t stable_since_, deadline_, last_ms_;
    unsigned samples_;
    int serial_[2];
};
}
