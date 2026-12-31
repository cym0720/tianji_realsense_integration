#pragma once
#include "control_arbiter.hpp"
#include "control_protocol.hpp"
#include "control_executor.hpp"
#include <cstdint>
#include <functional>
#include <iosfwd>
#include <string>

namespace control {
class ScheduleTrace;
enum class GripperResult { Pending, Accepted, NotSent, Unknown };
// Owner-thread interface. Prepare and send report SDK submission, not arrival;
// snapshot/at_target must use advancing feedback, never SDK return values.
struct MotionOps {
    virtual ~MotionOps() {}
    virtual Snapshot snapshot(std::uint64_t now_ms) = 0;
    virtual const char* admission_block() const { return nullptr; }
    virtual void set_write_deadline(std::uint64_t) {}
    virtual bool begin_marker() = 0;
    virtual bool complete_marker() = 0;
    virtual bool prepare_position() = 0;
    virtual bool position_ready(std::uint64_t now_ms) = 0;
    virtual bool healthy(std::uint64_t now_ms) = 0;
    virtual bool handoff_passive_lost(std::uint64_t) const { return false; }
    virtual bool validate_target(const double target[2][7], std::uint64_t now_ms) = 0;
    virtual Submit send_target(const double target[2][7], std::uint64_t now_ms) = 0;
    virtual bool at_target(std::uint64_t now_ms) = 0;
    virtual bool motion_may_have_started() const = 0;
    virtual void request_stop() = 0;
    virtual bool stopped_queue_drained() = 0;
    virtual bool queue_gripper(int arm, unsigned short raw, std::uint64_t now_ms) = 0;
    virtual GripperResult poll_gripper(int arm) = 0;
};
class ControlCoordinator {
public:
    typedef std::function<bool(const control_protocol::Result&,std::uint64_t)> Reply;
    typedef std::function<void(std::uint64_t)> DropConnection;
    ControlCoordinator(ControlArbiter& arbiter, MotionOps& ops, const Reply& reply, std::uint64_t timeout_ms, std::ostream* log = NULL,
                       const DropConnection& drop = DropConnection());
    void request(const control_protocol::Command& command, std::uint64_t generation, std::uint64_t now_ms);
    void request(const control_protocol::Command& command, std::uint64_t generation, std::uint64_t now_ms,
                 std::uint64_t received_ms);
    void request(const control_protocol::Command& command, std::uint64_t generation, std::uint64_t now_ms,
                 std::uint64_t received_ms, std::uint64_t started_ms);
    void disconnect(std::uint64_t generation, bool protocol_error = false);
    void tick(std::uint64_t now_ms);
    void shutdown();
    void set_trace(ScheduleTrace* trace) { trace_ = trace; }
    State state() const { return arbiter_.state(); }
    bool drag_allowed() const { return arbiter_.state()==State::Idle; }
private:
    enum Stage { IDLE, PREPARING, STREAMING, TARGET_PENDING, GRIPPER_PENDING, FINISHING, WAIT_BUTTON_RELEASE, RECOVERING, FAULT };
    void respond(std::uint64_t sequence, control_protocol::ResultStatus status, const char* reason = "");
    bool deliver(const control_protocol::Result& result, std::uint64_t generation);
    enum class Recovery { RejectedTarget, EmptyDisconnect, EmptyCancel };
    void start_recovery(Recovery cause);
    void fail(const char* reason);
    void try_send_target(std::uint64_t now_ms);
    MotionOps& ops_;
    Reply reply_;
    std::ostream* log_;
    DropConnection drop_;
    ControlArbiter& arbiter_;
    Stage stage_;
    std::string id_;
    ScheduleTrace* trace_ = nullptr;
    std::uint64_t trace_id_ = 0;
    std::uint64_t generation_, deadline_, timeout_, end_sequence_;
    double pending_target_[2][7];
    std::uint64_t pending_sequence_, pending_deadline_;
    Recovery recovery_ = Recovery::RejectedTarget;
    std::uint64_t cancel_trace_ = 0;
    std::uint64_t recovery_since_, recovery_next_check_;
    int recovery_samples_, recovery_sdk_serial_[2], recovery_passive_serial_[2];
    int pending_gripper_arm_;
};
} // namespace control
