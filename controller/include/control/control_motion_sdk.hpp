#pragma once
#include "control_coordinator.hpp"
#include "control_executor.hpp"
#include "control_sdk.hpp"
#include "drag_service.hpp"
#include "session_marker.hpp"
#include "telemetry_capture.hpp"
#include <iosfwd>
class AgRecovery;
namespace control {
// Runs only in the existing SDK owner loop. Does not own the SDK connection.
class SdkMotionOps : public MotionOps {
public:
    using ConnectionFence = std::function<Submit(std::uint64_t, const SdkWrite&)>;
    SdkMotionOps(drag_svc::DragService& drag, ControlArbiter& arbiter, ConnectionFence connection,
                 drag_svc::DragService::ClockFn clock, const JointLimits& limits,
                 const std::string& marker_path, const std::string& drag_marker_path, std::ostream& log,
                 AgRecovery* left_gripper = NULL, AgRecovery* right_gripper = NULL,
                 const std::string& boot = SessionMarker::boot_id());
    void observe(std::uint64_t now_ms);
    Snapshot snapshot(std::uint64_t now_ms);
    const char* admission_block() const;
    void set_write_deadline(std::uint64_t deadline) override { write_deadline_ = deadline; }
    bool begin_marker();
    bool complete_marker() override;
    bool prepare_position();
    bool position_ready(std::uint64_t now_ms);
    bool healthy(std::uint64_t now_ms);
    bool handoff_passive_lost(std::uint64_t now_ms) const override;
    bool validate_target(const double target[2][7], std::uint64_t now_ms);
    Submit send_target(const double target[2][7], std::uint64_t now_ms);
    bool at_target(std::uint64_t now_ms);
    bool motion_may_have_started() const { return motion_started_; }
    void request_stop();
    bool stopped_queue_drained();
    bool queue_gripper(int arm, unsigned short raw, std::uint64_t now_ms);
    GripperResult poll_gripper(int arm);
private:
    bool refresh(std::uint64_t now_ms);
    Submit submit_motion(std::uint64_t epoch, std::uint64_t generation,
                         std::uint64_t deadline, const SdkWrite& write);
    drag_svc::DragService& drag_;
    ControlArbiter& arbiter_;
    ConnectionFence connection_;
    drag_svc::DragService::ClockFn clock_;
    std::uint64_t write_epoch_ = 0, connection_generation_ = 0, write_deadline_ = 0;
    SessionMarker marker_;
    std::string marker_path_, drag_marker_path_;
    std::ostream& log_;
    SdkJointOps sdk_;
    ControlExecutor executor_;
    TelemetryCapture capture_;
    TelemetrySnapshot feedback_;
    std::uint64_t target_settle_since_ms_;
    int32_t last_serial_[2], command_serial_[2], settle_serial_[2];
    bool seen_[2], advancing_[2], marker_owned_, speed_sent_, mode_sent_, position_confirmed_, failed_, target_sent_, queue_drained_, motion_started_;
    double target_[2][7];
    AgRecovery* grippers_[2];
};
} // namespace control
