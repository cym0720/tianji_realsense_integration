#pragma once
#include <iosfwd>
#include <csignal>

// Physical test: switches both arms to torque/joint impedance and drag.
bool prepare_dual_drag(std::ostream& log);
bool monitor_dual_drag(std::ostream& log, int duration_s, const volatile std::sig_atomic_t& stopping);
// Exit drag and request idle (state 0); physical arms must be supported.
bool exit_dual_drag_to_idle(std::ostream& log);

// Single-arm sequences for the button-triggered drag service
// (arm: 0 = left/A, 1 = right/B). Preconditions are checked by the
// service; these only command and confirm on the target arm.
bool enter_arm_position(std::ostream& log, int arm); // state 0 -> 1
bool enter_arm_mode(std::ostream& log, int arm);     // state 1 -> 3 + joint impedance
bool enter_arm_drag(std::ostream& log, int arm);     // joint drag on
bool exit_arm_drag(std::ostream& log, int arm);      // joint drag off (stays in state 3)
bool idle_arm(std::ostream& log, int arm);           // state 0 (servo disabled)

// Command-only variants: submit the batch and return, no confirmation
// wait. The button service confirms outcomes from passive samples, so
// its checks never depend on the SDK receive path.
bool send_arm_position(std::ostream& log, int arm);
bool send_arm_mode(std::ostream& log, int arm);
bool send_arm_drag_on(std::ostream& log, int arm);
bool send_arm_drag_off(std::ostream& log, int arm);
bool send_arm_idle(std::ostream& log, int arm);
