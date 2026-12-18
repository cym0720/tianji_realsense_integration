#pragma once
#include <iosfwd>
#include <csignal>

// Physical test: switches both arms to torque/joint impedance and drag.
bool prepare_dual_drag(std::ostream& log);
bool monitor_dual_drag(std::ostream& log, int duration_s, const volatile std::sig_atomic_t& stopping);
// Exit drag and request idle (state 0); physical arms must be supported.
bool exit_dual_drag_to_idle(std::ostream& log);
