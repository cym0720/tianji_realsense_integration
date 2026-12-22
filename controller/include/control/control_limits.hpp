#pragma once
#include "control_executor.hpp"
#include <string>
namespace control {
// Load actual controller model limits; callers must check errors before enabling motion.
// Velocity limits are scaled by speed_percent and are independent of SDK checks.
bool load_controller_limits(const std::string& path, int speed_percent,
                            int acceleration_percent, JointLimits& limits,
                            std::string& error);
}
