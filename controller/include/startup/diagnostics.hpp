#pragma once
#include "MarvinSDK.h"
#include "boot_fault_retry.hpp"
#include <iosfwd>

// Does not change modes, clear faults, or send motion commands.
bool run_self_check(std::ostream& log);
boot_fault_retry::Snapshot read_self_check(std::ostream& log);
