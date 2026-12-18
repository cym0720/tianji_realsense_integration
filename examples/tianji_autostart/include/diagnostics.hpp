#pragma once
#include "MarvinSDK.h"
#include <iosfwd>

// Does not change modes, clear faults, or send motion commands.
bool run_self_check(std::ostream& log);
