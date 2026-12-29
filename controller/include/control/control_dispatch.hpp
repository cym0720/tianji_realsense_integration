#pragma once
#include <cstdint>
#include <functional>
#include <iosfwd>

class ControlServer;
namespace control {
class ControlCoordinator;

// Nonblocking request dispatch on the SDK owner thread. Also used by the
// existing drag wait slices: while drag owns the arms, BEGIN is a rejection,
// not a deferred motion request. This does not run the motion tick.
void dispatch_control(ControlServer& server, ControlCoordinator& coordinator,
                      const std::function<std::uint64_t()>& clock,
                      std::ostream& log);
}  // namespace control
