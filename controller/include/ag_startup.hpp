#pragma once
#include <iosfwd>

// Implemented against an abstract register bus so protocol and policy can be
// exercised without an attached robot. The caller owns SDK connection lifetime.
struct AgRegisters {
    virtual ~AgRegisters() {}
    virtual bool read(unsigned short reg, unsigned short& value) = 0;
    virtual bool write(unsigned short reg, unsigned short value) = 0;
    virtual void pause_ms(unsigned int ms) = 0;
};
bool ensure_ag_initialized(AgRegisters& bus, std::ostream& log, unsigned int max_polls = 100);
