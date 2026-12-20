#pragma once
#include "ag_startup.hpp"
#include <iosfwd>

class AgSdkBus : public AgRegisters {
public:
    AgSdkBus(char arm, int channel, int slave, std::ostream& log);
    bool read(unsigned short reg, unsigned short& value);
    bool write(unsigned short reg, unsigned short value);
    void pause_ms(unsigned int ms);
private:
    bool exchange(unsigned char function, unsigned short reg, unsigned short value, unsigned short& result);
    char arm_;
    int channel_, slave_;
    bool healthy_;
    std::ostream& log_;
};
