#include "ag_sdk_bus.hpp"
#include "MarvinSDK.h"
#include <chrono>
#include <ostream>
#include <unistd.h>
#include <vector>

static unsigned short crc16(const unsigned char* data, unsigned int n) {
    unsigned short crc = 0xffff;
    for (unsigned int i = 0; i < n; ++i) {
        crc ^= data[i];
        for (int k = 0; k < 8; ++k) crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
    return crc;
}
AgSdkBus::AgSdkBus(char arm, int channel, int slave, std::ostream& log)
    : arm_(arm), channel_(channel), slave_(slave),
      healthy_((arm == 'A' || arm == 'B') && channel == 2 && slave >= 1 && slave <= 247), log_(log) {}
void AgSdkBus::pause_ms(unsigned int ms) { usleep(ms * 1000); }
bool AgSdkBus::read(unsigned short reg, unsigned short& result) { return exchange(3, reg, 1, result); }
bool AgSdkBus::write(unsigned short reg, unsigned short value) {
    unsigned short unused = 0; return exchange(6, reg, value, unused);
}
bool AgSdkBus::exchange(unsigned char function, unsigned short reg, unsigned short value, unsigned short& result) {
    if (!healthy_) return false;
    unsigned char packet[256] = {};
    long channel = channel_;
    long n = arm_ == 'A' ? OnGetChDataA(packet, &channel) : OnGetChDataB(packet, &channel);
    if (n != 0) { healthy_ = false; log_ << "AG ERROR unexpected queued response\n"; return false; }
    packet[0] = slave_; packet[1] = function; packet[2] = reg >> 8; packet[3] = reg & 0xff;
    packet[4] = value >> 8; packet[5] = value & 0xff;
    unsigned short crc = crc16(packet, 6); packet[6] = crc & 0xff; packet[7] = crc >> 8;
    std::vector<unsigned char> request(packet, packet + 8), reply;
    if (!(arm_ == 'A' ? OnSetChDataA(packet, 8, channel_) : OnSetChDataB(packet, 8, channel_))) { healthy_ = false; return false; }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (std::chrono::steady_clock::now() < deadline) {
        channel = channel_; n = arm_ == 'A' ? OnGetChDataA(packet, &channel) : OnGetChDataB(packet, &channel);
        if (n < 0 || n > 256 || (n && channel != channel_)) break;
        if (n) reply.insert(reply.end(), packet, packet + n);
        const size_t need = reply.size() >= 2 && (reply[1] & 0x80) ? 5 : (function == 3 ? 7 : 8);
        if (reply.size() >= need) {
            if (reply.size() != need || reply[0] != slave_ || reply[1] != function ||
                crc16(&reply[0], need - 2) != (reply[need-2] | (reply[need-1] << 8)) ||
                (function == 3 && reply[2] != 2) || (function == 6 && reply != request)) break;
            if (function == 3) result = (reply[3] << 8) | reply[4];
            usleep(1000); return true;
        }
        usleep(2000);
    }
    healthy_ = false; log_ << "AG ERROR invalid or timed-out reply; outcome may be unknown\n";
    return false;
}
