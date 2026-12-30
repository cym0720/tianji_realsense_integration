#include "ag_async_bus.hpp"
#include "MarvinSDK.h"
#include <limits>

namespace {
unsigned short crc16(const unsigned char* data, unsigned int size) {
    unsigned short crc = 0xffff;
    for (unsigned int i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc & 1) ? (crc >> 1) ^ 0xa001 : crc >> 1;
    }
    return crc;
}
}

AgAsyncBus::AgAsyncBus(char arm, int channel, int slave)
    : arm_(arm), channel_(channel), slave_(slave), result_(IDLE),
      deadline_ms_(0), value_(0), count_(0), function_(0), request_() {
    if ((arm != 'A' && arm != 'B') || channel != 2 || slave < 1 || slave > 247)
        result_ = FAILED;
}

AgAsyncBus::Result AgAsyncBus::fail(const char* reason) {
    diagnostic_ = reason;
    result_ = FAILED;
    return result_;
}

bool AgAsyncBus::start_read(unsigned short reg, unsigned short count,
                            std::uint64_t now_ms, std::uint64_t timeout_ms) {
    if (count < 1 || count > 3) return false;
    return start(3, reg, count, now_ms, timeout_ms, {}) == control::Submit::Accepted;
}

control::Submit AgAsyncBus::start_home(std::uint64_t now_ms, std::uint64_t timeout_ms,
                                     const control::WriteFence& fence) {
    return start(6, 0x0100, 1, now_ms, timeout_ms, fence);
}

control::Submit AgAsyncBus::start_position(unsigned short value, std::uint64_t now_ms,
                                         std::uint64_t timeout_ms, const control::WriteFence& fence) {
    if (value > 1000) return control::Submit::RejectedBeforeSend;
    return start(6, 0x0103, value, now_ms, timeout_ms, fence);
}

control::Submit AgAsyncBus::start(unsigned char function, unsigned short reg, unsigned short argument,
                                  std::uint64_t now_ms, std::uint64_t timeout_ms, const control::WriteFence& fence) {
    using control::Submit;
    if ((result_ != IDLE && result_ != COMPLETE) || timeout_ms == 0 ||
        timeout_ms > std::numeric_limits<std::uint64_t>::max() - now_ms)
        return Submit::RejectedBeforeSend;
    unsigned char data[256] = {};
    long channel = channel_;
    const long pending = arm_ == 'A' ? OnGetChDataA(data, &channel) : OnGetChDataB(data, &channel);
    if (pending != 0) { fail("pre_send_rx_not_empty"); return Submit::RejectedBeforeSend; }
    data[0] = static_cast<unsigned char>(slave_);
    data[1] = function;
    data[2] = static_cast<unsigned char>(reg >> 8);
    data[3] = static_cast<unsigned char>(reg);
    data[4] = static_cast<unsigned char>(argument >> 8);
    data[5] = static_cast<unsigned char>(argument);
    const unsigned short crc = crc16(data, 6);
    data[6] = static_cast<unsigned char>(crc);
    data[7] = static_cast<unsigned char>(crc >> 8);
    for (unsigned int i = 0; i < 8; ++i) request_[i] = data[i];
    const auto send = [&] {
        return arm_ == 'A' ? OnSetChDataA(data, 8, channel_) : OnSetChDataB(data, 8, channel_);
    };
    const Submit result = function == 3 ? (send() ? Submit::Accepted : Submit::OutcomeUnknown)
                                       : control::submit_write(fence, send);
    if (result == Submit::RejectedBeforeSend) return result;
    if (result != Submit::Accepted) { fail("sdk_send_not_confirmed"); return result; }
    diagnostic_ = "sdk_send_accepted";
    deadline_ms_ = now_ms + timeout_ms;
    count_ = function == 3 ? argument : 0;
    function_ = function;
    reply_.clear();
    values_.clear();
    result_ = PENDING;
    return Submit::Accepted;
}

AgAsyncBus::Result AgAsyncBus::poll(std::uint64_t now_ms) {
    if (result_ != PENDING) return result_;
    if (now_ms >= deadline_ms_) return fail("reply_timeout");
    unsigned char data[256] = {};
    long channel = channel_;
    const long n = arm_ == 'A' ? OnGetChDataA(data, &channel) : OnGetChDataB(data, &channel);
    if (n < 0 || n > 256 || (n > 0 && channel != channel_)) return fail("sdk_rx_size_or_channel");
    if (n > 0) reply_.insert(reply_.end(), data, data + n);
    const std::size_t expected = function_ == 3 ? 5 + 2 * count_ : 8;
    if (reply_.size() > expected) return fail("reply_too_long");
    if (reply_.size() < expected) return PENDING;
    if (reply_[0] != slave_ || reply_[1] != function_ ||
        crc16(reply_.data(), expected - 2) != (reply_[expected - 2] | (reply_[expected - 1] << 8)))
        return fail("reply_address_function_or_crc");
    if (function_ == 3) {
        if (reply_[2] != 2 * count_) return fail("reply_register_count");
        for (unsigned int i = 0; i < count_; ++i)
            values_.push_back(static_cast<unsigned short>((reply_[3 + 2 * i] << 8) | reply_[4 + 2 * i]));
        value_ = values_.front();
    } else {
        for (unsigned int i = 0; i < 8; ++i)
            if (reply_[i] != request_[i]) return fail("write_echo_mismatch");
    }
    diagnostic_ = "reply_valid";
    result_ = COMPLETE;
    return result_;
}
