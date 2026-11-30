#pragma once
#include "sl_lidar_driver.h"
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <vector>

// Protocol fixture only: command responses model one healthy Standard C1.
// Measurement payload is the unmodified caller-supplied recorded byte stream.
class FixtureChannel final : public sl::IChannel {
public:
    bool open() override;
    void close() override;
    void flush() override {}
    bool waitForData(size_t, sl_u32 timeout, size_t *actual) override;
    sl_result waitForDataExt(size_t &hint, sl_u32 timeout) override;
    int write(const void *, size_t) override;
    int read(void *, size_t) override;
    void clearReadCache() override;
    int getChannelType() override { return sl::CHANNEL_TYPE_TCP; }
    bool feed(const uint8_t *, size_t);
private:
    void response(uint8_t type, const std::vector<uint8_t> &payload, bool loop = false);
    std::mutex lock_;
    std::condition_variable available_;
    std::deque<uint8_t> pending_;
    bool opened_ = false;
};
