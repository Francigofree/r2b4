#include "fixture_channel.h"
#include <algorithm>
#include <chrono>
#include <cstring>

namespace {
void append32(std::vector<uint8_t> &v, uint32_t value) {
    for (unsigned shift = 0; shift != 32; shift += 8)
        v.push_back(static_cast<uint8_t>(value >> shift));
}
}
bool FixtureChannel::open() {
    std::lock_guard<std::mutex> guard(lock_);
    opened_ = true;
    return true;
}
void FixtureChannel::close() {
    std::lock_guard<std::mutex> guard(lock_);
    opened_ = false;
    available_.notify_all();
}
bool FixtureChannel::waitForData(size_t size, sl_u32 timeout, size_t *actual) {
    std::unique_lock<std::mutex> guard(lock_);
    available_.wait_for(guard, std::chrono::milliseconds(timeout), [&] {
        return !opened_ || pending_.size() >= size;
    });
    if (actual) *actual = pending_.size();
    return opened_ && pending_.size() >= size;
}
sl_result FixtureChannel::waitForDataExt(size_t &hint, sl_u32 timeout) {
    std::unique_lock<std::mutex> guard(lock_);
    available_.wait_for(guard, std::chrono::milliseconds(timeout), [&] {
        return !opened_ || !pending_.empty();
    });
    hint = pending_.size();
    return !opened_ ? SL_RESULT_OPERATION_FAIL :
           pending_.empty() ? SL_RESULT_OPERATION_TIMEOUT : SL_RESULT_OK;
}
int FixtureChannel::read(void *buffer, size_t count) {
    std::lock_guard<std::mutex> guard(lock_);
    const size_t copied = std::min(count, pending_.size());
    auto *target = static_cast<uint8_t *>(buffer);
    for (size_t i = 0; i != copied; ++i) {
        target[i] = pending_.front();
        pending_.pop_front();
    }
    return static_cast<int>(copied);
}
void FixtureChannel::clearReadCache() {
    std::lock_guard<std::mutex> guard(lock_);
    pending_.clear();
}
bool FixtureChannel::feed(const uint8_t *data, size_t count) {
    std::lock_guard<std::mutex> guard(lock_);
    if (!opened_ || count > 1'048'576 || pending_.size() + count > 1'048'576)
        return false;
    pending_.insert(pending_.end(), data, data + count);
    available_.notify_all();
    return true;
}
void FixtureChannel::response(uint8_t type, const std::vector<uint8_t> &payload, bool loop) {
    pending_.push_back(0xa5);
    pending_.push_back(0x5a);
    uint32_t length = static_cast<uint32_t>(payload.size());
    if (loop) length |= 1u << 30;
    for (unsigned shift = 0; shift != 32; shift += 8)
        pending_.push_back(static_cast<uint8_t>(length >> shift));
    pending_.push_back(type);
    if (!loop) pending_.insert(pending_.end(), payload.begin(), payload.end());
    available_.notify_all();
}
int FixtureChannel::write(const void *buffer, size_t count) {
    if (count < 2 || count > 255) return -1;
    const auto *data = static_cast<const uint8_t *>(buffer);
    if (data[0] != 0xa5) return -1;
    std::lock_guard<std::mutex> guard(lock_);
    if (!opened_) return -1;
    switch (data[1]) {
    case SL_LIDAR_CMD_GET_DEVICE_INFO: {
        std::vector<uint8_t> info(20, 0);
        info[0] = 0x41; info[1] = 29; info[2] = 1; info[3] = 1;
        for (size_t i = 4; i != info.size(); ++i) info[i] = static_cast<uint8_t>(i);
        response(SL_LIDAR_ANS_TYPE_DEVINFO, info);
        break;
    }
    case SL_LIDAR_CMD_GET_DEVICE_HEALTH:
        response(SL_LIDAR_ANS_TYPE_DEVHEALTH, {0, 0, 0}); break;
    case SL_LIDAR_CMD_GET_ACC_BOARD_FLAG:
        response(SL_LIDAR_ANS_TYPE_ACC_BOARD_FLAG, {0, 0, 0, 0}); break;
    case SL_LIDAR_CMD_GET_LIDAR_CONF: {
        if (count < 8) return -1;
        const uint32_t key = uint32_t(data[3]) | (uint32_t(data[4]) << 8) |
                             (uint32_t(data[5]) << 16) | (uint32_t(data[6]) << 24);
        std::vector<uint8_t> answer;
        append32(answer, key);
        switch (key) {
        case SL_LIDAR_CONF_SCAN_MODE_COUNT:
            answer.push_back(1); answer.push_back(0); break;
        case SL_LIDAR_CONF_SCAN_MODE_US_PER_SAMPLE: append32(answer, 200u * 256); break;
        case SL_LIDAR_CONF_SCAN_MODE_MAX_DISTANCE: append32(answer, 12u * 256); break;
        case SL_LIDAR_CONF_SCAN_MODE_ANS_TYPE: answer.push_back(SL_LIDAR_ANS_TYPE_MEASUREMENT); break;
        case SL_LIDAR_CONF_SCAN_MODE_NAME:
            for (const char c : "Standard") answer.push_back(static_cast<uint8_t>(c));
            break;
        default: return -1;
        }
        response(SL_LIDAR_ANS_TYPE_GET_LIDAR_CONF, answer);
        break;
    }
    case SL_LIDAR_CMD_SCAN:
        response(SL_LIDAR_ANS_TYPE_MEASUREMENT, {0, 0, 0, 0, 0}, true); break;
    case SL_LIDAR_CMD_STOP:
        pending_.clear(); break;
    default: break; // Unanswered commands time out through the SDK.
    }
    return static_cast<int>(count);
}
