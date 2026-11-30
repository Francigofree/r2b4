#include "bridge.h"
#include "fixture_channel.h"
#include "sl_lidar.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <memory>
#include <new>
#include <stdexcept>
#include <time.h>
#include <vector>

namespace {
constexpr char SDK_REF[] = "99478e5fb90de3b4a6db0080acacd373f8b36869";
struct Owner {
    // Driver must die before its channel, including on a failed startup.
    std::unique_ptr<sl::IChannel> channel;
    std::unique_ptr<sl::ILidarDriver> driver;
    r2_lidar_scan metadata{};
    bool fixture = false;
    std::vector<sl::LidarScanMode> modes;
    std::array<sl_lidar_response_measurement_node_hq_t, R2_LIDAR_MAX_NODES> nodes{};
};
uint64_t now_ns() {
    timespec stamp{};
    if (clock_gettime(CLOCK_MONOTONIC, &stamp) != 0 || stamp.tv_sec < 0 || stamp.tv_nsec < 0)
        throw std::runtime_error("CLOCK_MONOTONIC unavailable");
    return static_cast<uint64_t>(stamp.tv_sec) * 1'000'000'000 +
           static_cast<uint64_t>(stamp.tv_nsec);
}
bool initialize(Owner &owner, uint32_t timeout) {
    auto result = sl::createLidarDriver();
    if (!result) return false;
    owner.driver.reset(*result);
    if (SL_IS_FAIL(owner.driver->connect(owner.channel.get()))) return false;
    sl_lidar_response_device_info_t info{};
    sl_lidar_response_device_health_t health{};
    if (SL_IS_FAIL(owner.driver->getDeviceInfo(info, timeout)) ||
        owner.driver->getLIDARMajorType(&info) != sl::LIDAR_MAJOR_TYPE_C_SERIES ||
        SL_IS_FAIL(owner.driver->getHealth(health, timeout)) || health.status != 0)
        return false;
    auto &modes = owner.modes;
    if (SL_IS_FAIL(owner.driver->getAllSupportedScanModes(modes, timeout)) ||
        modes.size() > 64) return false;
    auto standard = std::find_if(modes.begin(), modes.end(), [](const sl::LidarScanMode &mode) {
        return std::strncmp(mode.scan_mode, "Standard", sizeof(mode.scan_mode)) == 0 &&
               mode.ans_type == SL_LIDAR_ANS_TYPE_MEASUREMENT;
    });
    if (standard == modes.end()) return false;
    sl::LidarScanMode used{};
    if (SL_IS_FAIL(owner.driver->startScanExpress(false, standard->id, 0, &used, timeout)) ||
        used.ans_type != SL_LIDAR_ANS_TYPE_MEASUREMENT ||
        !std::isfinite(used.us_per_sample) || used.us_per_sample <= 0)
        return false;
    owner.metadata.model = info.model;
    owner.metadata.firmware_version = info.firmware_version;
    owner.metadata.hardware_version = info.hardware_version;
    owner.metadata.health_status = health.status;
    std::memcpy(owner.metadata.serial_number, info.serialnum, 16);
    owner.metadata.scan_mode_id = used.id;
    owner.metadata.sample_duration_us = used.us_per_sample;
    std::memcpy(owner.metadata.scan_mode, used.scan_mode, sizeof(used.scan_mode));
    owner.metadata.scan_mode[sizeof(owner.metadata.scan_mode) - 1] = 0;
    return true;
}
}
extern "C" {
uint32_t r2_lidar_abi_version(void) { return 2; }
const char *r2_lidar_sdk_ref(void) { return SDK_REF; }
const char *r2_lidar_adaptation_ref(void) { return "standard-angle-guard-v1"; }
int r2_lidar_open(const char *port, uint32_t baudrate, uint32_t timeout, void **handle) {
    if (!handle) return R2_LIDAR_ERROR;
    *handle = nullptr;
    if (!port || !port[0] || baudrate == 0 || baudrate > 4'000'000 ||
        timeout == 0 || timeout > 2000) return R2_LIDAR_ERROR;
    try {
        auto owner = std::unique_ptr<Owner>(new Owner());
        auto channel = sl::createSerialPortChannel(port, static_cast<int>(baudrate));
        if (!channel) return R2_LIDAR_ERROR;
        owner->channel.reset(*channel);
        if (!initialize(*owner, timeout)) return R2_LIDAR_ERROR;
        *handle = owner.release();
        return R2_LIDAR_OK;
    } catch (...) { return R2_LIDAR_ERROR; }
}
int r2_lidar_fixture_open(void **handle) {
    if (!handle) return R2_LIDAR_ERROR;
    *handle = nullptr;
    try {
        auto owner = std::unique_ptr<Owner>(new Owner());
        owner->channel.reset(new FixtureChannel());
        owner->fixture = true;
        if (!initialize(*owner, 100)) return R2_LIDAR_ERROR;
        *handle = owner.release();
        return R2_LIDAR_OK;
    } catch (...) { return R2_LIDAR_ERROR; }
}
int r2_lidar_fixture_feed(void *handle, const uint8_t *data, size_t count) {
    if (!handle || !data || count == 0) return R2_LIDAR_ERROR;
    try {
        auto &owner = *static_cast<Owner *>(handle);
        if (!owner.fixture) return R2_LIDAR_ERROR;
        return static_cast<FixtureChannel *>(owner.channel.get())->feed(data, count)
                   ? R2_LIDAR_OK : R2_LIDAR_CAPACITY;
    } catch (...) { return R2_LIDAR_ERROR; }
}
int r2_lidar_info(void *handle, r2_lidar_scan *info, r2_lidar_mode *modes, uint32_t capacity) {
    if (!handle || !info || !modes || capacity > 64) return R2_LIDAR_ERROR;
    *info = {};
    try {
        auto &owner = *static_cast<Owner *>(handle);
        if (owner.modes.size() > capacity) return R2_LIDAR_CAPACITY;
        *info = owner.metadata;
        for (size_t i = 0; i != owner.modes.size(); ++i) {
            const auto &source = owner.modes[i];
            modes[i] = {};
            modes[i].sample_duration_us = source.us_per_sample;
            modes[i].maximum_distance_m = source.max_distance;
            modes[i].id = source.id;
            modes[i].answer_type = source.ans_type;
            std::memcpy(modes[i].name, source.scan_mode, sizeof(source.scan_mode));
            modes[i].name[sizeof(modes[i].name) - 1] = 0;
        }
        return static_cast<int>(owner.modes.size());
    } catch (...) { *info = {}; return R2_LIDAR_ERROR; }
}
int r2_lidar_poll(void *handle, r2_lidar_node *nodes, uint32_t capacity,
                  uint32_t timeout, r2_lidar_scan *scan) {
    if (!handle || !nodes || !scan || capacity == 0 ||
        capacity > R2_LIDAR_MAX_NODES || timeout > 2000) return R2_LIDAR_ERROR;
    *scan = {};
    try {
        auto &owner = *static_cast<Owner *>(handle);
        *scan = owner.metadata;
        size_t count = owner.nodes.size();
        sl_u64 stamp = 0;
        const auto result = owner.driver->grabScanDataHqWithTimeStamp(
            owner.nodes.data(), count, stamp, timeout);
        scan->sdk_result = result;
        scan->received_monotonic_ns = now_ns();
        if (result == SL_RESULT_OPERATION_TIMEOUT) return R2_LIDAR_PENDING;
        if (SL_IS_FAIL(result)) return R2_LIDAR_ERROR;
        if (count == 0 || count >= R2_LIDAR_MAX_NODES || count > capacity)
            return R2_LIDAR_CAPACITY;
        if (!(owner.nodes[0].flag & SL_LIDAR_RESP_HQ_FLAG_SYNCBIT)) return R2_LIDAR_ERROR;
        scan->count = static_cast<uint32_t>(count);
        scan->first_sample_sdk_us = stamp;
        for (size_t i = 0; i != count; ++i) {
            const auto &source = owner.nodes[i];
            nodes[i] = {source.dist_mm_q2, source.angle_z_q14, source.quality, source.flag};
        }
        return R2_LIDAR_OK;
    } catch (...) { *scan = {}; return R2_LIDAR_ERROR; }
}
int r2_lidar_close(void *handle) {
    if (!handle) return R2_LIDAR_OK;
    try {
        std::unique_ptr<Owner> owner(static_cast<Owner *>(handle));
        owner->driver->stop(100);
        owner->driver->disconnect();
        return R2_LIDAR_OK;
    } catch (...) { return R2_LIDAR_ERROR; }
}
}
