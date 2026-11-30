#ifndef R2B4_SLAMTEC_BRIDGE_H
#define R2B4_SLAMTEC_BRIDGE_H
#include <stddef.h>
#include <stdint.h>

#if defined(__GNUC__)
#define R2_LIDAR_API __attribute__((visibility("default")))
#else
#define R2_LIDAR_API
#endif
#ifdef __cplusplus
extern "C" {
#endif

enum { R2_LIDAR_OK = 0, R2_LIDAR_PENDING = 1,
       R2_LIDAR_ERROR = -1, R2_LIDAR_CAPACITY = -2,
       R2_LIDAR_MAX_NODES = 8192 };
typedef struct {
    uint32_t distance_q2_mm;
    uint16_t angle_q14;
    uint8_t quality;
    uint8_t flags;
} r2_lidar_node;
typedef struct {
    uint64_t first_sample_sdk_us;
    uint64_t received_monotonic_ns;
    uint32_t count;
    uint32_t sdk_result;
    float sample_duration_us;
    uint16_t scan_mode_id;
    uint16_t firmware_version;
    uint8_t model;
    uint8_t hardware_version;
    uint8_t health_status;
    uint8_t serial_number[16];
    char scan_mode[64];
} r2_lidar_scan;
typedef struct {
    float sample_duration_us;
    float maximum_distance_m;
    uint16_t id;
    uint8_t answer_type;
    char name[64];
} r2_lidar_mode;

R2_LIDAR_API uint32_t r2_lidar_abi_version(void);
R2_LIDAR_API const char *r2_lidar_sdk_ref(void);
R2_LIDAR_API const char *r2_lidar_adaptation_ref(void);
/* Only open() touches a physical device. Object construction/loading does not.
 * SDK command timeouts are finite; startup/stop wall-clock limits are enforced
 * by the existing process owner. Never call this from the control island. */
R2_LIDAR_API int r2_lidar_open(const char *port, uint32_t baudrate,
                             uint32_t timeout_ms, void **handle);
/* Caller-owned buffers are copied once; no SDK pointer escapes. A result at
 * the SDK's internal 8192-node ceiling is rejected conservatively because the
 * SDK silently replaces the last node on overflow. No partial scan is valid. */
R2_LIDAR_API int r2_lidar_poll(void *handle, r2_lidar_node *nodes,
                             uint32_t capacity, uint32_t timeout_ms,
                             r2_lidar_scan *scan);
/* Returns supported mode count; negative on insufficient capacity/error. */
R2_LIDAR_API int r2_lidar_info(void *handle, r2_lidar_scan *info,
                             r2_lidar_mode *modes, uint32_t capacity);
R2_LIDAR_API int r2_lidar_close(void *handle);

/* In-memory IChannel, still using the real SDK protocol/scan parser and API.
 * No serial provider is constructed by these functions. */
R2_LIDAR_API int r2_lidar_fixture_open(void **handle);
R2_LIDAR_API int r2_lidar_fixture_feed(void *handle, const uint8_t *data, size_t count);
#ifdef __cplusplus
}
#endif
#endif
