#ifndef R2B4_DRIVE_CONTROL_PROTOCOL_H
#define R2B4_DRIVE_CONTROL_PROTOCOL_H
#include "drive_protocol.h"

/* Shared control model: native or Pico acquisition/USB caller. Only the
 * explicit PWM image sets motor_capable after its physical adapter starts. */
#define R2_CONFIG_BLOB_MAX 2200
#define R2_CONFIG_TRANSFER_US UINT64_C(1000000)
enum { R2_CONFIG_BEGIN=1, R2_CONFIG_CHUNK=2, R2_CONFIG_APPLY=3, R2_CONFIG_CONFIRM=4 };
enum { R2_CONTROL_OK=0, R2_CONTROL_INVALID=2, R2_CONTROL_STATE=3,
       R2_CONTROL_TRANSFER=4, R2_CAP_CONTROL_MODEL=4 };
typedef struct {
    r2_drive_config drive;
    double track_width_m;
    uint32_t pwm_frequency_hz;
    bool brake, pull_up[2], motor_invert[2];
} r2_drive_settings;
/* Canonical DRC1 blob: explicit LE binary64, never a native struct dump.
 * Decoder may modify candidate on rejection; active config is untouched. */
bool r2_settings_decode(const uint8_t *blob, size_t length, r2_drive_settings *candidate);
typedef struct {
    r2_probe_protocol probe;
    r2_drive drive;
    r2_drive_settings settings, candidate; /* active snapshot vs untrusted staging */
    uint32_t applied_crc, applied_length, highest_revision;
    bool configured, session_configured;
    uint8_t staging[R2_CONFIG_BLOB_MAX];
    uint32_t stage_length, stage_used, stage_crc, stage_revision;
    uint64_t stage_id, stage_started_us, last_time_us, baseline_after_us;
    bool time_valid, baseline_pending;
    bool motor_capable;
    int32_t applied_output_ppm[2];
    uint64_t applied_output_us, applied_sequence;
} r2_control_protocol;
bool r2_control_init(r2_control_protocol *endpoint, uint64_t boot,
    const uint8_t board[8], const uint8_t encoder_hash[32],
    const r2_drive_settings *hardware);
void r2_control_disconnect(r2_control_protocol *endpoint);
void r2_control_fault(r2_control_protocol *endpoint, r2_drive_fault reason);
/* reply_us is the caller's operation-evaluation time; positive operations
 * are checked at this later time, not at an earlier queued receive time.
 * The subsequent safety step must recheck leases before any future writer. */
bool r2_control_handle(r2_control_protocol *endpoint, const r2_frame *request,
    uint64_t received_us, uint64_t reply_us, r2_frame *reply);
void r2_control_step(r2_control_protocol *endpoint, const uint32_t raw[2],
    const uint64_t edge_us[2], uint64_t now_us, bool acquisition_ok);
/* 100-byte legacy prefix plus per-wheel qualified edge windows (4*u64),
 * conservative speed uncertainty (2*u32 um/s), actual adapter output
 * (2*i32 ppm) and output-register commit MCU time (u64): 156 bytes. Model
 * output is NOT physical output and therefore remains zero in the probe.
 * Fault 3 with a nonzero acquisition_fault_detail alone appends that LE u32
 * at offset 156 (160 bytes total); bit meanings are in drive_core.h. */
void r2_control_feedback(const r2_control_protocol *endpoint, uint64_t sequence, r2_frame *reply);
#endif
