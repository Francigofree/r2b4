#ifndef R2B4_DRIVE_PROTOCOL_H
#define R2B4_DRIVE_PROTOCOL_H
#include "drive_core.h"

/* Experimental wire v1: LE header R2,u8 version,u8 type,u16 payload size,
 * u16 reserved=0,u64 sequence; payload; CRC-32/ISO-HDLC. COBS + zero delimiter.
 * Raw <=252, encoded including delimiter <=254. No C struct goes on wire. */
#define R2_WIRE_VERSION 1
#define R2_WIRE_PAYLOAD_MAX 232
#define R2_WIRE_RAW_MAX 252
#define R2_WIRE_MAX 254
enum { R2_HELLO=1, R2_TIME_SYNC, R2_STOP, R2_FEEDBACK, R2_ACK,
       R2_CONFIG, R2_ARM_ZERO, R2_GOAL, R2_CLEAR_STOP };
enum { R2_COMMAND_DISABLED=1, R2_CAP_MOTOR=1, R2_CAP_GRAY_MONITOR=2 };
enum { R2_FB_HEALTHY=1, R2_FB_LEFT_VELOCITY=2, R2_FB_RIGHT_VELOCITY=4,
       R2_FB_GRAY_MONITOR=8, R2_FB_MOTOR_ENABLED=16 };
typedef struct {
    uint8_t type;
    uint64_t sequence;
    uint16_t length;
    uint8_t payload[R2_WIRE_PAYLOAD_MAX];
} r2_frame;
typedef struct {
    uint8_t encoded[R2_WIRE_MAX-1];
    size_t used;
    bool discarding;
    uint32_t invalid_frames, oversized_frames;
} r2_wire_parser;

uint32_t r2_crc32(const uint8_t *data, size_t length);
uint64_t r2_get_u64(const uint8_t *data);
void r2_put_u64(uint8_t *data, uint64_t value);
uint32_t r2_get_u32(const uint8_t *data);
void r2_put_u32(uint8_t *data, uint32_t value);
size_t r2_wire_encode(const r2_frame *frame, uint8_t out[R2_WIRE_MAX]);
/* Exactly one input byte; true only after a fully checked complete frame. */
bool r2_wire_feed(r2_wire_parser *parser, uint8_t byte, r2_frame *frame);

typedef struct {
    uint64_t boot_id, session_id, last_request, arm_epoch;
    uint8_t board_id[8], config_sha256[32];
    uint64_t metres_per_count_pm[2];
    bool stopped;
    r2_drive_fault fault;
} r2_probe_protocol;
/* This endpoint can never call ARM/GOAL or a motor writer. */
void r2_probe_init(r2_probe_protocol *probe, uint64_t boot,
    const uint8_t board[8], const uint8_t config[32], const uint64_t step_pm[2]);
void r2_probe_disconnect(r2_probe_protocol *probe);
void r2_probe_fault(r2_probe_protocol *probe, r2_drive_fault reason);
bool r2_probe_handle(r2_probe_protocol *probe, const r2_frame *request,
    uint64_t received_us, uint64_t reply_us, r2_frame *reply);
void r2_probe_feedback(const r2_probe_protocol *probe, const r2_encoder encoders[2],
    uint64_t sequence, bool acquisition_ok, r2_frame *reply);
#endif
