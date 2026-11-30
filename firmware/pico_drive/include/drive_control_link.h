#ifndef R2B4_DRIVE_CONTROL_LINK_H
#define R2B4_DRIVE_CONTROL_LINK_H
#include "drive_control_protocol.h"

/* The single bounded USB stream: one partial frame and one response slot.
 * An explicit response replaces unsent telemetry or follows partial telemetry;
 * STOP can replace a queued response. Host sends one normal outstanding request.
 * No I/O, allocation, retry or telemetry backlog. Used by the Pico adapter
 * and native stream tests so backpressure exercises the same code. */
typedef struct {
    r2_control_protocol *endpoint;
    r2_wire_parser parser;
    uint8_t tx[R2_WIRE_MAX], pending_reply[R2_WIRE_MAX];
    size_t length, offset, pending_length;
    bool current_response;
    uint64_t next_publication_us;
    bool connected;
} r2_control_link;
void r2_control_link_init(r2_control_link *link, r2_control_protocol *endpoint);
void r2_control_link_connect(r2_control_link *link, bool connected);
/* At most 64 bytes per safety cycle. Timestamp is taken after the last RX
 * byte; evaluated is the later operation-evaluation time, never a new lease. */
bool r2_control_link_receive(r2_control_link *link, const uint8_t *data,
    size_t length, uint64_t received_us, uint64_t evaluated_us);
void r2_control_link_publish(r2_control_link *link, uint64_t sequence, uint64_t now_us);
/* View/consume at most 64 nonblocking TX bytes. Repeated calls do not renew
 * a command or create another measurement. Caller enforces one call/cycle. */
size_t r2_control_link_tx(r2_control_link *link, const uint8_t **data);
bool r2_control_link_consume(r2_control_link *link, size_t written);
#endif
