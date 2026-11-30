#include "drive_control_link.h"
#include <string.h>

void r2_control_link_init(r2_control_link *l, r2_control_protocol *e) {
    *l=(r2_control_link){.endpoint=e};
}
void r2_control_link_connect(r2_control_link *l, bool connected) {
    if (l->connected==connected) return;
    if (!connected) r2_control_disconnect(l->endpoint);
    l->connected=connected;
    l->parser=(r2_wire_parser){0};
    l->length=l->offset=l->pending_length=0;
    l->current_response=false;
    l->next_publication_us=0;
}
bool r2_control_link_receive(r2_control_link *l, const uint8_t *data,
    size_t length, uint64_t received, uint64_t evaluated) {
    if (!l->connected || !data || length>64) return false;
    for (size_t i=0; i<length; ++i) {
        r2_frame q,r;
        if (!r2_wire_feed(&l->parser,data[i],&q)) continue;
        /* Telemetry cannot starve CONFIG/TIME/ARM/GOAL. Keep one bounded
         * normal response; STOP always remains admissible and supersedes it. */
        if ((l->pending_length || (l->length && l->current_response))
                && q.type!=R2_STOP) continue;
        if (!r2_control_handle(l->endpoint,&q,received,evaluated,&r)) continue;
        if (l->offset) {
            /* Finish a partial frame, then the response, before telemetry. */
            l->pending_length=r2_wire_encode(&r,l->pending_reply);
        } else {
            l->length=r2_wire_encode(&r,l->tx); l->offset=0;
            l->pending_length=0; l->current_response=true;
        }
    }
    return true;
}
static void promote_response(r2_control_link *l) {
    if (!l->length && l->pending_length) {
        memcpy(l->tx,l->pending_reply,l->pending_length);
        l->length=l->pending_length; l->offset=l->pending_length=0;
        l->current_response=true;
    }
}
void r2_control_link_publish(r2_control_link *l, uint64_t sequence, uint64_t now) {
    promote_response(l);
    if (!l->connected || l->length || !l->endpoint->probe.session_id
            || now<l->next_publication_us) return;
    r2_frame r;
    r2_control_feedback(l->endpoint,sequence,&r);
    l->length=r2_wire_encode(&r,l->tx); l->offset=0;
    l->current_response=false;
    l->next_publication_us=now>UINT64_MAX-20000 ? UINT64_MAX:now+20000;
}
size_t r2_control_link_tx(r2_control_link *l, const uint8_t **data) {
    promote_response(l);
    size_t count=l->length-l->offset;
    *data=l->tx+l->offset;
    return count>64 ? 64:count;
}
bool r2_control_link_consume(r2_control_link *l, size_t written) {
    const uint8_t *data;
    if (written>r2_control_link_tx(l,&data)) return false;
    l->offset+=written;
    if (l->offset==l->length) {
        l->offset=l->length=0;
        l->current_response=false;
    }
    return true;
}
