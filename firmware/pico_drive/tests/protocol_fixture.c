/* ctypes bridge for C/Python stream interoperability. No device or writer. */
#include "drive_protocol.h"
#include <string.h>
static r2_wire_parser parser;
static r2_probe_protocol probe;

void r2_fixture_reset(uint64_t boot) {
    const uint8_t board[8]={'1','2','3','4','5','6','7','8'}, hash[32]={1};
    const uint64_t scale[2]={161107316,161107316};
    parser=(r2_wire_parser){0};
    r2_probe_init(&probe,boot,board,hash,scale);
}
size_t r2_fixture_feed(const uint8_t *in, size_t length, uint64_t received,
    uint64_t sent, uint8_t *out, size_t capacity) {
    size_t used=0;
    for (size_t i=0; i<length; ++i) {
        r2_frame request, reply;
        uint8_t wire[R2_WIRE_MAX];
        if (!r2_wire_feed(&parser,in[i],&request)) continue;
        if (!r2_probe_handle(&probe,&request,received,sent,&reply)) continue;
        size_t size=r2_wire_encode(&reply,wire);
        if (size>capacity-used) return SIZE_MAX;
        memcpy(out+used,wire,size); used+=size;
    }
    return used;
}
size_t r2_fixture_feedback(uint64_t sequence, uint64_t sample, int64_t left,
    int64_t right, bool healthy, uint8_t *out) {
    r2_encoder e[2]={{.initialized=true,.sample_us=sample,.edge_us=sample? sample-1:0,
        .count=left,.velocity_valid=true,.speed_mps=-.123456},
        {.initialized=true,.sample_us=sample,.edge_us=sample? sample-1:0,
        .count=right,.velocity_valid=true,.speed_mps=.25}};
    r2_frame reply;
    r2_probe_feedback(&probe,e,sequence,healthy,&reply);
    return r2_wire_encode(&reply,out);
}
size_t r2_fixture_roundtrip(const uint8_t *in, size_t length, uint8_t *out) {
    r2_wire_parser p={0}; r2_frame f;
    for (size_t i=0; i<length; ++i)
        if (r2_wire_feed(&p,in[i],&f)) return r2_wire_encode(&f,out);
    return 0;
}
