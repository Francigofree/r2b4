#include "drive_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void) {
    assert(r2_crc32((const uint8_t *)"123456789",9)==UINT32_C(0xcbf43926));
    r2_frame input={.type=R2_GOAL,.sequence=UINT64_MAX,.length=R2_WIRE_PAYLOAD_MAX};
    for (size_t i=0; i<input.length; ++i) input.payload[i]=(uint8_t)i;
    uint8_t wire[R2_WIRE_MAX];
    size_t size=r2_wire_encode(&input,wire);
    assert(size && size<=R2_WIRE_MAX && !wire[size-1]);
    r2_wire_parser parser={0};
    r2_frame output={0};
    for (size_t i=0; i<size; ++i) assert(r2_wire_feed(&parser,wire[i],&output)==(i==size-1));
    assert(output.sequence==input.sequence && output.length==input.length);
    assert(!memcmp(output.payload,input.payload,input.length));
    /* Untrusted byte-stream exercise under sanitizers; fixed parser memory.
     * Every oversize sequence resynchronizes at a delimiter. */
    uint32_t random=17;
    for (size_t i=0; i<100000; ++i) {
        random=random*UINT32_C(1664525)+UINT32_C(1013904223);
        (void)r2_wire_feed(&parser,(uint8_t)(random>>24),&output);
        assert(parser.used< R2_WIRE_MAX);
    }
    (void)r2_wire_feed(&parser,0,&output);
    for (size_t i=0; i<size; ++i) assert(r2_wire_feed(&parser,wire[i],&output)==(i==size-1));
    assert(parser.invalid_frames || parser.oversized_frames);

    const uint8_t board[8]={'1','2','3','4','5','6','7','8'}, hash[32]={1};
    const uint64_t scale[2]={161107316,161107316};
    r2_probe_protocol p;
    r2_probe_init(&p,123,board,hash,scale);
    input=(r2_frame){.type=R2_HELLO,.sequence=1,.length=8};
    r2_put_u64(input.payload,456);
    assert(r2_probe_handle(&p,&input,100,101,&output));
    assert(output.type==R2_HELLO && output.length==80);
    assert(r2_get_u32(output.payload+76)==R2_CAP_GRAY_MONITOR);
    assert(!r2_probe_handle(&p,&input,102,103,&output)); /* duplicate no mutation */
    input.length=16; r2_put_u64(input.payload,123); r2_put_u64(input.payload+8,456);
    for (uint8_t type=R2_CONFIG; type<=R2_CLEAR_STOP; ++type) {
        input.type=type; ++input.sequence;
        assert(r2_probe_handle(&p,&input,104,105,&output));
        assert(output.type==R2_ACK && r2_get_u32(output.payload+24)==R2_COMMAND_DISABLED);
        assert(!p.stopped && p.arm_epoch==1); /* No ARM/GOAL execution exists. */
    }
    input.type=R2_TIME_SYNC; input.length=24; ++input.sequence;
    r2_put_u64(input.payload+16,987654321);
    assert(r2_probe_handle(&p,&input,200,201,&output));
    assert(r2_get_u64(output.payload+16)==987654321);
    assert(r2_get_u64(output.payload+24)==200 && r2_get_u64(output.payload+32)==201);
    input.type=R2_STOP; input.length=16; ++input.sequence;
    assert(r2_probe_handle(&p,&input,300,301,&output));
    assert(p.stopped && p.arm_epoch==2);
    assert(r2_probe_handle(&p,&input,302,303,&output) && p.arm_epoch==2);
    r2_probe_fault(&p,R2_ACQUISITION_FAULT);
    assert(p.fault==R2_ACQUISITION_FAULT);
    r2_probe_disconnect(&p);
    assert(!p.session_id && p.stopped && p.arm_epoch==2);
    r2_encoder e[2]={{.initialized=true,.sample_us=500,.count=INT64_MIN},
                     {.initialized=true,.sample_us=500,.count=INT64_MAX}};
    r2_probe_feedback(&p,e,99,true,&output);
    assert(!(r2_get_u32(output.payload+80)&R2_FB_HEALTHY));
    assert(!(r2_get_u32(output.payload+80)&R2_FB_MOTOR_ENABLED));
    assert(r2_get_u64(output.payload+40)==UINT64_C(0x8000000000000000));
    puts("wire bounds/CRC/resync, identity, STOP and command-disabled: PASS");
    return 0;
}
