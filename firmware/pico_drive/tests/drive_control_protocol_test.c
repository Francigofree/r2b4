#include "drive_control_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static void put_double(uint8_t *out, double value) {
    uint64_t bits;
    memcpy(&bits,&value,8);
    r2_put_u64(out,bits);
}
static size_t blob(uint8_t *out) {
    memset(out,0,R2_CONFIG_BLOB_MAX);
    memcpy(out,"DRC1",4); r2_put_u32(out+4,7); r2_put_u32(out+8,1); r2_put_u32(out+12,8000);
    const double values[]={.3557,.0001,.0001,.25,.6,.75,.75,.5,.05,1.5};
    for (size_t i=0;i<10;++i) put_double(out+16+8*i,values[i]);
    r2_put_u32(out+96,1); r2_put_u32(out+100,1);
    const uint32_t timing[]={100000,3000,150000,1000,2000};
    for (size_t i=0;i<5;++i) r2_put_u32(out+104+4*i,timing[i]);
    size_t used=124;
    for (size_t i=0;i<4;++i) {
        r2_put_u32(out+used,2); used+=4;
        put_double(out+used,.05); put_double(out+used+8,.0625);
        put_double(out+used+16,.5); put_double(out+used+24,.625); used+=32;
    }
    return used;
}
static uint32_t random32(void) {
    static uint32_t state=UINT32_C(0x9241aef3);
    state^=state<<13; state^=state>>17; state^=state<<5;
    return state;
}
int main(void) {
    uint8_t original[R2_CONFIG_BLOB_MAX], data[R2_CONFIG_BLOB_MAX];
    size_t length=blob(original);
    r2_drive_settings settings;
    assert(r2_settings_decode(original,length,&settings));
    for (size_t size=0;size<length;++size) assert(!r2_settings_decode(original,size,&settings));
    assert(!r2_settings_decode(original,length+1,&settings));
    for (size_t i=0;i<50000;++i) {
        memcpy(data,original,sizeof(data));
        size_t offset=random32()%(uint32_t)length;
        data[offset]^=(uint8_t)(1u<<(random32()%8));
        (void)r2_settings_decode(data,length,&settings);
    }
    assert(r2_settings_decode(original,length,&settings));
    static r2_control_protocol e;
    const uint8_t board[8]={1}, hash[32]={2};
    assert(r2_control_init(&e,123,board,hash,&settings));
    r2_frame q={.type=R2_HELLO,.sequence=1,.length=8}, reply;
    r2_put_u64(q.payload,456);
    assert(r2_control_handle(&e,&q,1000,1000,&reply));
    assert(r2_get_u32(reply.payload+76)==(R2_CAP_GRAY_MONITOR|R2_CAP_CONTROL_MODEL));
    r2_wire_parser parser={0};
    for (size_t i=0;i<100000;++i) {
        (void)r2_wire_feed(&parser,(uint8_t)random32(),&q);
        assert(parser.used<=sizeof(parser.encoded));
    }
    for (uint64_t i=2;i<20002;++i) {
        q=(r2_frame){.type=(uint8_t)(R2_CONFIG+random32()%4),.sequence=i,
            .length=(uint16_t)(16+random32()%(R2_WIRE_PAYLOAD_MAX-15))};
        for (size_t j=16;j<q.length;++j) q.payload[j]=(uint8_t)random32();
        r2_put_u64(q.payload,123); r2_put_u64(q.payload+8,456);
        if (q.length>=24) r2_put_u64(q.payload+16,e.drive.arm_epoch);
        (void)r2_control_handle(&e,&q,1000+i,1000+i,&reply);
        assert(e.drive.output[0]==0 && e.drive.output[1]==0);
        assert(!e.configured);
    }
    puts("control config/decoder/noise: PASS");
    return 0;
}
