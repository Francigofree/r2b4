#include "drive_control_link.h"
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
static void response_behind_telemetry(const r2_drive_settings *settings, uint8_t request_type,
    bool partial, bool supersede_stop) {
    static r2_control_protocol endpoint;
    const uint8_t board[8]={1}, hash[32]={2};
    assert(r2_control_init(&endpoint,123,board,hash,settings));
    endpoint.probe.session_id=456;
    uint32_t raw[2]={0}; uint64_t edge[2]={0};
    r2_control_step(&endpoint,raw,edge,1000,true);
    r2_control_link stream;
    r2_control_link_init(&stream,&endpoint);
    r2_control_link_connect(&stream,true);
    r2_control_link_publish(&stream,1,1000);
    assert(stream.length>64 && !stream.current_response);
    r2_wire_parser decoded={0};
    r2_frame response;
    const uint8_t *data;
    if (partial) {
        assert(r2_control_link_tx(&stream,&data)==64);
        for (size_t i=0;i<64;++i) assert(!r2_wire_feed(&decoded,data[i],&response));
        assert(r2_control_link_consume(&stream,64));
    }
    r2_frame request={.type=request_type,.sequence=2,.length=request_type==R2_TIME_SYNC ? 24:40};
    r2_put_u64(request.payload,123); r2_put_u64(request.payload+8,456);
    r2_put_u64(request.payload+16,endpoint.drive.arm_epoch);
    if (request_type==R2_CONFIG) r2_put_u32(request.payload+24,R2_CONFIG_CONFIRM);
    uint8_t wire[R2_WIRE_MAX];
    size_t size=r2_wire_encode(&request,wire);
    assert(size<=64 && r2_control_link_receive(&stream,wire,size,1001,1001));
    assert(partial ? stream.pending_length>0:stream.current_response);
    if (supersede_stop) {
        request=(r2_frame){.type=R2_STOP,.sequence=3,.length=16};
        r2_put_u64(request.payload,123); r2_put_u64(request.payload+8,456);
        size=r2_wire_encode(&request,wire);
        assert(r2_control_link_receive(&stream,wire,size,1002,1002));
        assert(endpoint.drive.state==R2_STOP_LATCHED);
    }
    unsigned frames=0;
    for (unsigned turn=0;turn<6;++turn) {
        size=r2_control_link_tx(&stream,&data);
        assert(size<=64 && stream.length<=R2_WIRE_MAX && stream.pending_length<=R2_WIRE_MAX);
        for (size_t i=0;i<size;++i) if (r2_wire_feed(&decoded,data[i],&response)) {
            if (partial && !frames) assert(response.type==R2_FEEDBACK);
            else {
                assert(response.sequence==(supersede_stop ? 3:2));
                assert(response.type==(supersede_stop || request_type==R2_CONFIG ? R2_ACK:R2_TIME_SYNC));
                if (supersede_stop) assert(r2_get_u32(response.payload+28)==R2_STOP);
            }
            ++frames;
        }
        assert(r2_control_link_consume(&stream,size));
    }
    assert(frames==(partial ? 2:1));
}
static void acquisition_diagnostic_feedback(const r2_drive_settings *settings) {
    static r2_control_protocol endpoint;
    const uint8_t board[8]={1}, hash[32]={2};
    assert(r2_control_init(&endpoint,123,board,hash,settings));
    endpoint.probe.session_id=456;
    const uint32_t raw[2]={0};
    const uint64_t edge[2]={0};
    r2_frame reply;
    r2_control_step(&endpoint,raw,edge,1000,true);
    r2_control_feedback(&endpoint,1,&reply);
    assert(reply.length==156 && (r2_get_u32(reply.payload+80)&R2_FB_HEALTHY));
    uint32_t detail=R2_ACQ_FIFO_TIMEOUT_RIGHT|R2_ACQ_GRAY_IRQ_LEFT;
    r2_drive_record_acquisition_fault(&endpoint.drive,detail);
    r2_control_step(&endpoint,raw,edge,2000,false);
    r2_control_feedback(&endpoint,2,&reply);
    assert(reply.length==160 && r2_get_u32(reply.payload+156)==detail);
    assert(reply.payload[85]==R2_ACQUISITION_FAULT);
    assert(!(r2_get_u32(reply.payload+80)&R2_FB_HEALTHY));
    uint8_t wire[R2_WIRE_MAX];
    size_t size=r2_wire_encode(&reply,wire);
    r2_wire_parser parser={0};
    r2_frame decoded;
    for (size_t i=0;i<size;++i) {
        bool complete=r2_wire_feed(&parser,wire[i],&decoded);
        assert(complete==(i==size-1));
    }
    assert(decoded.length==160 && r2_get_u32(decoded.payload+156)==detail);
    /* A later good pair restores health but leaves cause and STOP latched. */
    r2_control_step(&endpoint,raw,edge,3000,true);
    r2_control_feedback(&endpoint,3,&reply);
    assert(reply.length==160 && (r2_get_u32(reply.payload+80)&R2_FB_HEALTHY));
    assert(reply.payload[85]==R2_ACQUISITION_FAULT);
    assert(r2_get_u32(reply.payload+156)==detail);
    r2_frame clear={.type=R2_CLEAR_STOP,.sequence=1,.length=24};
    r2_put_u64(clear.payload,123); r2_put_u64(clear.payload+8,456);
    r2_put_u64(clear.payload+16,endpoint.drive.arm_epoch);
    assert(r2_control_handle(&endpoint,&clear,3001,3001,&reply));
    assert(r2_get_u32(reply.payload+24)==R2_CONTROL_OK);
    assert(!endpoint.drive.acquisition_fault_detail);
    r2_control_feedback(&endpoint,4,&reply);
    assert(reply.length==156 && reply.payload[85]==R2_FAULT_NONE);
}
int main(void) {
    uint8_t original[R2_CONFIG_BLOB_MAX], data[R2_CONFIG_BLOB_MAX];
    size_t length=blob(original);
    r2_drive_settings settings;
    assert(r2_settings_decode(original,length,&settings));
    acquisition_diagnostic_feedback(&settings);
    response_behind_telemetry(&settings,R2_TIME_SYNC,true,false);
    response_behind_telemetry(&settings,R2_CONFIG,true,false);
    response_behind_telemetry(&settings,R2_TIME_SYNC,false,false);
    response_behind_telemetry(&settings,R2_TIME_SYNC,true,true);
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
    r2_control_feedback(&e,1,&reply);
    assert(reply.length==156 && !r2_get_u64(reply.payload+148));
    assert(!r2_get_u32(reply.payload+140) && !r2_get_u32(reply.payload+144));
    assert(!(r2_get_u32(reply.payload+80)&R2_FB_MOTOR_ENABLED));
    /* Acquisition reports real qualified edge intervals; receipt/publication
     * cannot manufacture a new estimator window when no edge arrived. */
    for (size_t i=0;i<2;++i) {
        assert(r2_encoder_update(&e.drive.encoders[i],0,1000,0,.0001,1));
        assert(r2_encoder_update(&e.drive.encoders[i],1,2000,1900,.0001,1));
        assert(r2_encoder_update(&e.drive.encoders[i],2,3000,2900,.0001,1));
        assert(r2_encoder_update(&e.drive.encoders[i],2,4000,2900,.0001,1));
    }
    r2_control_feedback(&e,2,&reply);
    assert(r2_get_u64(reply.payload+100)==1900 && r2_get_u64(reply.payload+108)==2900);
    assert(r2_get_u64(reply.payload+116)==1900 && r2_get_u64(reply.payload+124)==2900);
    assert(r2_get_u32(reply.payload+132)>=100000);
    assert(r2_get_u32(reply.payload+136)>=100000);
    /* Only an explicitly attached motor image can report actual output. */
    e.motor_capable=true; e.applied_output_ppm[0]=250000;
    e.applied_output_ppm[1]=-250000; e.applied_output_us=4010; e.applied_sequence=10;
    r2_control_feedback(&e,3,&reply);
    assert(r2_get_u64(reply.payload+24)==10 && r2_get_u64(reply.payload+148)==4010);
    assert(r2_get_u32(reply.payload+140)==250000);
    assert(r2_get_u32(reply.payload+144)==(uint32_t)-250000);
    assert(r2_get_u32(reply.payload+80)&R2_FB_MOTOR_ENABLED);
    e.motor_capable=false;
    r2_control_feedback(&e,4,&reply);
    assert(!r2_get_u32(reply.payload+140) && !r2_get_u64(reply.payload+148));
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
    /* The real USB link must latch STOP behind partial TX and keep servicing
     * safety under RX noise, even when the peer never drains telemetry. */
    assert(r2_control_init(&e,123,board,hash,&settings));
    r2_control_link link;
    r2_control_link_init(&link,&e);
    r2_control_link_connect(&link,true);
    q=(r2_frame){.type=R2_HELLO,.sequence=1,.length=8};
    r2_put_u64(q.payload,456);
    uint8_t wire[R2_WIRE_MAX];
    size_t wire_length=r2_wire_encode(&q,wire);
    assert(r2_control_link_receive(&link,wire,wire_length,1000,1000));
    const uint8_t *tx;
    size_t available=r2_control_link_tx(&link,&tx);
    assert(available==64);
    parser=(r2_wire_parser){0};
    for (size_t i=0;i<available;++i) assert(!r2_wire_feed(&parser,tx[i],&reply));
    assert(r2_control_link_consume(&link,available));
    q=(r2_frame){.type=R2_STOP,.sequence=2,.length=16};
    r2_put_u64(q.payload,123); r2_put_u64(q.payload+8,456);
    wire_length=r2_wire_encode(&q,wire);
    assert(r2_control_link_receive(&link,wire,wire_length,1001,1001));
    assert(e.drive.state==R2_STOP_LATCHED);
    unsigned frames=0;
    for (unsigned turn=0;turn<4;++turn) {
        available=r2_control_link_tx(&link,&tx);
        assert(available<=64);
        for (size_t i=0;i<available;++i) {
            if (r2_wire_feed(&parser,tx[i],&reply)) {
                assert(reply.type==(frames==0 ? R2_HELLO:R2_ACK));
                if (frames==1) assert(reply.sequence==2);
                ++frames;
            }
        }
        assert(r2_control_link_consume(&link,available));
    }
    assert(frames==2);
    r2_control_link_connect(&link,false);
    assert(!e.probe.session_id && e.drive.state==R2_STOP_LATCHED);
    assert(r2_control_link_tx(&link,&tx)==0);

    assert(r2_control_init(&e,123,board,hash,&settings));
    r2_control_link_init(&link,&e); r2_control_link_connect(&link,true);
    e.probe.session_id=456;
    uint32_t raw[2]={0}; uint64_t edge[2]={0};
    r2_control_step(&e,raw,edge,1000,true);
    assert(r2_drive_arm(&e.drive,123,456,1,7,1000));
    r2_drive_goal goal={.boot_id=123,.session_id=456,.arm_epoch=1,.sequence=1,
        .issued_us=1000,.expires_us=6000,.config_revision=7,.speed_mps={.2,.2}};
    assert(r2_drive_goal_accept(&e.drive,&goal,1000));
    for (uint64_t i=1;i<=20000;++i) {
        for (size_t j=0;j<64;++j) wire[j]=(uint8_t)random32();
        uint64_t now=1000+i*1000;
        assert(r2_control_link_receive(&link,wire,64,now,now));
        r2_control_step(&e,raw,edge,now,true);
        r2_control_link_publish(&link,i,now); /* peer deliberately never reads */
        assert(link.length<=R2_WIRE_MAX && link.pending_length<=R2_WIRE_MAX);
        if (now>=6000) {
            assert(e.drive.state==R2_STOP_LATCHED && e.drive.fault==R2_LEASE_EXPIRED);
            assert(e.drive.output[0]==0 && e.drive.output[1]==0);
        }
    }
    assert(!r2_control_link_receive(&link,wire,65,20001000,20001000));
    puts("control config/decoder/link/flood: PASS");
    return 0;
}
