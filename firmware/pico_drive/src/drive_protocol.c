#include "drive_protocol.h"
#include "cobs.h"
#include <limits.h>
#include <math.h>
#include <string.h>

uint64_t r2_get_u64(const uint8_t *p) {
    uint64_t n=0;
    for (unsigned i=0; i<8; ++i) n |= (uint64_t)p[i] << (8*i);
    return n;
}
void r2_put_u64(uint8_t *p, uint64_t n) {
    for (unsigned i=0; i<8; ++i) p[i]=(uint8_t)(n >> (8*i));
}
uint32_t r2_get_u32(const uint8_t *p) {
    uint32_t n=0;
    for (unsigned i=0; i<4; ++i) n |= (uint32_t)p[i] << (8*i);
    return n;
}
void r2_put_u32(uint8_t *p, uint32_t n) {
    for (unsigned i=0; i<4; ++i) p[i]=(uint8_t)(n >> (8*i));
}
uint32_t r2_crc32(const uint8_t *p, size_t length) {
    uint32_t crc=UINT32_MAX;
    for (size_t i=0; i<length; ++i) {
        crc ^= p[i];
        for (unsigned bit=0; bit<8; ++bit)
            crc=(crc>>1) ^ (UINT32_C(0xedb88320) & (0u-(crc&1u)));
    }
    return ~crc;
}
static bool valid_type(uint8_t type) { return type>=R2_HELLO && type<=R2_CLEAR_STOP; }
size_t r2_wire_encode(const r2_frame *f, uint8_t out[R2_WIRE_MAX]) {
    if (!f || !out || !valid_type(f->type) || !f->sequence
            || f->length>R2_WIRE_PAYLOAD_MAX) return 0;
    uint8_t raw[R2_WIRE_RAW_MAX]={'R','2',R2_WIRE_VERSION,f->type};
    raw[4]=(uint8_t)f->length; raw[5]=(uint8_t)(f->length>>8);
    r2_put_u64(raw+8,f->sequence);
    memcpy(raw+16,f->payload,f->length);
    size_t length=16u+f->length;
    r2_put_u32(raw+length,r2_crc32(raw,length));
    cobs_encode_result result=cobs_encode(out,R2_WIRE_MAX-1,raw,length+4);
    if (result.status!=COBS_ENCODE_OK || result.out_len>=R2_WIRE_MAX) return 0;
    out[result.out_len]=0;
    return result.out_len+1;
}
static bool decode(const uint8_t *in, size_t length, r2_frame *f) {
    uint8_t raw[R2_WIRE_RAW_MAX];
    cobs_decode_result result=cobs_decode(raw,sizeof(raw),in,length);
    if (result.status!=COBS_DECODE_OK || result.out_len<20) return false;
    size_t payload=(size_t)raw[4] + ((size_t)raw[5]<<8);
    if (raw[0]!='R' || raw[1]!='2' || raw[2]!=R2_WIRE_VERSION || !valid_type(raw[3])
            || raw[6] || raw[7] || payload>R2_WIRE_PAYLOAD_MAX
            || result.out_len!=payload+20 || !r2_get_u64(raw+8)
            || r2_get_u32(raw+16+payload)!=r2_crc32(raw,16+payload)) return false;
    r2_frame complete={.type=raw[3],.sequence=r2_get_u64(raw+8),.length=(uint16_t)payload};
    memcpy(complete.payload,raw+16,payload);
    *f=complete;
    return true;
}
static void increment(uint32_t *value) { if (*value<UINT32_MAX) ++*value; }
bool r2_wire_feed(r2_wire_parser *p, uint8_t byte, r2_frame *f) {
    if (!p || !f) return false;
    if (byte) {
        if (!p->discarding) {
            if (p->used==sizeof(p->encoded)) {
                p->discarding=true; p->used=0; increment(&p->oversized_frames);
            } else p->encoded[p->used++]=byte;
        }
        return false;
    }
    bool accepted=false;
    if (!p->discarding && p->used) {
        accepted=decode(p->encoded,p->used,f);
        if (!accepted) increment(&p->invalid_frames);
    }
    p->used=0; p->discarding=false;
    return accepted;
}
void r2_probe_init(r2_probe_protocol *p, uint64_t boot, const uint8_t board[8],
    const uint8_t config[32], const uint64_t step_pm[2]) {
    *p=(r2_probe_protocol){.boot_id=boot,.arm_epoch=1};
    memcpy(p->board_id,board,8); memcpy(p->config_sha256,config,32);
    p->metres_per_count_pm[0]=step_pm[0]; p->metres_per_count_pm[1]=step_pm[1];
}
void r2_probe_disconnect(r2_probe_protocol *p) {
    p->session_id=0; p->last_request=0; /* Never clear a STOP or acquisition fault. */
}
void r2_probe_fault(r2_probe_protocol *p, r2_drive_fault reason) {
    if (!p->stopped && p->arm_epoch<UINT64_MAX) ++p->arm_epoch;
    p->stopped=true;
    if (p->fault==R2_FAULT_NONE || (p->fault==R2_STOP_REQUESTED && reason!=R2_STOP_REQUESTED))
        p->fault=reason;
}
static void ack(const r2_probe_protocol *p, const r2_frame *q, uint32_t result, r2_frame *r) {
    *r=(r2_frame){.type=R2_ACK,.sequence=q->sequence,.length=32};
    r2_put_u64(r->payload,p->boot_id); r2_put_u64(r->payload+8,p->session_id);
    r2_put_u64(r->payload+16,p->arm_epoch);
    r2_put_u32(r->payload+24,result); r2_put_u32(r->payload+28,q->type);
}
bool r2_probe_handle(r2_probe_protocol *p, const r2_frame *q,
    uint64_t received, uint64_t sent, r2_frame *r) {
    if (!p || !q || !r || !p->boot_id || !q->sequence || sent<received) return false;
    if (q->type==R2_HELLO) {
        if (q->length!=8 || !r2_get_u64(q->payload)
                || (p->session_id && p->session_id!=r2_get_u64(q->payload))
                || q->sequence<=p->last_request) return false;
        p->session_id=r2_get_u64(q->payload); p->last_request=q->sequence;
        *r=(r2_frame){.type=R2_HELLO,.sequence=q->sequence,.length=80};
        r2_put_u64(r->payload,p->boot_id); r2_put_u64(r->payload+8,p->session_id);
        memcpy(r->payload+16,p->board_id,8); memcpy(r->payload+24,p->config_sha256,32);
        r2_put_u64(r->payload+56,p->metres_per_count_pm[0]);
        r2_put_u64(r->payload+64,p->metres_per_count_pm[1]);
        r2_put_u32(r->payload+72,1); /* firmware ABI */
        r2_put_u32(r->payload+76,R2_CAP_GRAY_MONITOR); /* No motor authority. */
        return true;
    }
    if (!p->session_id || q->length<16 || r2_get_u64(q->payload)!=p->boot_id
            || r2_get_u64(q->payload+8)!=p->session_id) return false;
    if (q->type==R2_STOP && q->length==16) {
        r2_probe_fault(p,R2_STOP_REQUESTED); /* Idempotent even on duplicate STOP. */
        if (q->sequence>p->last_request) p->last_request=q->sequence;
        ack(p,q,0,r); return true;
    }
    if (q->sequence<=p->last_request) return false;
    if (q->type==R2_TIME_SYNC && q->length==24) {
        *r=(r2_frame){.type=R2_TIME_SYNC,.sequence=q->sequence,.length=40};
        memcpy(r->payload,q->payload,24);
        r2_put_u64(r->payload+24,received); r2_put_u64(r->payload+32,sent);
    } else if (q->type>=R2_CONFIG && q->type<=R2_CLEAR_STOP) {
        ack(p,q,R2_COMMAND_DISABLED,r);
    } else return false;
    p->last_request=q->sequence;
    return true;
}
void r2_probe_feedback(const r2_probe_protocol *p, const r2_encoder e[2],
    uint64_t sequence, bool healthy, r2_frame *r) {
    *r=(r2_frame){.type=R2_FEEDBACK,.sequence=sequence,.length=88};
    r2_put_u64(r->payload,p->boot_id); r2_put_u64(r->payload+8,p->session_id);
    uint64_t captured=e[0].sample_us<e[1].sample_us ? e[0].sample_us:e[1].sample_us;
    r2_put_u64(r->payload+16,captured);
    /* applied command sequence is zero; no goal exists in this endpoint. */
    r2_put_u64(r->payload+32,p->arm_epoch);
    uint32_t flags=R2_FB_GRAY_MONITOR;
    healthy=healthy && e[0].initialized && e[1].initialized
        && (p->fault==R2_FAULT_NONE || p->fault==R2_STOP_REQUESTED);
    for (size_t i=0; i<2; ++i) {
        r2_put_u64(r->payload+40+8*i,(uint64_t)e[i].count);
        r2_put_u64(r->payload+56+8*i,e[i].edge_us);
        if (e[i].velocity_valid && isfinite(e[i].speed_mps)
                && fabs(e[i].speed_mps)*1e6<=INT32_MAX) {
            int32_t speed=(int32_t)llround(e[i].speed_mps*1e6);
            r2_put_u32(r->payload+72+4*i,(uint32_t)speed);
            flags |= i ? R2_FB_RIGHT_VELOCITY:R2_FB_LEFT_VELOCITY;
        }
    }
    if (healthy) flags |= R2_FB_HEALTHY;
    r2_put_u32(r->payload+80,flags);
    r->payload[84]=(uint8_t)(p->stopped ? R2_STOP_LATCHED:R2_DISARMED);
    r->payload[85]=(uint8_t)p->fault;
}
