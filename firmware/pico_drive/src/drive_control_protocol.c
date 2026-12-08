#include "drive_control_protocol.h"
#include <float.h>
#include <limits.h>
#include <math.h>
#include <string.h>

_Static_assert(sizeof(double)==8 && DBL_MANT_DIG==53 && DBL_MAX_EXP==1024,
    "DRC1 requires IEEE-754 binary64");

static double get_double(const uint8_t *p) {
    uint64_t bits=r2_get_u64(p);
    double value;
    memcpy(&value,&bits,sizeof(value));
    return value;
}
bool r2_settings_decode(const uint8_t *b, size_t length, r2_drive_settings *s) {
    if (!b || !s || length<124 || length>R2_CONFIG_BLOB_MAX || memcmp(b,"DRC1",4)) return false;
    memset(s,0,sizeof(*s));
    s->drive.revision=r2_get_u32(b+4);
    uint32_t flags=r2_get_u32(b+8);
    if (flags&~UINT32_C(31)) return false;
    s->brake=(flags&1)!=0;
    s->pull_up[0]=(flags&2)!=0; s->pull_up[1]=(flags&4)!=0;
    s->motor_invert[0]=(flags&8)!=0; s->motor_invert[1]=(flags&16)!=0;
    s->pwm_frequency_hz=r2_get_u32(b+12);
    s->track_width_m=get_double(b+16);
    s->drive.metres_per_count[0]=get_double(b+24);
    s->drive.metres_per_count[1]=get_double(b+32);
    s->drive.kp=get_double(b+40); s->drive.ki=get_double(b+48);
    s->drive.integral_limit=get_double(b+56); s->drive.output_limit=get_double(b+64);
    s->drive.maximum_speed_mps=get_double(b+72); s->drive.minimum_speed_mps=get_double(b+80);
    s->drive.maximum_observed_speed_mps=get_double(b+88);
    for (size_t i=0; i<2; ++i) {
        uint32_t polarity=r2_get_u32(b+96+4*i);
        if (polarity!=1 && polarity!=UINT32_MAX) return false;
        s->drive.polarity[i]=polarity==1 ? 1 : -1;
    }
    s->drive.maximum_lease_us=r2_get_u32(b+104);
    s->drive.maximum_sample_gap_us=r2_get_u32(b+108);
    s->drive.missing_edge_us=r2_get_u32(b+112);
    s->drive.servo_period_us=r2_get_u32(b+116);
    s->drive.reversal_hold_us=r2_get_u32(b+120);
    if (!isfinite(s->track_width_m) || s->track_width_m<=0 || !s->brake
            || s->pwm_frequency_hz<1000 || s->pwm_frequency_hz>50000
            || s->drive.servo_period_us<1000
            || s->drive.maximum_sample_gap_us<s->drive.servo_period_us
            || s->drive.maximum_sample_gap_us>100000
            || s->drive.maximum_lease_us<s->drive.maximum_sample_gap_us
            || s->drive.maximum_lease_us>1000000
            || s->drive.missing_edge_us<s->drive.maximum_sample_gap_us
            || s->drive.missing_edge_us>1000000
            || s->drive.reversal_hold_us>s->drive.maximum_lease_us) return false;
    if (s->drive.maximum_observed_speed_mps>100) return false; /* i32 um/s feedback */
    size_t cursor=124;
    for (size_t i=0; i<4; ++i) {
        if (length-cursor<4) return false;
        size_t count=r2_get_u32(b+cursor); cursor+=4;
        if (count<2 || count>R2B4_DRIVE_CURVE_POINTS || count>(length-cursor)/16) return false;
        s->drive.curves[i].count=count;
        for (size_t j=0; j<count; ++j) {
            s->drive.curves[i].points[j]=(r2_curve_point){get_double(b+cursor),get_double(b+cursor+8)};
            cursor+=16;
        }
    }
    return cursor==length && r2_drive_config_valid(&s->drive);
}
static void abort_stage(r2_control_protocol *e) {
    e->stage_id=0; e->stage_used=0; e->stage_length=0;
}
static void sync_state(r2_control_protocol *e) {
    e->probe.arm_epoch=e->drive.arm_epoch;
    e->probe.stopped=e->drive.state==R2_STOP_LATCHED;
    e->probe.fault=e->drive.fault;
    if (e->probe.stopped) abort_stage(e);
}
static void stop(r2_control_protocol *e, r2_drive_fault fault) {
    r2_drive_stop(&e->drive,fault);
    /* Motion revocation does not invalidate the last paired acquisition. */
    if (fault!=R2_STOP_REQUESTED && fault!=R2_LEASE_EXPIRED)
        e->drive.acquisition_valid=false;
    e->baseline_pending=true; e->baseline_after_us=e->last_time_us;
    e->session_configured=false;
    sync_state(e);
}
static bool check_time(r2_control_protocol *e, uint64_t now) {
    if (e->time_valid && now<e->last_time_us) {
        stop(e,R2_TIMING_FAULT); return false;
    }
    e->time_valid=true; e->last_time_us=now;
    if (e->stage_id && now-e->stage_started_us>=R2_CONFIG_TRANSFER_US) abort_stage(e);
    return true;
}
bool r2_control_init(r2_control_protocol *e, uint64_t boot, const uint8_t board[8],
    const uint8_t hash[32], const r2_drive_settings *hardware) {
    if (!e || !board || !hash || !hardware) return false;
    memset(e,0,sizeof(*e));
    if (!r2_drive_init(&e->drive,&hardware->drive,boot)) return false;
    e->settings=*hardware;
    uint64_t step[2];
    for (size_t i=0; i<2; ++i) {
        double pm=hardware->drive.metres_per_count[i]*1e12;
        if (!isfinite(pm) || pm<1 || pm>=0x1p64) return false;
        step[i]=(uint64_t)round(pm);
    }
    r2_probe_init(&e->probe,boot,board,hash,step);
    return true;
}
void r2_control_disconnect(r2_control_protocol *e) {
    if (!e) return;
    stop(e,R2_STOP_REQUESTED);
    r2_probe_disconnect(&e->probe);
}
void r2_control_fault(r2_control_protocol *e, r2_drive_fault reason) {
    if (e) stop(e,reason);
}
static void ack(const r2_control_protocol *e, const r2_frame *q, uint32_t result, r2_frame *r) {
    *r=(r2_frame){.type=R2_ACK,.sequence=q->sequence,.length=60};
    r2_put_u64(r->payload,e->probe.boot_id); r2_put_u64(r->payload+8,e->probe.session_id);
    r2_put_u64(r->payload+16,e->drive.arm_epoch);
    r2_put_u32(r->payload+24,result); r2_put_u32(r->payload+28,q->type);
    r2_put_u32(r->payload+32,e->configured ? e->drive.config.revision : 0);
    r2_put_u32(r->payload+36,e->applied_crc); r2_put_u32(r->payload+40,e->applied_length);
    r2_put_u32(r->payload+44,e->stage_used); r2_put_u64(r->payload+48,e->stage_id);
    r->payload[56]=(uint8_t)e->drive.state; r->payload[57]=(uint8_t)e->drive.fault;
    bool fresh=!e->baseline_pending && e->drive.acquisition_valid && e->drive.time_initialized
        && e->last_time_us>=e->drive.now_us
        && e->last_time_us-e->drive.now_us<=e->drive.config.maximum_sample_gap_us;
    r->payload[58]=(uint8_t)fresh; /* baseline-ready, reserved byte 59 stays zero */
}
static uint32_t configure(r2_control_protocol *e, const r2_frame *q, uint64_t now) {
    if (e->drive.state!=R2_DISARMED) return R2_CONTROL_STATE;
    if (q->length==40 && r2_get_u32(q->payload+24)==R2_CONFIG_CONFIRM) {
        if (e->stage_id || !e->configured || r2_get_u32(q->payload+28)!=e->drive.config.revision
                || r2_get_u32(q->payload+32)!=e->applied_crc
                || r2_get_u32(q->payload+36)!=e->applied_length) return R2_CONTROL_INVALID;
        e->session_configured=true;
        return R2_CONTROL_OK;
    }
    if (q->length<36) { abort_stage(e); return R2_CONTROL_INVALID; }
    uint32_t op=r2_get_u32(q->payload+24);
    uint64_t id=r2_get_u64(q->payload+28);
    if (op==R2_CONFIG_BEGIN) {
        abort_stage(e); e->session_configured=false;
        if (q->length!=48 || id!=q->sequence) return R2_CONTROL_INVALID;
        uint32_t length=r2_get_u32(q->payload+36), revision=r2_get_u32(q->payload+44);
        /* Same revision may only be re-acknowledged for the exact same blob.
         * New revisions increase for the whole boot, including reconnects. */
        if (length<124 || length>R2_CONFIG_BLOB_MAX || !revision
                || revision<e->highest_revision) return R2_CONTROL_INVALID;
        e->stage_id=id; e->stage_length=length; e->stage_used=0;
        e->stage_crc=r2_get_u32(q->payload+40); e->stage_revision=revision;
        e->stage_started_us=now;
        return R2_CONTROL_OK;
    }
    if (!id || id!=e->stage_id) { abort_stage(e); return R2_CONTROL_TRANSFER; }
    if (op==R2_CONFIG_CHUNK) {
        if (q->length<=40 || r2_get_u32(q->payload+36)!=e->stage_used
                || (uint32_t)(q->length-40)>e->stage_length-e->stage_used) {
            abort_stage(e); return R2_CONTROL_TRANSFER;
        }
        size_t size=(size_t)q->length-40;
        memcpy(e->staging+e->stage_used,q->payload+40,size);
        e->stage_used+=(uint32_t)size;
        return R2_CONTROL_OK;
    }
    if (op!=R2_CONFIG_APPLY || q->length!=36 || e->stage_used!=e->stage_length
            || r2_crc32(e->staging,e->stage_length)!=e->stage_crc
            || !r2_settings_decode(e->staging,e->stage_length,&e->candidate)
            || e->candidate.drive.revision!=e->stage_revision) {
        abort_stage(e); return R2_CONTROL_TRANSFER;
    }
    const r2_drive_settings *c=&e->candidate, *h=&e->settings;
    for (size_t i=0; i<2; ++i) {
        /* Host CONFIG cannot silently change the running PIO acquisition. */
        if (c->drive.metres_per_count[i]!=h->drive.metres_per_count[i]
                || c->drive.polarity[i]!=h->drive.polarity[i] || c->pull_up[i]!=h->pull_up[i]) {
            abort_stage(e); return R2_CONTROL_INVALID;
        }
    }
    if ((e->configured && e->stage_revision==e->highest_revision
            && (e->stage_crc!=e->applied_crc || e->stage_length!=e->applied_length))
            || e->drive.arm_epoch==UINT64_MAX) {
        abort_stage(e); return R2_CONTROL_INVALID;
    }
    uint64_t epoch=e->drive.arm_epoch+1;
    r2_encoder encoders[2]={e->drive.encoders[0],e->drive.encoders[1]};
    /* Single caller owns cycle boundaries. Decode and validation finished
     * before this commit. No writer can observe a partial configuration. */
    if (!r2_drive_init(&e->drive,&c->drive,e->probe.boot_id)) return R2_CONTROL_INVALID;
    e->settings=*c;
    e->drive.arm_epoch=epoch;
    for (size_t i=0; i<2; ++i) {
        e->drive.encoders[i]=encoders[i]; /* continuous boot-local X4 position */
        e->drive.encoders[i].speed_mps=0; e->drive.encoders[i].velocity_valid=false;
        e->drive.encoders[i].direction=0; e->drive.encoders[i].edge_us=0;
        e->drive.encoders[i].velocity_window_start_us=0;
        e->drive.encoders[i].velocity_window_end_us=0;
        e->drive.encoders[i].speed_uncertainty_mps=0;
        e->drive.encoders[i].window_speed_mps=0;
    }
    e->configured=true; e->session_configured=true;
    e->applied_crc=e->stage_crc; e->applied_length=e->stage_length;
    e->highest_revision=e->stage_revision;
    e->baseline_pending=true; e->baseline_after_us=e->last_time_us;
    abort_stage(e); sync_state(e);
    return R2_CONTROL_OK;
}
static bool identity(const r2_control_protocol *e, const r2_frame *q) {
    return e->probe.session_id && q->length>=16
        && r2_get_u64(q->payload)==e->probe.boot_id
        && r2_get_u64(q->payload+8)==e->probe.session_id;
}
bool r2_control_handle(r2_control_protocol *e, const r2_frame *q,
    uint64_t received, uint64_t sent, r2_frame *r) {
    if (!e || !q || !r || !e->probe.boot_id || !q->sequence
            || q->length>R2_WIRE_PAYLOAD_MAX) return false;
    /* Noise and a previous connection cannot advance the model's clock. */
    if (q->type==R2_HELLO) {
        if (!r2_probe_handle(&e->probe,q,received,sent,r)) return false;
        if (!check_time(e,received) || sent<received) return false;
        (void)check_time(e,sent);
        r2_put_u32(r->payload+76,(uint32_t)(R2_CAP_GRAY_MONITOR|R2_CAP_CONTROL_MODEL)
            | (e->motor_capable ? (uint32_t)R2_CAP_MOTOR:0));
        return true;
    }
    if (!identity(e,q)) return false;
    if (q->type==R2_STOP && q->length==16) {
        if (sent<received) stop(e,R2_TIMING_FAULT);
        else if (check_time(e,received)) (void)check_time(e,sent);
        stop(e,R2_STOP_REQUESTED); /* repeated/old STOP is always restrictive */
        if (q->sequence>e->probe.last_request) e->probe.last_request=q->sequence;
        ack(e,q,R2_CONTROL_OK,r); return true;
    }
    if (q->sequence<=e->probe.last_request) return false;
    if (!check_time(e,received) || sent<received) { stop(e,R2_TIMING_FAULT); return false; }
    (void)check_time(e,sent);
    if (q->type==R2_TIME_SYNC) return r2_probe_handle(&e->probe,q,received,sent,r);
    e->probe.last_request=q->sequence;
    uint32_t result=R2_CONTROL_INVALID;
    if (q->length<24 || r2_get_u64(q->payload+16)!=e->drive.arm_epoch) {
        ack(e,q,result,r); return true;
    }
    if (q->type==R2_CONFIG) result=configure(e,q,sent);
    else if (q->type==R2_CLEAR_STOP && q->length==24) {
        bool fresh=e->drive.acquisition_valid && e->drive.time_initialized
            && sent>=e->drive.now_us
            && sent-e->drive.now_us<=e->drive.config.maximum_sample_gap_us;
        result=fresh && r2_drive_clear_stop(&e->drive,e->probe.boot_id,e->drive.arm_epoch)
            ? R2_CONTROL_OK : R2_CONTROL_STATE;
        if (result==R2_CONTROL_OK) {
            ++e->drive.arm_epoch; /* revoke anything queued for the stopped epoch */
            e->baseline_pending=true; e->baseline_after_us=sent;
        }
        /* Explicit CONFIG CONFIRM may restore approval without retransmission. */
    } else if ((q->type==R2_ARM_ZERO && q->length==48)
            || (q->type==R2_GOAL && (q->length==56 || q->length==64))) {
        if (!e->configured || !e->session_configured || e->stage_id
                || r2_get_u32(q->payload+24)!=e->drive.config.revision
                || r2_get_u32(q->payload+28)!=e->applied_crc) result=R2_CONTROL_STATE;
        else if (q->type==R2_ARM_ZERO) {
            uint64_t issued=r2_get_u64(q->payload+32), expires=r2_get_u64(q->payload+40);
            bool valid=!e->baseline_pending && issued<=sent && sent<expires && expires>issued
                && expires-issued<=e->drive.config.maximum_lease_us;
            result=valid && r2_drive_arm(&e->drive,e->probe.boot_id,e->probe.session_id,
                e->drive.arm_epoch,e->drive.config.revision,sent) ? R2_CONTROL_OK : R2_CONTROL_STATE;
            if (result==R2_CONTROL_OK) e->drive.deadline_us=expires;
        } else {
            r2_drive_goal goal={.boot_id=e->probe.boot_id,.session_id=e->probe.session_id,
                .arm_epoch=e->drive.arm_epoch,.sequence=q->sequence,
                .config_revision=e->drive.config.revision,.issued_us=r2_get_u64(q->payload+32),
                .expires_us=r2_get_u64(q->payload+40)};
            if (q->length==64) goal.transition_until_us=r2_get_u64(q->payload+56);
            for (size_t i=0; i<2; ++i) {
                uint32_t bits=r2_get_u32(q->payload+48+4*i);
                int64_t signed_speed=bits<UINT32_C(0x80000000) ? (int64_t)bits : (int64_t)bits-INT64_C(0x100000000);
                goal.speed_mps[i]=(double)signed_speed/1e6;
            }
            result=r2_drive_goal_accept(&e->drive,&goal,sent) ? R2_CONTROL_OK : R2_CONTROL_STATE;
        }
    }
    sync_state(e);
    if (e->probe.stopped) e->session_configured=false;
    ack(e,q,result,r); return true;
}
void r2_control_step(r2_control_protocol *e, const uint32_t raw[2],
    const uint64_t edge[2], uint64_t now, bool healthy) {
    if (!e || !check_time(e,now)) return;
    if (e->baseline_pending && now<=e->baseline_after_us) {
        stop(e,R2_TIMING_FAULT); return;
    }
    r2_drive_step(&e->drive,raw,edge,now,healthy);
    if (e->drive.acquisition_valid) e->baseline_pending=false;
    sync_state(e);
    if (e->probe.stopped) e->session_configured=false;
}
void r2_control_feedback(const r2_control_protocol *e, uint64_t sequence, r2_frame *r) {
    r2_probe_feedback(&e->probe,e->drive.encoders,sequence,e->drive.acquisition_valid,r);
    r->length=156;
    r2_put_u64(r->payload+24,e->motor_capable ? e->applied_sequence:e->drive.sequence);
    r->payload[84]=(uint8_t)e->drive.state;
    /* Acquisition health and a latched command/control fault are independent.
     * A later healthy sample can justify explicit CLEAR, never implicit ARM. */
    uint32_t flags=r2_get_u32(r->payload+80)&~(uint32_t)R2_FB_HEALTHY;
    if (e->drive.acquisition_valid && e->drive.encoders[0].initialized
            && e->drive.encoders[1].initialized) flags|=R2_FB_HEALTHY;
    if (e->motor_capable && (e->applied_output_ppm[0] || e->applied_output_ppm[1]))
        flags|=R2_FB_MOTOR_ENABLED;
    r2_put_u32(r->payload+80,flags);
    r2_put_u32(r->payload+88,e->configured ? e->drive.config.revision : 0);
    r2_put_u32(r->payload+92,e->applied_crc); r2_put_u32(r->payload+96,e->applied_length);
    for (size_t i=0;i<2;++i) {
        const r2_encoder *encoder=&e->drive.encoders[i];
        /* Original qualified edge-window speed, not the local PI's later
         * no-edge age bound. Publication is not a new velocity measurement. */
        bool qualified=encoder->velocity_valid && isfinite(encoder->window_speed_mps)
            && fabs(encoder->window_speed_mps)*1e6<=INT32_MAX;
        int32_t speed=qualified ? (int32_t)llround(encoder->window_speed_mps*1e6):0;
        if (!qualified) flags&=~(uint32_t)(i ? R2_FB_RIGHT_VELOCITY:R2_FB_LEFT_VELOCITY);
        r2_put_u32(r->payload+72+4*i,(uint32_t)speed);
        r2_put_u64(r->payload+100+16*i,encoder->velocity_window_start_us);
        r2_put_u64(r->payload+108+16*i,encoder->velocity_window_end_us);
        double uncertainty=ceil(encoder->speed_uncertainty_mps*1e6);
        uint32_t bounded=isfinite(uncertainty) && uncertainty>=0 && uncertainty<UINT32_MAX
            ? (uint32_t)uncertainty:UINT32_MAX;
        r2_put_u32(r->payload+132+4*i,bounded);
        r2_put_u32(r->payload+140+4*i,e->motor_capable ? (uint32_t)e->applied_output_ppm[i]:0);
    }
    r2_put_u32(r->payload+80,flags);
    r2_put_u64(r->payload+148,e->motor_capable ? e->applied_output_us:0);
    if (e->drive.fault==R2_ACQUISITION_FAULT && e->drive.acquisition_fault_detail) {
        r2_put_u32(r->payload+156,e->drive.acquisition_fault_detail);
        r->length=160;
    }
}
