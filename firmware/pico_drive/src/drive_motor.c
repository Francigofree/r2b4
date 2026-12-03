#include "drive_motor.h"
#include <math.h>
#include <string.h>

void r2_motor_zero(r2_motor_output *o, uint64_t now) {
    if (!o) return;
    for (size_t i=0;i<2;++i) {
        if (!o->zero[i]) o->zero_since_us[i]=now;
        o->zero[i]=true;
        o->level[i][0]=o->level[i][1]=0;
        o->applied[i]=0;
    }
    o->now_us=now;
}
bool r2_motor_init(r2_motor_output *o, const r2_drive_settings *s,
    uint32_t clock_hz, uint64_t now) {
    if (!o) return false;
    memset(o,0,sizeof(*o));
    if (!s || !r2_drive_config_valid(&s->drive) || !s->brake || !clock_hz
            || s->pwm_frequency_hz<1000 || s->pwm_frequency_hz>50000) return false;
    /* Integer divider and <=65535 cycle period preserve an exact full-HIGH
     * compare value. No floating clock-divider or hidden frequency authority. */
    uint64_t denominator=(uint64_t)s->pwm_frequency_hz*65535;
    uint64_t divider=((uint64_t)clock_hz+denominator-1)/denominator;
    if (!divider || divider>255) return false;
    uint64_t period=(uint64_t)clock_hz/(s->pwm_frequency_hz*divider);
    if (period<2 || period>65535) return false;
    o->period=(uint16_t)period;
    o->divider16=(uint16_t)(divider*16);
    o->settings=*s;
    o->initialized=true;
    r2_motor_zero(o,now);
    return true;
}
bool r2_motor_reconfigure(r2_motor_output *o, const r2_drive_settings *s,
    uint32_t clock_hz, uint64_t now) {
    if (!o || !o->initialized || now<o->now_us) return false;
    int directions[2]={o->last_direction[0],o->last_direction[1]};
    uint64_t zero_since[2]={o->zero[0] ? o->zero_since_us[0]:now,
                           o->zero[1] ? o->zero_since_us[1]:now};
    if (!r2_motor_init(o,s,clock_hz,now)) return false;
    for (size_t i=0;i<2;++i) {
        o->last_direction[i]=directions[i];
        o->zero_since_us[i]=zero_since[i];
    }
    return true;
}
bool r2_motor_plan(r2_motor_output *o, const r2_drive *d, uint64_t now) {
    if (!o || !o->initialized || !d) return false;
    if (now<o->now_us) { r2_motor_zero(o,now); return false; }
    bool allowed=d->state==R2_ACTIVE && d->have_goal && d->acquisition_valid
        && d->time_initialized && now>=d->now_us && now<d->deadline_us
        && now-d->now_us<=d->config.maximum_sample_gap_us
        && d->config.revision==o->settings.drive.revision;
    if (d->state==R2_ACTIVE) {
        bool valid=d->config.revision==o->settings.drive.revision;
        for (size_t i=0;i<2;++i)
            valid=valid && isfinite(d->output[i])
                && fabs(d->output[i])<=d->config.output_limit && fabs(d->output[i])<=1;
        if (!valid) { r2_motor_zero(o,now); return false; }
    }
    if (!allowed) { r2_motor_zero(o,now); return true; }
    for (size_t i=0;i<2;++i) {
        double requested=d->output[i];
        double physical=o->settings.motor_invert[i] ? -requested:requested;
        int direction=(physical>0)-(physical<0);
        bool reversal=direction && o->last_direction[i] && direction!=o->last_direction[i];
        if (!direction || (reversal && (!o->zero[i]
                || now-o->zero_since_us[i]<o->settings.drive.reversal_hold_us))) {
            if (!o->zero[i]) o->zero_since_us[i]=now;
            o->zero[i]=true;
            o->level[i][0]=o->level[i][1]=0;
            o->applied[i]=0;
            continue;
        }
        o->last_direction[i]=direction;
        o->zero[i]=false;
        /* Brake decay: one input HIGH, the other complementary PWM. A zero
         * request is always LOW/LOW, never HIGH/HIGH. Quantize toward zero. */
        uint16_t duty=(uint16_t)(fabs(physical)*o->period);
        if (!duty) {
            o->zero_since_us[i]=now; o->zero[i]=true;
            o->level[i][0]=o->level[i][1]=0; o->applied[i]=0;
            continue;
        }
        o->level[i][direction>0 ? 0:1]=o->period;
        o->level[i][direction>0 ? 1:0]=(uint16_t)(o->period-duty);
        o->applied[i]=(requested>0 ? 1:-1)*(double)duty/o->period;
    }
    o->now_us=now;
    return true;
}
bool r2_motor_watchdog_ready(const r2_motor_output *o, const r2_drive *d, uint64_t now) {
    if (!o || !o->initialized || !d || o->now_us!=now) return false;
    if (d->state==R2_STOP_LATCHED || d->state==R2_DISARMED)
        return o->zero[0] && o->zero[1] && !o->level[0][0] && !o->level[0][1]
            && !o->level[1][0] && !o->level[1][1];
    return d->acquisition_valid && d->time_initialized && d->now_us==now
        && now<d->deadline_us;
}
bool r2_motor_settings_match(const r2_motor_output *o, const r2_drive_settings *s) {
    return o && s && o->initialized && o->settings.drive.revision==s->drive.revision
        && o->settings.pwm_frequency_hz==s->pwm_frequency_hz
        && o->settings.drive.reversal_hold_us==s->drive.reversal_hold_us
        && o->settings.brake==s->brake
        && o->settings.motor_invert[0]==s->motor_invert[0]
        && o->settings.motor_invert[1]==s->motor_invert[1];
}
void r2_motor_record_commit(const r2_motor_output *o, r2_control_protocol *e, uint64_t now) {
    if (!o || !o->initialized || !e) return;
    for (size_t i=0;i<2;++i) e->applied_output_ppm[i]=(int32_t)llround(o->applied[i]*1e6);
    e->applied_output_us=now;
    e->applied_sequence=e->drive.sequence;
}

bool r2_motor_maintenance_ready(const r2_motor_output *o,
    const r2_control_protocol *e, uint64_t now) {
    if (!o || !o->initialized || !e
            || (e->drive.state!=R2_DISARMED && e->drive.state!=R2_STOP_LATCHED)
            || e->drive.have_goal || now<o->now_us
            || e->applied_output_us<o->now_us || e->applied_output_us>now
            || now-e->applied_output_us>o->settings.drive.maximum_sample_gap_us)
        return false;
    for (size_t i=0;i<2;++i) {
        if (!o->zero[i] || o->level[i][0] || o->level[i][1] || o->applied[i]!=0
                || e->applied_output_ppm[i] || e->drive.output[i]!=0
                || e->drive.target[i]!=0 || now<o->zero_since_us[i]
                || now-o->zero_since_us[i]<o->settings.drive.reversal_hold_us)
            return false;
    }
    return true;
}
