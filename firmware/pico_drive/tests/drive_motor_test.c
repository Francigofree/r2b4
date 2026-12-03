#include "drive_motor.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static r2_drive_settings settings(void) {
    r2_drive_settings s={.brake=true,.pwm_frequency_hz=8000};
    s.drive=(r2_drive_config){.revision=7,.metres_per_count={.0001,.0001},
        .polarity={1,1},.kp=.25,.ki=.6,.integral_limit=.75,.output_limit=.75,
        .maximum_speed_mps=.5,.minimum_speed_mps=.05,.maximum_observed_speed_mps=1.5,
        .maximum_lease_us=100000,.maximum_sample_gap_us=3000,.missing_edge_us=50000,
        .servo_period_us=1000,.reversal_hold_us=2000};
    for (size_t i=0;i<4;++i) {
        s.drive.curves[i].count=2;
        s.drive.curves[i].points[0]=(r2_curve_point){.05,.0625};
        s.drive.curves[i].points[1]=(r2_curve_point){.5,.625};
    }
    return s;
}
static r2_drive active(const r2_drive_settings *s, uint64_t now) {
    r2_drive d;
    assert(r2_drive_init(&d,&s->drive,123));
    const uint32_t raw[2]={0}; const uint64_t edge[2]={0};
    r2_drive_step(&d,raw,edge,now,true);
    assert(r2_drive_arm(&d,123,456,1,7,now));
    r2_drive_goal g={.boot_id=123,.session_id=456,.arm_epoch=1,.sequence=1,
        .config_revision=7,.issued_us=now,.expires_us=now+20000,.speed_mps={.2,.2}};
    assert(r2_drive_goal_accept(&d,&g,now));
    return d;
}
static void output(r2_drive *d, uint64_t now, double left, double right) {
    /* Exercise the physical output policy independently of FF/PI tuning. */
    d->now_us=now;
    d->output[0]=left; d->output[1]=right;
}
static void zero(const r2_motor_output *o) {
    for (size_t i=0;i<2;++i) {
        assert(o->zero[i] && o->applied[i]==0);
        assert(o->level[i][0]==0 && o->level[i][1]==0);
    }
}
static void maintenance(void) {
    r2_drive_settings s=settings();
    r2_motor_output o;
    r2_control_protocol e={0};
    assert(r2_motor_init(&o,&s,150000000,1000));
    assert(r2_drive_init(&e.drive,&s.drive,123));
    /* A plan is not physical evidence until the adapter commits it. */
    assert(!r2_motor_maintenance_ready(&o,&e,4000));
    assert(r2_motor_plan(&o,&e.drive,4000));
    r2_motor_record_commit(&o,&e,4000);
    assert(r2_motor_maintenance_ready(&o,&e,4000));
    assert(!r2_motor_maintenance_ready(&o,&e,7001));
    assert(!r2_motor_maintenance_ready(&o,&e,3999));
    /* Even an armed ZERO must be explicitly stopped first. */
    e.drive.state=R2_ARMED_ZERO;
    assert(!r2_motor_maintenance_ready(&o,&e,4000));
    e.drive.state=R2_ACTIVE;
    assert(!r2_motor_maintenance_ready(&o,&e,4000));
    e.drive.state=R2_STOP_LATCHED;
    e.drive.fault=R2_ACQUISITION_FAULT;
    assert(r2_motor_maintenance_ready(&o,&e,4000));
    e.drive.have_goal=true;
    assert(!r2_motor_maintenance_ready(&o,&e,4000));
    e.drive.have_goal=false;
    for (size_t i=0;i<2;++i) {
        o.level[i][0]=1;
        assert(!r2_motor_maintenance_ready(&o,&e,4000));
        o.level[i][0]=0;
        e.applied_output_ppm[i]=1;
        assert(!r2_motor_maintenance_ready(&o,&e,4000));
        e.applied_output_ppm[i]=0;
        e.drive.target[i]=.1;
        assert(!r2_motor_maintenance_ready(&o,&e,4000));
        e.drive.target[i]=0;
        o.zero_since_us[i]=3000;
        assert(!r2_motor_maintenance_ready(&o,&e,4000));
        o.zero_since_us[i]=1000;
    }
    o.now_us=4001;
    assert(!r2_motor_maintenance_ready(&o,&e,4001));
}
int main(void) {
    maintenance();
    r2_drive_settings s=settings();
    r2_motor_output o;
    assert(!r2_motor_init(&o,&s,0,1000));
    assert(r2_motor_init(&o,&s,150000000,1000));
    assert(o.period==18750 && o.divider16==16);
    zero(&o);
    r2_drive d=active(&s,1000);
    output(&d,2000,.5,-.25);
    assert(r2_motor_plan(&o,&d,2000));
    assert(o.level[0][0]==18750 && o.level[0][1]==9375);
    assert(o.level[1][0]==14063 && o.level[1][1]==18750);
    assert(o.applied[0]==.5 && o.applied[1]>=-.25);
    assert(r2_motor_watchdog_ready(&o,&d,2000));
    assert(!r2_motor_watchdog_ready(&o,&d,2001));
    /* A reversal goes LOW first and remains LOW for the full actual zero
     * interval. Repeated target updates do not restart or bypass the hold. */
    output(&d,3000,-.5,.25);
    assert(r2_motor_plan(&o,&d,3000)); zero(&o);
    output(&d,4000,-.25,.5);
    assert(r2_motor_plan(&o,&d,4000)); zero(&o);
    output(&d,5000,-.25,.5);
    assert(r2_motor_plan(&o,&d,5000));
    assert(o.applied[0]<0 && o.applied[1]>0);
    /* A short intermediate zero is part of the same physical reversal. */
    output(&d,6000,0,0);
    assert(r2_motor_plan(&o,&d,6000)); zero(&o);
    output(&d,6500,.5,-.5);
    assert(r2_motor_plan(&o,&d,6500)); zero(&o);
    output(&d,8000,.5,-.5);
    assert(r2_motor_plan(&o,&d,8000));
    assert(o.applied[0]>0 && o.applied[1]<0);
    /* One malformed wheel, stale sample, lease expiry and STOP each force
     * paired zero. None can be masked by the other healthy wheel. */
    output(&d,9000,NAN,.5);
    assert(!r2_motor_plan(&o,&d,9000)); zero(&o);
    output(&d,10000,.5,.5);
    assert(r2_motor_plan(&o,&d,14000)); zero(&o);
    output(&d,d.deadline_us,.5,.5);
    assert(r2_motor_plan(&o,&d,d.deadline_us)); zero(&o);
    r2_drive_stop(&d,R2_STOP_REQUESTED);
    assert(r2_motor_plan(&o,&d,22000)); zero(&o);
    assert(r2_motor_watchdog_ready(&o,&d,22000));
    assert(!r2_motor_plan(&o,&d,21000));
    /* Motor polarity is resolved once at this physical boundary. */
    s.motor_invert[0]=true;
    assert(r2_motor_init(&o,&s,150000000,1000));
    d=active(&s,1000); output(&d,2000,.5,.5);
    assert(r2_motor_plan(&o,&d,2000));
    assert(o.level[0][0]==9375 && o.level[0][1]==18750 && o.applied[0]==.5);
    /* CONFIG cannot erase actual physical direction history. */
    s.drive.revision=8; s.motor_invert[0]=false;
    assert(r2_motor_reconfigure(&o,&s,150000000,2500));
    d.config.revision=8; output(&d,3000,.5,.5);
    assert(r2_motor_plan(&o,&d,3000));
    assert(o.zero[0] && !o.zero[1]);
    output(&d,4500,.5,.5);
    assert(r2_motor_plan(&o,&d,4500));
    assert(!o.zero[0] && o.applied[0]==.5);
    for (uint32_t hz=1000;hz<=50000;hz+=1000) {
        s.pwm_frequency_hz=hz;
        assert(r2_motor_init(&o,&s,150000000,1000));
        assert(o.period>=2 && o.divider16>=16);
    }
    puts("paired PWM policy/reversal/zero/watchdog: PASS");
    return 0;
}
