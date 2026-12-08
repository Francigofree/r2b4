#include "drive_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static r2_drive_config config(void) {
    r2_drive_config c = {.revision=7, .metres_per_count={.0001,.0001},
        .polarity={1,1}, .kp=.25, .ki=.6, .integral_limit=.75,
        .output_limit=.75, .maximum_speed_mps=.5, .minimum_speed_mps=.05,
        .maximum_observed_speed_mps=1.5, .maximum_lease_us=100000,
        .maximum_sample_gap_us=3000, .missing_edge_us=50000,
        .servo_period_us=1000, .reversal_hold_us=1000};
    for (size_t i=0; i<4; ++i) {
        c.curves[i].count=2;
        c.curves[i].points[0]=(r2_curve_point){.speed_mps=.05,.output=.0625};
        c.curves[i].points[1]=(r2_curve_point){.speed_mps=.5,.output=.625};
    }
    return c;
}
static void step(r2_drive *d, uint64_t now, uint32_t left, uint32_t right) {
    const uint32_t raw[2]={left,right};
    const uint64_t edges[2]={left==d->encoders[0].raw ? d->encoders[0].edge_us:now,
                            right==d->encoders[1].raw ? d->encoders[1].edge_us:now};
    r2_drive_step(d,raw,edges,now,true);
}
static r2_drive_goal goal(r2_drive *d, uint64_t now, uint64_t sequence, double speed) {
    r2_drive_goal g = {.boot_id=d->boot_id, .session_id=d->session_id,
        .arm_epoch=d->arm_epoch, .sequence=sequence, .config_revision=d->config.revision,
        .issued_us=now, .expires_us=now+20000, .speed_mps={speed,speed}};
    return g;
}
static r2_drive armed(void) {
    r2_drive d;
    r2_drive_config c=config();
    assert(r2_drive_init(&d,&c,123));
    step(&d,1000000,0,0);
    assert(r2_drive_arm(&d,123,456,1,7,1000000));
    assert(d.output[0]==0 && d.output[1]==0);
    return d;
}
static void encoders(void) {
    r2_encoder e={0};
    assert(r2_encoder_update(&e,UINT32_MAX-1,1000,0,.0001,1));
    assert(e.count==0 && !e.velocity_valid);
    assert(r2_encoder_update(&e,UINT32_MAX,2000,1900,.0001,1));
    assert(e.count==1 && !e.velocity_valid);
    assert(r2_encoder_update(&e,0,3000,2900,.0001,1));
    assert(e.count==2 && e.velocity_valid && fabs(e.speed_mps-.1)<1e-12);
    assert(e.velocity_window_start_us==1900 && e.velocity_window_end_us==2900);
    assert(fabs(e.speed_uncertainty_mps-.1)<1e-12);
    assert(r2_encoder_update(&e,1,4000,3900,.0001,1));
    assert(e.count==3);
    assert(r2_encoder_update(&e,0,5000,4900,.0001,1));
    assert(e.count==2 && !e.velocity_valid); /* reverse without delayed confirmation */
    assert(r2_encoder_update(&e,UINT32_MAX,6000,5900,.0001,1));
    assert(e.count==1 && e.velocity_valid && e.speed_mps<0);
    assert(r2_encoder_update(&e,UINT32_MAX,16000,5900,.0001,1));
    assert(fabs(e.speed_mps)<.01); /* old measurement is bounded, not renewed */
    r2_encoder unchanged=e;
    assert(!r2_encoder_update(&e,0,16000,15900,.0001,1));
    assert(memcmp(&e,&unchanged,sizeof(e))==0);
    assert(!r2_encoder_update(&e,0,17000,18000,.0001,1));
    assert(!r2_encoder_update(&e,UINT32_C(0x7fffffff),17000,16900,.0001,1));
    e=(r2_encoder){0};
    assert(r2_encoder_update(&e,1,1000,0,.0001,-1));
    assert(r2_encoder_update(&e,0,2000,1900,.0001,-1));
    assert(e.count==1);
    e.count=INT64_MAX;
    assert(!r2_encoder_update(&e,UINT32_MAX,3000,2900,.0001,-1));
}
static void leases_and_epoch(void) {
    r2_drive d=armed();
    r2_drive_goal g=goal(&d,1000000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1000000));
    step(&d,1001000,1,1);
    assert(d.output[0]>0 && d.output[1]>0);
    uint64_t deadline=d.deadline_us;
    assert(!r2_drive_goal_accept(&d,&g,1001000));
    assert(d.deadline_us==deadline); /* replayed command is not a new lease */
    g.sequence=2; g.boot_id=999;
    assert(!r2_drive_goal_accept(&d,&g,1001000));
    for(uint64_t now=1002000;now<=1020000;now+=1000) step(&d,now,1,1);
    assert(d.state==R2_STOP_LATCHED && d.fault==R2_LEASE_EXPIRED);
    assert(d.output[0]==0 && d.output[1]==0);
    uint64_t epoch=d.arm_epoch;
    r2_drive_stop(&d,R2_STOP_REQUESTED);
    assert(d.arm_epoch==epoch);
    assert(!r2_drive_arm(&d,123,456,1,7,1020000));
    assert(r2_drive_clear_stop(&d,123,epoch));
    assert(!r2_drive_arm(&d,123,456,1,7,1020000));
    assert(r2_drive_arm(&d,123,456,epoch,7,1020000));
    assert(!r2_drive_goal_accept(&d,&g,1020000)); /* old boot/epoch */
    g=goal(&d,1020000,1,.2); /* sequence restarts in the new arm epoch */
    assert(r2_drive_goal_accept(&d,&g,1020000));
    d=armed(); g=goal(&d,1000000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1000000));
    g=goal(&d,1020000,2,.2);
    assert(!r2_drive_goal_accept(&d,&g,1020000)); /* expired before next step */
    assert(d.fault==R2_LEASE_EXPIRED && d.output[0]==0);
}
static void clock_order_and_first_delta(void) {
    r2_drive d=armed();
    r2_drive_goal g=goal(&d,1002000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1002000));
    step(&d,1001000,1,1); /* capture must not precede the accepted command clock */
    assert(d.fault==R2_TIMING_FAULT && d.output[0]==0 && d.output[1]==0);
    d=armed();
    g=goal(&d,1002000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1002000));
    g=goal(&d,1001000,2,.2);
    assert(!r2_drive_goal_accept(&d,&g,1001000));
    assert(d.fault==R2_TIMING_FAULT && d.output[0]==0 && d.output[1]==0);
    d=armed();
    step(&d,1001000,1000,1); /* no qualified period yet; count jump still faults */
    assert(d.fault==R2_ENCODER_OVERSPEED);
    assert(d.encoders[0].count==0 && d.encoders[1].count==0);
}
static void faults_and_pairing(void) {
    r2_drive d=armed();
    r2_drive_goal g=goal(&d,1000000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1000000));
    const uint32_t raw[2]={1,1};
    const uint64_t edges[2]={1001000,1002000};
    r2_drive_step(&d,raw,edges,1001000,true);
    assert(d.fault==R2_ACQUISITION_FAULT);
    assert(d.acquisition_fault_detail==R2_ACQ_UPDATE_REJECTED_RIGHT);
    assert(d.encoders[0].count==0 && d.encoders[1].count==0); /* atomic pair */
    assert(d.output[0]==0 && d.output[1]==0);
    uint64_t epoch=d.arm_epoch;
    assert(r2_drive_clear_stop(&d,123,epoch));
    assert(!r2_drive_arm(&d,123,456,epoch,7,1001000)); /* no fresh healthy acquisition */
    d=armed(); step(&d,1004000,0,0);
    assert(d.fault==R2_TIMING_FAULT);
    assert(d.acquisition_valid && d.now_us==1004000);
    step(&d,1005000,1,1);
    assert(d.fault==R2_TIMING_FAULT && d.acquisition_valid);
    assert(d.encoders[0].count==1 && d.encoders[1].count==1);
    assert(d.output[0]==0 && d.output[1]==0);
    d=armed(); r2_drive_stop(&d,R2_LEASE_EXPIRED);
    step(&d,1004000,1,1);
    assert(d.fault==R2_LEASE_EXPIRED && d.acquisition_valid);
    assert(d.encoders[0].count==1 && d.encoders[1].count==1);
    r2_drive_stop(&d,R2_TIMING_FAULT);
    assert(d.fault==R2_TIMING_FAULT);
    epoch=d.arm_epoch;
    assert(r2_drive_clear_stop(&d,123,epoch));
    assert(r2_drive_arm(&d,123,456,epoch,7,1004000));
    step(&d,1005000,2,2);
    assert(d.state==R2_ARMED_ZERO && d.fault==R2_FAULT_NONE);
    assert(d.acquisition_valid && d.encoders[0].count==2 && d.encoders[1].count==2);
    assert(d.output[0]==0 && d.output[1]==0);
    d=armed(); g=goal(&d,1000000,1,NAN);
    assert(!r2_drive_goal_accept(&d,&g,1000000));
    assert(d.state==R2_STOP_LATCHED && d.output[0]==0);
    d=armed();
    for (uint64_t now=1001000;now<1060000 && d.state!=R2_STOP_LATCHED;now+=1000) {
        if(now%10000==0 || !d.have_goal) {
            g=goal(&d,now,d.sequence+1,.2);
            assert(r2_drive_goal_accept(&d,&g,now));
        }
        step(&d,now,(uint32_t)((now-1000000)/1000),0); /* only right wheel stalls */
    }
    assert(d.fault==R2_MISSING_EDGE && d.output[0]==0 && d.output[1]==0);
}
static void manual_motion_while_disabled(void) {
    /* Physical hand movement remains valid acquisition while DISARMED or
     * explicitly stopped. Reversals and signed wrap never grant PWM. */
    const uint32_t positions[]={0,1,2,1,0,UINT32_MAX,UINT32_MAX-1,UINT32_MAX,0};
    const int64_t counts[]={0,1,2,1,0,-1,-2,-1,0};
    for (unsigned stopped=0;stopped<2;++stopped) {
        r2_drive d;
        r2_drive_config c=config();
        assert(r2_drive_init(&d,&c,123));
        if (stopped) r2_drive_stop(&d,R2_STOP_REQUESTED);
        for (size_t i=0;i<sizeof(positions)/sizeof(positions[0]);++i) {
            uint64_t now=1000000+1000*i;
            uint32_t raw[2]={positions[i],0u-positions[i]};
            uint64_t edge[2]={i ? now-50:0,i ? now-50:0};
            r2_drive_step(&d,raw,edge,now,true);
            assert(d.acquisition_valid && d.time_initialized && d.now_us==now);
            assert(d.encoders[0].count==counts[i] && d.encoders[1].count==-counts[i]);
            assert(d.state==(stopped ? R2_STOP_LATCHED:R2_DISARMED));
            assert(d.fault==(stopped ? R2_STOP_REQUESTED:R2_FAULT_NONE));
            assert(!d.acquisition_fault_detail && !d.have_goal);
            assert(d.output[0]==0 && d.output[1]==0);
        }
    }
}
static void acquisition_diagnostics(void) {
    r2_drive d=armed();
    const uint32_t raw[2]={1,1};
    const uint64_t edge[2]={1001000,1001000};
    uint32_t detail=R2_ACQ_COUNTER_IRQ_LEFT|R2_ACQ_GRAY_IRQ_RIGHT;
    r2_drive_record_acquisition_fault(&d,detail);
    r2_drive_step(&d,raw,edge,1001000,false);
    assert(d.fault==R2_ACQUISITION_FAULT && !d.acquisition_valid);
    assert(d.acquisition_fault_detail==detail);
    assert(!d.encoders[0].count && !d.encoders[1].count);
    r2_drive_record_acquisition_fault(&d,R2_ACQ_FIFO_TIMEOUT_LEFT);
    r2_drive_step(&d,raw,edge,1002000,false);
    assert(d.acquisition_fault_detail==detail); /* Preserve first failed cycle. */
    r2_drive_step(&d,raw,edge,1002000,true);
    assert(d.acquisition_valid && d.encoders[0].count==1 && d.encoders[1].count==1);
    assert(d.fault==R2_ACQUISITION_FAULT && d.acquisition_fault_detail==detail);
    r2_drive_stop(&d,R2_STOP_REQUESTED);
    assert(d.fault==R2_ACQUISITION_FAULT && d.acquisition_fault_detail==detail);
    assert(d.output[0]==0 && d.output[1]==0);
    assert(!r2_drive_clear_stop(&d,124,d.arm_epoch));
    assert(!r2_drive_clear_stop(&d,123,d.arm_epoch+1));
    assert(d.acquisition_fault_detail==detail);
    assert(r2_drive_clear_stop(&d,123,d.arm_epoch));
    assert(d.fault==R2_FAULT_NONE && !d.acquisition_fault_detail);
    for (size_t side=0;side<2;++side) {
        d=armed();
        uint64_t invalid_edge[2]={1001000,1001000};
        invalid_edge[side]=1002000;
        r2_drive_step(&d,raw,invalid_edge,1001000,true);
        assert(d.acquisition_fault_detail==(side ? R2_ACQ_UPDATE_REJECTED_RIGHT
                                                 :R2_ACQ_UPDATE_REJECTED_LEFT));
        assert(d.fault==R2_ACQUISITION_FAULT && !d.acquisition_valid);
        assert(!d.encoders[0].count && !d.encoders[1].count);
    }
    d=armed();
    r2_drive_step(&d,raw,edge,1001000,false);
    assert(d.acquisition_fault_detail==R2_ACQ_UNSPECIFIED);
    r2_drive_config c=config();
    assert(r2_drive_init(&d,&c,124));
    assert(!d.acquisition_fault_detail);
}
static void closed_loop(void) {
    r2_drive d=armed();
    double position=0,speed=0,squared_error=0;
    size_t settled=0;
    r2_drive_goal g=goal(&d,1000000,1,.2);
    assert(r2_drive_goal_accept(&d,&g,1000000));
    for(uint64_t now=1001000;now<=4000000;now+=1000) {
        if(now%10000==0) {
            g=goal(&d,now,d.sequence+1,.2);
            assert(r2_drive_goal_accept(&d,&g,now));
        }
        /* Independent inertial motor model, with feed-forward mismatch. */
        speed+=(d.output[0]*.7-speed)*.001/.1;
        position+=speed*.001;
        uint32_t count=(uint32_t)(position/.0001);
        uint64_t edge=d.encoders[0].edge_us;
        if(count!=d.encoders[0].raw) {
            double remainder=position-count*.0001;
            edge=now-(uint64_t)(remainder/speed*1e6);
        }
        const uint32_t raw[2]={count,count};
        const uint64_t edges[2]={edge,edge};
        r2_drive_step(&d,raw,edges,now,true);
        assert(d.state==R2_ACTIVE);
        assert(d.output[0]>=0 && d.output[0]<=d.config.output_limit);
        if(now>3000000) { squared_error+=(speed-.2)*(speed-.2); ++settled; }
    }
    assert(sqrt(squared_error/(double)settled)<.01);
    g=goal(&d,4000000,d.sequence+1,-.2);
    assert(r2_drive_goal_accept(&d,&g,4000000));
    step(&d,4001000,d.encoders[0].raw,d.encoders[1].raw);
    assert(d.output[0]==0 && d.output[1]==0 && d.integral[0]==0);
    step(&d,4002000,d.encoders[0].raw,d.encoders[1].raw);
    assert(d.output[0]<0 && d.output[1]<0);
    r2_drive_stop(&d,R2_STOP_REQUESTED);
    assert(d.output[0]==0 && d.output[1]==0 && d.integral[0]==0);
}
static void bounded_subfloor(void) {
    r2_drive d=armed();
    r2_drive_goal g=goal(&d,1000000,1,.02);
    assert(!r2_drive_goal_accept(&d,&g,1000000));
    assert(d.state==R2_STOP_LATCHED && d.output[0]==0 && d.output[1]==0);
    d=armed();
    g=goal(&d,1000000,1,.02);
    g.transition_until_us=g.expires_us=1005000;
    assert(r2_drive_goal_accept(&d,&g,1000000));
    for (uint64_t now=1001000;now<=1005000;now+=1000) {
        step(&d,now,0,0);
        if (now<1005000) assert(d.output[0]>0 && d.output[1]>0);
        else assert(d.state==R2_STOP_LATCHED && d.output[0]==0 && d.output[1]==0);
    }
    d=armed(); g=goal(&d,1000000,1,.02);
    g.transition_until_us=g.expires_us-1;
    assert(!r2_drive_goal_accept(&d,&g,1000000));
    assert(d.output[0]==0 && d.output[1]==0);
}
int main(void) {
    encoders(); leases_and_epoch(); clock_order_and_first_delta();
    faults_and_pairing(); manual_motion_while_disabled(); acquisition_diagnostics();
    closed_loop(); bounded_subfloor();
    r2_drive d;
    r2_drive_config c=config(); c.curves[0].count=33;
    assert(!r2_drive_init(&d,&c,123));
    assert(d.state==R2_STOP_LATCHED && d.output[0]==0 && d.output[1]==0);
    puts("X4/count-wrap, pairing, leases/epochs, faults and closed-loop: PASS");
    return 0;
}
