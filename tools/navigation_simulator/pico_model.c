/* Native-only virtual endpoint. No Pico SDK, GPIO, USB or physical writer. */
#include "drive_control_link.h"
#include "drive_motor.h"
#include <stdlib.h>
#include <string.h>

typedef struct {
    r2_control_protocol endpoint;
    r2_control_link link;
    r2_motor_output output;
} r2_sim;

static void commit(r2_sim *s, uint64_t now) {
    if (!r2_motor_plan(&s->output,&s->endpoint.drive,now)) {
        r2_control_fault(&s->endpoint,R2_TIMING_FAULT);
        r2_motor_zero(&s->output,now);
    }
    r2_motor_record_commit(&s->output,&s->endpoint,now);
}

r2_sim *r2_sim_create(const uint8_t *blob, size_t length,
    const uint8_t board[8], const uint8_t hash[32]) {
    r2_drive_settings settings;
    if (!blob || !board || !hash || !r2_settings_decode(blob,length,&settings)) return NULL;
    r2_sim *s=calloc(1,sizeof(*s));
    if (!s) return NULL;
    if (!r2_control_init(&s->endpoint,123,board,hash,&settings)
            || !r2_motor_init(&s->output,&settings,150000000,0)) {
        free(s); return NULL;
    }
    s->endpoint.motor_capable=true; /* Native model capability, no hardware. */
    r2_control_link_init(&s->link,&s->endpoint);
    r2_control_link_connect(&s->link,true);
    return s;
}

void r2_sim_destroy(r2_sim *s) {
    if (!s) return;
    r2_control_link_connect(&s->link,false);
    r2_motor_zero(&s->output,s->endpoint.last_time_us);
    free(s);
}

void r2_sim_step(r2_sim *s, uint32_t left, uint32_t right,
    uint64_t left_edge, uint64_t right_edge, uint64_t now, bool healthy) {
    uint32_t raw[2]={left,right};
    uint64_t edge[2]={left_edge,right_edge};
    r2_control_step(&s->endpoint,raw,edge,now,healthy);
    if (!r2_motor_settings_match(&s->output,&s->endpoint.settings)) {
        if (s->endpoint.drive.state!=R2_DISARMED
                || !r2_motor_reconfigure(&s->output,&s->endpoint.settings,150000000,now))
            r2_control_fault(&s->endpoint,R2_INVALID_GOAL);
    }
    commit(s,now);
}

bool r2_sim_write(r2_sim *s, const uint8_t *data, size_t length, uint64_t now) {
    bool accepted=r2_control_link_receive(&s->link,data,length,now,now);
    if (s->endpoint.drive.state!=R2_ACTIVE) commit(s,now);
    return accepted;
}

size_t r2_sim_read(r2_sim *s, uint8_t *out, size_t capacity) {
    const uint8_t *data;
    size_t count=r2_control_link_tx(&s->link,&data);
    if (count>capacity) count=capacity;
    memcpy(out,data,count);
    (void)r2_control_link_consume(&s->link,count);
    return count;
}

void r2_sim_publish(r2_sim *s, uint64_t sequence, uint64_t now) {
    r2_control_link_publish(&s->link,sequence,now);
}

double r2_sim_applied(const r2_sim *s, unsigned wheel) {
    return s->output.applied[wheel&1];
}
