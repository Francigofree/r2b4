/* Explicit native MOTOR MODEL. Never part of a Pico image, never GPIO I/O.
 * Existing ctypes exports are preserved in this separate fixture so legacy
 * model fixtures need not link the physical-output policy. */
#define r2_control_fixture_reset r2_model_fixture_reset
#define r2_control_fixture_feed r2_model_fixture_feed
#define r2_control_fixture_step r2_model_fixture_step
#define r2_control_fixture_disconnect r2_model_fixture_disconnect
#define r2_control_fixture_link_feed r2_model_fixture_link_feed
#define r2_control_fixture_link_connect r2_model_fixture_link_connect
#include "control_fixture.c"
#undef r2_control_fixture_reset
#undef r2_control_fixture_feed
#undef r2_control_fixture_step
#undef r2_control_fixture_disconnect
#undef r2_control_fixture_link_feed
#undef r2_control_fixture_link_connect
#include "drive_motor.h"

static r2_motor_output output;
static bool motor_model;
static bool commit(uint64_t now) {
    if (!motor_model) return true;
    bool healthy=r2_motor_plan(&output,&endpoint.drive,now);
    if (!healthy) r2_control_fault(&endpoint,R2_TIMING_FAULT);
    /* A native model commit is intentionally explicit, not a physical ACK. */
    r2_motor_record_commit(&output,&endpoint,now);
    return healthy;
}
bool r2_control_fixture_reset(const uint8_t *blob, size_t length) {
    motor_model=false;
    output=(r2_motor_output){0};
    return r2_model_fixture_reset(blob,length);
}
bool r2_control_fixture_motor(bool enabled) {
    if (endpoint.drive.state!=R2_DISARMED && endpoint.drive.state!=R2_STOP_LATCHED) return false;
    motor_model=enabled;
    endpoint.motor_capable=enabled;
    return !enabled || r2_motor_init(&output,&endpoint.settings,150000000,endpoint.last_time_us);
}
bool r2_control_fixture_identity(const uint8_t board[8], const uint8_t hash[32]) {
    if (!board || !hash || endpoint.drive.state!=R2_DISARMED || endpoint.probe.session_id) return false;
    memcpy(endpoint.probe.board_id,board,8);
    memcpy(endpoint.probe.config_sha256,hash,32);
    return true;
}
size_t r2_control_fixture_feed(const uint8_t *in, size_t length,
    uint64_t now, uint64_t evaluated, uint8_t *out) {
    size_t written=r2_model_fixture_feed(in,length,now,evaluated,out);
    if (endpoint.drive.state!=R2_ACTIVE) (void)commit(evaluated);
    return written;
}
void r2_control_fixture_step(uint32_t left, uint32_t right, uint64_t now, bool healthy) {
    r2_model_fixture_step(left,right,now,healthy);
    if (motor_model && !r2_motor_settings_match(&output,&endpoint.settings)) {
        bool configured=endpoint.drive.state==R2_DISARMED
            && r2_motor_reconfigure(&output,&endpoint.settings,150000000,now);
        if (!configured) r2_control_fault(&endpoint,R2_INVALID_GOAL);
    }
    (void)commit(now);
}
void r2_control_fixture_disconnect(void) {
    r2_model_fixture_disconnect();
    (void)commit(endpoint.last_time_us);
}
bool r2_control_fixture_link_feed(const uint8_t *in, size_t length,
    uint64_t now, uint64_t evaluated) {
    bool accepted=r2_model_fixture_link_feed(in,length,now,evaluated);
    if (endpoint.drive.state!=R2_ACTIVE) (void)commit(evaluated);
    return accepted;
}
void r2_control_fixture_link_connect(bool connected) {
    r2_model_fixture_link_connect(connected);
    if (!connected) (void)commit(endpoint.last_time_us);
}
double r2_control_fixture_applied(unsigned wheel) { return output.applied[wheel&1]; }
