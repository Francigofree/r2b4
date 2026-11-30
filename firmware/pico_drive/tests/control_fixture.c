/* Native integration fixture. Never linked into a Pico image. */
#include "drive_control_protocol.h"
#include <string.h>
static r2_control_protocol endpoint;
static r2_wire_parser parser;
bool r2_control_fixture_reset(const uint8_t *blob, size_t length) {
    const uint8_t board[8]={'1','2','3','4','5','6','7','8'}, hash[32]={1};
    r2_drive_settings settings;
    parser=(r2_wire_parser){0};
    return r2_settings_decode(blob,length,&settings)
        && r2_control_init(&endpoint,123,board,hash,&settings);
}
size_t r2_control_fixture_feed(const uint8_t *in, size_t length, uint64_t now, uint64_t evaluated, uint8_t *out) {
    r2_frame request, reply;
    for (size_t i=0; i<length; ++i) {
        if (r2_wire_feed(&parser,in[i],&request)
                && r2_control_handle(&endpoint,&request,now,evaluated,&reply))
            return r2_wire_encode(&reply,out);
    }
    return 0;
}
void r2_control_fixture_step(uint32_t left, uint32_t right, uint64_t now, bool healthy) {
    uint32_t raw[2]={left,right};
    uint64_t edge[2]={left==endpoint.drive.encoders[0].raw ? endpoint.drive.encoders[0].edge_us:now,
        right==endpoint.drive.encoders[1].raw ? endpoint.drive.encoders[1].edge_us:now};
    r2_control_step(&endpoint,raw,edge,now,healthy);
}
void r2_control_fixture_disconnect(void) { r2_control_disconnect(&endpoint); }
size_t r2_control_fixture_feedback(uint8_t *out) {
    r2_frame reply;
    r2_control_feedback(&endpoint,1,&reply);
    return r2_wire_encode(&reply,out);
}
double r2_control_fixture_output(unsigned wheel) { return endpoint.drive.output[wheel&1]; }
double r2_control_fixture_metadata(unsigned field) {
    return field==0 ? endpoint.settings.track_width_m : (double)endpoint.settings.pwm_frequency_hz;
}
void r2_control_fixture_epoch(uint64_t epoch) {
    endpoint.drive.arm_epoch=epoch; endpoint.probe.arm_epoch=epoch;
}
