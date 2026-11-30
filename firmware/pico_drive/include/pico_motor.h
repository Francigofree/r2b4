#ifndef R2B4_PICO_MOTOR_H
#define R2B4_PICO_MOTOR_H
#include "drive_motor.h"
/* Fixed approved GP4/5, GP6/7 pairs. No arbitrary-pin or direct duty command
 * interface is exported. Only a completed drive safety step can be written. */
bool r2_pico_motor_init(r2_motor_output *output, const r2_drive_settings *settings,
    uint64_t now_us);
bool r2_pico_motor_apply(r2_motor_output *output, r2_control_protocol *endpoint,
    uint64_t now_us);
void r2_pico_motor_low(void);
#endif
