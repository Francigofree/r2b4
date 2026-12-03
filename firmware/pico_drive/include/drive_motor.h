#ifndef R2B4_DRIVE_MOTOR_H
#define R2B4_DRIVE_MOTOR_H
#include "drive_control_protocol.h"

/* Portable physical-output policy; contains no GPIO, clock, sleep or I/O.
 * The platform adapter commits each paired frame after the safety step. */
typedef struct {
    uint16_t period, divider16;
    uint16_t level[2][2];
    double applied[2]; /* wheel coordinates, before motor inversion */
    int last_direction[2];
    uint64_t zero_since_us[2], now_us;
    bool initialized, zero[2];
    r2_drive_settings settings;
} r2_motor_output;
bool r2_motor_init(r2_motor_output *output, const r2_drive_settings *settings,
    uint32_t system_clock_hz, uint64_t now_us);
/* Explicit reconfiguration behind paired physical LOW. Physical direction
 * history survives CONFIG, including polarity changes and a shorter STOP. */
bool r2_motor_reconfigure(r2_motor_output *output, const r2_drive_settings *settings,
    uint32_t system_clock_hz, uint64_t now_us);
/* A denied/expired/invalid pair forces BOTH wheels LOW immediately. Reversal
 * delay is measured from actual zero, survives intermediate zero commands and
 * is independent of the servo core's target-direction state. */
bool r2_motor_plan(r2_motor_output *output, const r2_drive *drive, uint64_t now_us);
void r2_motor_zero(r2_motor_output *output, uint64_t now_us);
bool r2_motor_settings_match(const r2_motor_output *output, const r2_drive_settings *settings);
/* Called only AFTER the platform has committed this paired plan. Native
 * fixtures explicitly model that commit; no physical ACK is inferred. */
void r2_motor_record_commit(const r2_motor_output *output, r2_control_protocol *endpoint,
    uint64_t committed_us);
/* WDT may be fed only after a completed, current safety/output cycle. A
 * latched domain fault is permitted only with a proven paired LOW frame. */
bool r2_motor_watchdog_ready(const r2_motor_output *output,
    const r2_drive *drive, uint64_t now_us);
/* Maintenance reset may never revoke an armed lease. Requires an inactive
 * drive and a recent, committed paired LOW held through the reversal delay. */
bool r2_motor_maintenance_ready(const r2_motor_output *output,
    const r2_control_protocol *endpoint, uint64_t now_us);
#endif
