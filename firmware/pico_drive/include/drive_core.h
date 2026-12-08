#ifndef R2B4_DRIVE_CORE_H
#define R2B4_DRIVE_CORE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define R2B4_DRIVE_CURVE_POINTS 32
#define R2B4_ENCODER_COUNTS_PER_PERIOD 4

typedef struct {
    bool initialized, velocity_valid;
    uint32_t raw;
    int64_t count;
    uint64_t sample_us, edge_us;
    int direction;
    double speed_mps;
    uint64_t velocity_window_start_us, velocity_window_end_us;
    double speed_uncertainty_mps;
    double window_speed_mps;
} r2_encoder;

/* raw is the un-interpolated X4 PIO count. The first sample is a zero
 * displacement baseline, never the PIO's arbitrary initial phase. */
bool r2_encoder_update(r2_encoder *encoder, uint32_t raw, uint64_t now_us,
                       uint64_t edge_us, double metres_per_count, int polarity);

typedef struct { double speed_mps, output; } r2_curve_point;
typedef struct {
    size_t count;
    /* Optional speed=0 first knot preserves a maintenance floor for positive
     * targets. Exact zero target bypasses this curve and always disables PWM. */
    r2_curve_point points[R2B4_DRIVE_CURVE_POINTS];
} r2_curve;
typedef struct {
    uint32_t revision;
    double metres_per_count[2], kp, ki, integral_limit, output_limit;
    double maximum_speed_mps, minimum_speed_mps, maximum_observed_speed_mps;
    int polarity[2];
    uint32_t maximum_lease_us, maximum_sample_gap_us, missing_edge_us;
    uint32_t servo_period_us, reversal_hold_us;
    r2_curve curves[4]; /* left forward/reverse, right forward/reverse */
} r2_drive_config;

typedef enum { R2_DISARMED, R2_ARMED_ZERO, R2_ACTIVE, R2_STOP_LATCHED } r2_drive_state;
typedef enum {
    R2_FAULT_NONE, R2_STOP_REQUESTED, R2_LEASE_EXPIRED,
    R2_ACQUISITION_FAULT, R2_TIMING_FAULT, R2_MISSING_EDGE, R2_INVALID_GOAL,
    R2_ENCODER_OVERSPEED
} r2_drive_fault;
/* First failed paired acquisition only; diagnostic evidence never permission.
 * Bits 0/1: PIO0 counter IRQ left/right; 2/3: PIO1 Gray IRQ left/right;
 * 4/5: FIFO-pair timeout left/right; 6/7: encoder update rejected left/right;
 * 8: acquisition failed without a more specific producer-side reason.
 * Multiple simultaneous causes may share that first cycle's bitmask. */
enum {
    R2_ACQ_COUNTER_IRQ_LEFT=1u<<0, R2_ACQ_COUNTER_IRQ_RIGHT=1u<<1,
    R2_ACQ_GRAY_IRQ_LEFT=1u<<2, R2_ACQ_GRAY_IRQ_RIGHT=1u<<3,
    R2_ACQ_FIFO_TIMEOUT_LEFT=1u<<4, R2_ACQ_FIFO_TIMEOUT_RIGHT=1u<<5,
    R2_ACQ_UPDATE_REJECTED_LEFT=1u<<6, R2_ACQ_UPDATE_REJECTED_RIGHT=1u<<7,
    R2_ACQ_UNSPECIFIED=1u<<8
};
typedef struct {
    uint64_t boot_id, session_id, arm_epoch, sequence, issued_us, expires_us;
    uint32_t config_revision;
    double speed_mps[2];
    uint64_t transition_until_us; /* zero: steady target, no sub-floor permit */
} r2_drive_goal;
typedef struct {
    r2_drive_config config;
    uint64_t boot_id, session_id, arm_epoch, sequence, deadline_us;
    uint64_t now_us, last_call_us, servo_us, motion_since_us[2], hold_until_us[2];
    bool time_initialized, have_goal, acquisition_valid;
    r2_drive_state state;
    r2_drive_fault fault;
    uint32_t acquisition_fault_detail;
    r2_encoder encoders[2];
    double target[2], integral[2], output[2];
    int last_direction[2];
} r2_drive;

bool r2_drive_config_valid(const r2_drive_config *config);
bool r2_drive_init(r2_drive *drive, const r2_drive_config *config, uint64_t boot_id);
bool r2_drive_arm(r2_drive *drive, uint64_t boot_id, uint64_t session_id,
                  uint64_t arm_epoch, uint32_t config_revision, uint64_t now_us);
bool r2_drive_goal_accept(r2_drive *drive, const r2_drive_goal *goal, uint64_t now_us);
void r2_drive_stop(r2_drive *drive, r2_drive_fault reason);
/* Record before the safety step; later failures cannot replace first cause.
 * Init or accepted explicit CLEAR retires this evidence. */
void r2_drive_record_acquisition_fault(r2_drive *drive, uint32_t detail);
bool r2_drive_clear_stop(r2_drive *drive, uint64_t boot_id, uint64_t epoch);
/* One paired acquisition and safety cycle. No allocation, I/O or wall clock.
 * This core has no physical writer. The Pico adapter separately commits a
 * paired PWM plan after this safety step; the probe image always holds LOW. */
void r2_drive_step(r2_drive *drive, const uint32_t raw[2],
                   const uint64_t edge_us[2], uint64_t now_us, bool acquisition_ok);
#endif
