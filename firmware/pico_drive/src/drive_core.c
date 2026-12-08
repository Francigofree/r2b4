#include "drive_core.h"
#include <limits.h>
#include <math.h>
#include <string.h>

static int sign(double value) { return (value > 0) - (value < 0); }
static double clamp(double x, double lower, double upper) {
    return fmax(lower, fmin(upper, x));
}

bool r2_encoder_update(r2_encoder *e, uint32_t raw, uint64_t now,
                       uint64_t edge, double step, int polarity) {
    if (!e || !isfinite(step) || step <= 0 || (polarity != 1 && polarity != -1)
            || edge > now || (e->initialized && now <= e->sample_us)) return false;
    if (!e->initialized) {
        *e = (r2_encoder){.initialized=true, .raw=raw, .sample_us=now};
        return true;
    }
    uint32_t wrapped = raw - e->raw;
    if (wrapped == UINT32_C(0x80000000)) return false; /* ambiguous half-range */
    int64_t delta = wrapped < UINT32_C(0x80000000)
        ? (int64_t)wrapped : (int64_t)wrapped - INT64_C(0x100000000);
    delta *= polarity;
    if ((delta > 0 && e->count > INT64_MAX - delta)
            || (delta < 0 && e->count < INT64_MIN - delta)) return false;
    if (delta) {
        if (!edge || edge <= e->edge_us) return false;
        int direction = (delta > 0) - (delta < 0);
        bool qualified = e->edge_us && direction == e->direction;
        double speed = qualified ? (double)delta * step * 1e6 / (double)(edge - e->edge_us) : 0;
        if (!isfinite(speed)) return false;
        e->velocity_valid = qualified;
        e->velocity_window_start_us=qualified ? e->edge_us:0;
        e->velocity_window_end_us=qualified ? edge:0;
        e->speed_uncertainty_mps=qualified ? step*1e6/(double)(edge-e->edge_us):0;
        e->speed_mps = speed;
        e->window_speed_mps=speed;
        e->direction = direction;
        e->edge_us = edge;
        e->count += delta;
    } else if (e->velocity_valid && now > e->edge_us) {
        /* No new count is not a new zero-speed observation. The distance
         * until the next transition bounds the old speed as the wheel slows. */
        double bound = step * 1e6 / (double)(now - e->edge_us);
        e->speed_mps = e->direction * fmin(fabs(e->speed_mps), bound);
        e->speed_uncertainty_mps=fmax(e->speed_uncertainty_mps,bound);
    }
    e->raw = raw;
    e->sample_us = now;
    return true;
}

bool r2_drive_config_valid(const r2_drive_config *c) {
    if (!c || !c->revision || !isfinite(c->kp) || c->kp < 0
            || !isfinite(c->ki) || c->ki < 0 || !isfinite(c->integral_limit)
            || c->integral_limit < 0 || !isfinite(c->output_limit)
            || c->output_limit <= 0 || c->output_limit > 1
            || !isfinite(c->maximum_speed_mps) || c->maximum_speed_mps <= 0
            || !isfinite(c->minimum_speed_mps) || c->minimum_speed_mps < 0
            || c->minimum_speed_mps > c->maximum_speed_mps
            || !isfinite(c->maximum_observed_speed_mps)
            || c->maximum_observed_speed_mps < c->maximum_speed_mps
            || !c->maximum_lease_us || !c->maximum_sample_gap_us
            || !c->missing_edge_us || !c->servo_period_us) return false;
    for (size_t i=0; i<2; ++i) {
        if (!isfinite(c->metres_per_count[i]) || c->metres_per_count[i] <= 0
                || (c->polarity[i] != 1 && c->polarity[i] != -1)) return false;
    }
    for (size_t i=0; i<4; ++i) {
        const r2_curve *curve = &c->curves[i];
        if (curve->count < 2 || curve->count > R2B4_DRIVE_CURVE_POINTS) return false;
        for (size_t j=0; j<curve->count; ++j) {
            r2_curve_point p = curve->points[j];
            if (!isfinite(p.speed_mps) || !isfinite(p.output) || p.speed_mps < 0
                    || p.output < 0 || p.output > c->output_limit
                    || (j && (p.speed_mps <= curve->points[j-1].speed_mps
                              || p.output < curve->points[j-1].output))) return false;
        }
        if (curve->points[curve->count-1].speed_mps < c->maximum_speed_mps) return false;
    }
    return true;
}

bool r2_drive_init(r2_drive *d, const r2_drive_config *c, uint64_t boot) {
    if (!d) return false;
    memset(d, 0, sizeof(*d));
    d->state = R2_STOP_LATCHED;
    d->fault = R2_INVALID_GOAL;
    if (!boot || !r2_drive_config_valid(c)) return false;
    d->config = *c;
    d->boot_id = boot;
    d->arm_epoch = 1;
    d->state = R2_DISARMED;
    d->fault = R2_FAULT_NONE;
    return true;
}

void r2_drive_stop(r2_drive *d, r2_drive_fault reason) {
    if (!d) return;
    if (d->state != R2_STOP_LATCHED && d->arm_epoch != UINT64_MAX) ++d->arm_epoch;
    d->state = R2_STOP_LATCHED;
    /* A recoverable command revocation cannot hide a later hardware fault. */
    if (d->fault == R2_FAULT_NONE || (d->fault == R2_STOP_REQUESTED && reason != R2_STOP_REQUESTED)
            || (d->fault == R2_LEASE_EXPIRED && reason != R2_STOP_REQUESTED && reason != R2_LEASE_EXPIRED))
        d->fault = reason;
    d->have_goal = false;
    d->deadline_us = 0;
    for (size_t i=0; i<2; ++i) {
        d->output[i] = d->target[i] = d->integral[i] = 0;
        d->motion_since_us[i] = d->hold_until_us[i] = 0;
        d->last_direction[i] = 0;
    }
}

void r2_drive_record_acquisition_fault(r2_drive *d, uint32_t detail) {
    if (d && !d->acquisition_fault_detail && detail)
        d->acquisition_fault_detail=detail;
}

bool r2_drive_clear_stop(r2_drive *d, uint64_t boot, uint64_t epoch) {
    if (!d || !d->boot_id || boot != d->boot_id || epoch != d->arm_epoch
            || epoch == UINT64_MAX || d->state != R2_STOP_LATCHED) return false;
    d->state = R2_DISARMED;
    d->fault = R2_FAULT_NONE;
    d->acquisition_fault_detail = 0;
    d->session_id = 0;
    return true;
}

bool r2_drive_arm(r2_drive *d, uint64_t boot, uint64_t session,
                  uint64_t epoch, uint32_t revision, uint64_t now) {
    if (!d || d->state != R2_DISARMED || boot != d->boot_id || !session
            || epoch != d->arm_epoch || epoch == UINT64_MAX
            || revision != d->config.revision || !d->time_initialized || !d->acquisition_valid
            || now < d->last_call_us || now - d->now_us > d->config.maximum_sample_gap_us
            || UINT64_MAX - now < d->config.maximum_lease_us) return false;
    d->last_call_us = now;
    d->servo_us = now;
    d->state = R2_ARMED_ZERO;
    d->session_id = session;
    d->sequence = 0; /* sequence belongs to the accepted session/arm epoch */
    d->deadline_us = now + d->config.maximum_lease_us;
    return true;
}

bool r2_drive_goal_accept(r2_drive *d, const r2_drive_goal *g, uint64_t now) {
    if (!d || !g || (d->state != R2_ARMED_ZERO && d->state != R2_ACTIVE)
            || g->boot_id != d->boot_id || g->session_id != d->session_id
            || g->arm_epoch != d->arm_epoch || g->config_revision != d->config.revision
            || g->sequence <= d->sequence) return false;
    if (now < d->last_call_us) {
        r2_drive_stop(d, R2_TIMING_FAULT);
        return false;
    }
    if (now >= d->deadline_us) {
        r2_drive_stop(d, R2_LEASE_EXPIRED);
        return false;
    }
    if (now - d->now_us > d->config.maximum_sample_gap_us) {
        r2_drive_stop(d, R2_TIMING_FAULT);
        return false;
    }
    if (g->issued_us > now || g->expires_us <= now
            || g->expires_us <= g->issued_us
            || g->expires_us - g->issued_us > d->config.maximum_lease_us) return false;
    if (g->transition_until_us && (now>=g->transition_until_us
            || g->expires_us>g->transition_until_us)) {
        r2_drive_stop(d,R2_INVALID_GOAL);
        return false;
    }
    for (size_t i=0; i<2; ++i) {
        double speed = g->speed_mps[i];
        bool subfloor=speed && fabs(speed)<d->config.minimum_speed_mps;
        if (!isfinite(speed) || fabs(speed) > d->config.maximum_speed_mps
                || (subfloor && (!g->transition_until_us || now>=g->transition_until_us
                    || g->expires_us>g->transition_until_us))) {
            r2_drive_stop(d, R2_INVALID_GOAL);
            return false;
        }
    }
    d->target[0] = g->speed_mps[0];
    d->target[1] = g->speed_mps[1];
    d->sequence = g->sequence;
    d->last_call_us = now;
    d->deadline_us = g->expires_us;
    d->have_goal = true;
    d->state = R2_ACTIVE;
    return true;
}

static double feedforward(const r2_curve *c, double speed) {
    if (speed <= c->points[0].speed_mps)
        return c->points[0].speed_mps == 0 ? c->points[0].output
            : c->points[0].output * speed / c->points[0].speed_mps;
    for (size_t j=1; j<c->count; ++j) {
        r2_curve_point a=c->points[j-1], b=c->points[j];
        if (speed <= b.speed_mps)
            return a.output + (b.output-a.output)*(speed-a.speed_mps)/(b.speed_mps-a.speed_mps);
    }
    return c->points[c->count-1].output;
}

void r2_drive_step(r2_drive *d, const uint32_t raw[2], const uint64_t edge[2],
                   uint64_t now, bool healthy) {
    if (!d || !d->boot_id) return;
    d->acquisition_valid = false;
    if (!healthy || !raw || !edge) {
        r2_drive_record_acquisition_fault(d,R2_ACQ_UNSPECIFIED);
        r2_drive_stop(d, R2_ACQUISITION_FAULT); return;
    }
    if (d->time_initialized && (now <= d->now_us || now < d->last_call_us)) {
        r2_drive_stop(d, R2_TIMING_FAULT); return;
    }
    if (d->time_initialized && now - d->now_us > d->config.maximum_sample_gap_us
            && (d->state==R2_ACTIVE || d->state==R2_ARMED_ZERO)) {
        /* Revoke motor authority on a missed control deadline, but acquire
         * the real paired counts at their real time. Returning here would
         * make every subsequent sample exceed the same old timestamp forever. */
        r2_drive_stop(d, R2_TIMING_FAULT);
    }
    d->now_us = now;
    d->last_call_us = now;
    if (!d->time_initialized) d->servo_us = now;
    d->time_initialized = true;
    r2_encoder paired[2] = {d->encoders[0], d->encoders[1]};
    for (size_t i=0; i<2; ++i) {
        if (!r2_encoder_update(&paired[i], raw[i], now, edge[i],
                d->config.metres_per_count[i], d->config.polarity[i])) {
            r2_drive_record_acquisition_fault(d,
                i ? R2_ACQ_UPDATE_REJECTED_RIGHT : R2_ACQ_UPDATE_REJECTED_LEFT);
            r2_drive_stop(d, R2_ACQUISITION_FAULT); return;
        }
        if (fabs(paired[i].speed_mps) > d->config.maximum_observed_speed_mps) {
            r2_drive_stop(d, R2_ENCODER_OVERSPEED); return;
        }
        if (d->encoders[i].initialized) {
            /* Also bound the first delta and reversals, where a qualified
             * edge-period speed is not yet available. Allow one count of
             * phase quantization across the sample interval. */
            double distance = fabs((double)(paired[i].count - d->encoders[i].count))
                * d->config.metres_per_count[i];
            double bound = d->config.maximum_observed_speed_mps
                * (double)(now - d->encoders[i].sample_us) / 1e6
                + d->config.metres_per_count[i];
            if (distance > bound) {
                r2_drive_stop(d, R2_ENCODER_OVERSPEED); return;
            }
        }
    }
    d->encoders[0] = paired[0];
    d->encoders[1] = paired[1];
    d->acquisition_valid = true;
    if (d->state == R2_STOP_LATCHED || d->state == R2_DISARMED) return;
    if (now >= d->deadline_us) { r2_drive_stop(d, R2_LEASE_EXPIRED); return; }
    if (!d->have_goal) return;
    for (size_t i=0; i<2; ++i) {
        int direction = sign(d->target[i]);
        if (!direction) {
            d->output[i] = d->integral[i] = 0;
            d->motion_since_us[i] = 0;
        } else {
            if (!d->motion_since_us[i]) d->motion_since_us[i] = now;
            uint64_t live_since = d->encoders[i].edge_us > d->motion_since_us[i]
                ? d->encoders[i].edge_us : d->motion_since_us[i];
            if (now - live_since >= d->config.missing_edge_us) {
                r2_drive_stop(d, R2_MISSING_EDGE); return;
            }
        }
        if (direction != d->last_direction[i]) {
            if (d->last_direction[i] && direction) {
                if (UINT64_MAX - now < d->config.reversal_hold_us) {
                    r2_drive_stop(d, R2_TIMING_FAULT); return;
                }
                d->hold_until_us[i] = now + d->config.reversal_hold_us;
            }
            d->integral[i] = d->output[i] = 0;
            d->last_direction[i] = direction;
        }
        if (now < d->hold_until_us[i]) d->output[i] = 0;
    }
    if (now - d->servo_us < d->config.servo_period_us) return;
    double dt = (double)(now - d->servo_us) / 1e6;
    d->servo_us = now;
    for (size_t i=0; i<2; ++i) {
        int direction = sign(d->target[i]);
        if (!direction || now < d->hold_until_us[i]) continue;
        double ff = direction * feedforward(&d->config.curves[2*i+(direction<0)], fabs(d->target[i]));
        double error = d->encoders[i].velocity_valid ? d->target[i] - d->encoders[i].speed_mps : 0;
        double candidate = clamp(d->integral[i] + error*dt,
            -d->config.integral_limit, d->config.integral_limit);
        double unsaturated = ff + d->config.kp*error + d->config.ki*candidate;
        double lower = direction > 0 ? 0 : -d->config.output_limit;
        double upper = direction > 0 ? d->config.output_limit : 0;
        double output = clamp(unsaturated, lower, upper);
        /* Conditional integration: saturation must not wind up the servo. */
        if (output == unsaturated || (unsaturated > upper && error < 0)
                || (unsaturated < lower && error > 0)) d->integral[i] = candidate;
        d->output[i] = clamp(ff + d->config.kp*error + d->config.ki*d->integral[i], lower, upper);
    }
}
