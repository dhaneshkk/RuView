/* CSI phase-jump fall detector (issue #263 debounce, unreachable-threshold fix).
 *
 * Metric: |second difference| of ONE subcarrier's phase, each first difference
 * wrapped to [-pi, pi]. Unit is rad/frame^2, NOT rad/s^2: nothing here divides
 * by time. A wrapped first difference is at most pi, so the metric can never
 * exceed 2*pi (~6.283). A threshold at or above that disables the alert.
 *
 * Pure and header-only, like thermal_next_state(), so the host test exercises
 * the exact code the device runs.
 *
 * This is a heuristic. No labelled fall recording has validated any threshold;
 * do not use it as a safety alarm. */
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#define FALL_TWO_PI       6.28318530717958647692f
/** Least upper bound of the metric; thresholds >= this can never fire. */
#define FALL_ACCEL_MAX    FALL_TWO_PI

typedef struct {
    float    prev_phase;
    float    prev_velocity;
    int64_t  last_alert_us;
    uint16_t subcarrier;     /* subcarrier the history belongs to */
    uint8_t  n_history;      /* 0: none, 1: phase, 2: phase + velocity */
    uint8_t  consec;         /* consecutive frames above threshold */
    bool     detected;       /* level reported in the vitals packet */
} fall_detect_t;

/** False when no possible input can exceed the threshold (or it is NaN). */
static inline bool fall_detect_threshold_reachable(float threshold)
{
    return threshold < FALL_ACCEL_MAX;
}

/**
 * Feed one frame.
 *
 * Changing subcarrier restarts the history: the phase offset between two
 * subcarriers is not motion.
 *
 * @param phase      Phase in radians; any 2*pi multiple gives the same result.
 * @param accel_out  Optional; receives the metric (0 while history fills).
 * @return true on the frame that raises a new alert.
 */
static inline bool fall_detect_step(fall_detect_t *st, uint16_t subcarrier,
                                    float phase, float threshold,
                                    uint8_t consec_min, int64_t cooldown_us,
                                    int64_t now_us, float *accel_out)
{
    if (accel_out) *accel_out = 0.0f;

    if (st->n_history == 0 || st->subcarrier != subcarrier) {
        st->subcarrier = subcarrier;
        st->prev_phase = phase;
        st->n_history = 1;
        st->consec = 0;
        st->detected = false;
        return false;
    }

    float velocity = remainderf(phase - st->prev_phase, FALL_TWO_PI);
    st->prev_phase = phase;
    if (st->n_history == 1) {
        st->prev_velocity = velocity;
        st->n_history = 2;
        return false;
    }

    float accel = fabsf(velocity - st->prev_velocity);
    st->prev_velocity = velocity;
    if (accel_out) *accel_out = accel;

    if (accel > threshold) {
        if (st->consec < UINT8_MAX) st->consec++;
    } else {
        st->consec = 0;
    }

    if (st->consec >= consec_min && (now_us - st->last_alert_us) >= cooldown_us) {
        st->detected = true;
        st->last_alert_us = now_us;
        st->consec = 0;
        return true;
    }
    if (st->consec == 0) st->detected = false;
    return false;
}
