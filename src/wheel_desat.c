#include "wheel_desat.h"
#include <math.h>

wheel_desat_config_t wheel_desat_default_config(void) {
    wheel_desat_config_t c;
    /* 2026-12-13, two 0.8 m/s straights (imu_cal/saturation_0.8ms_no_truth): forward plateaus
       L +15.63 rad/s (0.652 m/s), R -14.84 rad/s (0.619 m/s), battery 9.8 V at rest sagging to
       about 9.45 V under load. Wheel frame: forward is + on the left wheel, - on the right.
       Backward (L -, R +) has not been measured: same values assumed. */
    c.w_ref_pos[0] = 15.63f;  /* left, forward  (measured) */
    c.w_ref_neg[0] = 15.63f;  /* left, backward (assumed)  */
    c.w_ref_pos[1] = 14.84f;  /* right, backward (assumed) */
    c.w_ref_neg[1] = 14.84f;  /* right, forward (measured) */
    c.v_ref = 9.45f;
    c.v_stall = 1.0f;         /* guess: ~0.1 duty of friction offset at ~10 V */
    c.v_min_valid = 6.0f;     /* USB power only, or a bad reading */
    c.margin = 0.95f;
    return c;
}

float wheel_desat_limit(const wheel_desat_config_t* c, int idx, float target, float vbatt) {
    float w_ref = (target >= 0.0f) ? c->w_ref_pos[idx] : c->w_ref_neg[idx];
    float kv = 1.0f;
    if (vbatt >= c->v_min_valid) {
        kv = (vbatt - c->v_stall) / (c->v_ref - c->v_stall);
        if (kv < 0.5f) kv = 0.5f;     /* sanity bounds: the model is only checked near v_ref */
        if (kv > 1.3f) kv = 1.3f;
    }
    return w_ref * kv * c->margin;
}

float wheel_desat_scale(const wheel_desat_config_t* c, float w_left, float w_right, float vbatt) {
    float k = 1.0f;
    float lim_l = wheel_desat_limit(c, 0, w_left, vbatt);
    float lim_r = wheel_desat_limit(c, 1, w_right, vbatt);
    if (fabsf(w_left) > lim_l)  k = fminf(k, lim_l / fabsf(w_left));
    if (fabsf(w_right) > lim_r) k = fminf(k, lim_r / fabsf(w_right));
    return k;
}
