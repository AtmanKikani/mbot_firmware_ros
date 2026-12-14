#include "wheel_desat.h"
#include <math.h>

/* Per-robot constants (include/config/robots/<robot>.h); defaults measured on mbot-AM-team5. */
#ifdef MBOT_ROBOT_PROFILE
#include MBOT_ROBOT_PROFILE
#endif
#ifndef MBOT_DESAT_W_REF_L_POS
#define MBOT_DESAT_W_REF_L_POS 15.63f   /* left, forward (measured 2026-12-13) */
#endif
#ifndef MBOT_DESAT_W_REF_L_NEG
#define MBOT_DESAT_W_REF_L_NEG 15.63f   /* left, backward (assumed = forward)  */
#endif
#ifndef MBOT_DESAT_W_REF_R_POS
#define MBOT_DESAT_W_REF_R_POS 14.84f   /* right, backward (assumed = forward) */
#endif
#ifndef MBOT_DESAT_W_REF_R_NEG
#define MBOT_DESAT_W_REF_R_NEG 14.84f   /* right, forward (measured 2026-12-13) */
#endif
#ifndef MBOT_DESAT_V_REF
#define MBOT_DESAT_V_REF 9.45f
#endif
#ifndef MBOT_DESAT_V_STALL
#define MBOT_DESAT_V_STALL 1.0f          /* guess until measured */
#endif
#ifndef MBOT_DESAT_MARGIN
#define MBOT_DESAT_MARGIN 0.95f
#endif

wheel_desat_config_t wheel_desat_default_config(void) {
    wheel_desat_config_t c;
    /* 2026-12-13, two 0.8 m/s straights (imu_cal/saturation_0.8ms_no_truth): forward plateaus
       L +15.63 rad/s (0.652 m/s), R -14.84 rad/s (0.619 m/s), battery 9.8 V at rest sagging to
       about 9.45 V under load. Wheel frame: forward is + on the left wheel, - on the right.
       Backward (L -, R +) has not been measured: same values assumed. */
    c.w_ref_pos[0] = MBOT_DESAT_W_REF_L_POS;
    c.w_ref_neg[0] = MBOT_DESAT_W_REF_L_NEG;
    c.w_ref_pos[1] = MBOT_DESAT_W_REF_R_POS;
    c.w_ref_neg[1] = MBOT_DESAT_W_REF_R_NEG;
    c.v_ref = MBOT_DESAT_V_REF;
    c.v_stall = MBOT_DESAT_V_STALL;
    c.v_min_valid = 6.0f;     /* USB power only, or a bad reading */
    c.margin = MBOT_DESAT_MARGIN;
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
