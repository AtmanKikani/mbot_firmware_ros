#include "heading_filter.h"
#include <math.h>

#define HF_PI 3.14159265358979323846f

/* Per-robot constants (include/config/robots/<robot>.h); defaults measured on mbot-AM-team5. */
#ifdef MBOT_ROBOT_PROFILE
#include MBOT_ROBOT_PROFILE
#endif
#ifndef MBOT_HF_SCALE_CCW
#define MBOT_HF_SCALE_CCW 1.00409f
#endif
#ifndef MBOT_HF_SCALE_CW
#define MBOT_HF_SCALE_CW 1.00259f
#endif

static float wrap_pi(float a) {
    while (a > HF_PI)   a -= 2.0f * HF_PI;
    while (a <= -HF_PI) a += 2.0f * HF_PI;
    return a;
}

heading_filter_config_t heading_filter_default_config(void) {
    heading_filter_config_t c;
    /* Firmware-integrated gyro (/gyrodom), bias-corrected, 6 poster spins of 3 turns, 2026-12-13.
       The gyro under-reads, so scale > 1. Residual after scale 0.31 deg/turn. */
    c.scale_ccw = MBOT_HF_SCALE_CCW;
    c.scale_cw  = MBOT_HF_SCALE_CW;
    c.arw = 2.59e-4f;                       /* Allan deviation at 1 s, static 5 min */
    /* The bias moved -0.11 to -0.59 mrad/s between trials minutes apart: allow ~0.3 mrad/s per
       minute (much faster than the Allan bias instability suggests) so each stop re-learns it. */
    c.bias_rw = 3.0e-4f / 7.75f;            /* 0.3 mrad/s after 60 s: sigma = bias_rw*sqrt(60) */
    c.turn_var_per_rad = 4.7e-6f;           /* (0.31 deg/turn)^2 / (2 pi rad per turn) */
    c.bias_init = 0.0f;
    c.bias_init_sigma = 1.0e-3f;            /* measured biases were within +-0.6 mrad/s */
    c.still_time_s = 0.25f;
    c.still_rate_max = 0.02f;               /* ~10 sigma of the per-sample gyro noise */
    return c;
}

void heading_filter_init(heading_filter_t* f, const heading_filter_config_t* cfg) {
    f->cfg = *cfg;
    f->theta = 0.0f;
    f->bias = cfg->bias_init;
    f->p_tt = 0.0f;
    f->p_tb = 0.0f;
    f->p_bb = cfg->bias_init_sigma * cfg->bias_init_sigma;
    f->rate = 0.0f;
    f->still_s = 0.0f;
    f->zupt = 0;
}

void heading_filter_set_heading(heading_filter_t* f, float theta) {
    f->theta = wrap_pi(theta);
    f->p_tt = 0.0f;
    f->p_tb = 0.0f;
}

float heading_filter_step(heading_filter_t* f, float gyro_z, float dt, int wheels_still) {
    const heading_filter_config_t* c = &f->cfg;
    if (!(dt > 0.0f) || dt > 0.1f) {        /* bad or stale timing: skip, keep the state */
        f->zupt = 0;
        return f->theta;
    }
    f->still_s = wheels_still ? f->still_s + dt : 0.0f;
    float u = gyro_z - f->bias;             /* bias-corrected rate */
    float q_b = c->bias_rw * c->bias_rw * dt;

    if (f->still_s >= c->still_time_s && fabsf(u) < c->still_rate_max) {
        /* Stopped. Heading held; predict the bias covariance only. */
        f->p_bb += q_b;
        /* Zero-velocity update: the gyro measures the bias. z = gyro_z, H = [0 1],
           R = per-step gyro noise variance (ARW^2 / dt). */
        float r = c->arw * c->arw / dt;
        float s = f->p_bb + r;
        float k_t = f->p_tb / s;
        float k_b = f->p_bb / s;
        /* The heading gain k_t uses the heading-bias correlation built up while driving: a bias
           error found now implies a heading error accumulated then, so it is corrected too. */
        f->theta = wrap_pi(f->theta + k_t * u);
        f->bias += k_b * u;
        float p_tt = f->p_tt - k_t * f->p_tb;
        float p_tb = f->p_tb - k_t * f->p_bb;
        float p_bb = f->p_bb - k_b * f->p_bb;
        f->p_tt = p_tt; f->p_tb = p_tb; f->p_bb = p_bb;
        f->rate = 0.0f;
        f->zupt = 1;
        return f->theta;
    }

    /* Moving: integrate the scaled, bias-corrected gyro. x = [theta, b],
       theta' = theta + sc*(gyro - b)*dt  ->  F = [[1, -sc*dt], [0, 1]]. */
    float sc = (u >= 0.0f) ? c->scale_ccw : c->scale_cw;
    float w = sc * u;
    f->theta = wrap_pi(f->theta + w * dt);
    float a = -sc * dt;
    float p_tt = f->p_tt + 2.0f * a * f->p_tb + a * a * f->p_bb
               + sc * sc * c->arw * c->arw * dt + c->turn_var_per_rad * fabsf(w * dt);
    float p_tb = f->p_tb + a * f->p_bb;
    f->p_tt = p_tt; f->p_tb = p_tb; f->p_bb += q_b;
    f->rate = w;
    f->zupt = 0;
    return f->theta;
}
