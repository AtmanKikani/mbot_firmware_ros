#ifndef HEADING_FILTER_H
#define HEADING_FILTER_H
/*
 * Heading filter: gyro heading with a Kalman-estimated gyro bias (2 states: heading, bias).
 *
 *  - Between stops: heading integrates the bias-corrected gyro with a per-direction scale.
 *  - At a stop (both wheels still for still_time_s and the corrected gyro below still_rate_max):
 *      * zero-velocity update: the gyro reading itself measures the bias (Kalman update);
 *      * the heading is held (no integration of noise or bias while stopped).
 *  - The wheel yaw rate is NOT used: on 2026-12-13 it was noisier than the gyro on spins
 *    (0.55 vs 0.31 deg/turn) and on straights (0.58 vs 0.014 deg/m), and its systematic errors
 *    (about 2 mrad/s while curving) exceed the gyro bias (0.1-0.6 mrad/s), so it would corrupt
 *    the bias estimate. See ~/development_docs_and_insights/03_odometry_imu_fusion.md.
 *
 * Pure C, no Pico dependencies: built into the firmware and, as a shared library, into the host
 * replay (tests/host/heading_filter_replay.py) that checks it against the recorded sessions.
 */
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float scale_ccw;        /* multiplies the bias-corrected gyro rate when turning CCW (> 0)   */
    float scale_cw;         /* same, when turning CW (< 0)                                     */
    float arw;              /* gyro white noise, rad/sqrt(s)                                   */
    float bias_rw;          /* bias random walk, rad/s/sqrt(s)                                  */
    float turn_var_per_rad; /* heading variance added per rad turned (scale residual), rad^2/rad */
    float bias_init;        /* starting bias, rad/s                                             */
    float bias_init_sigma;  /* starting bias uncertainty, rad/s                                 */
    float still_time_s;     /* wheels still this long before a zero-velocity update             */
    float still_rate_max;   /* |gyro - bias| above this (rad/s) is motion even with still wheels */
} heading_filter_config_t;

typedef struct {
    heading_filter_config_t cfg;
    float theta;        /* heading, rad, wrapped to (-pi, pi]                       */
    float bias;         /* gyro z bias, rad/s                                       */
    float p_tt;         /* covariance: heading                                      */
    float p_tb;         /* covariance: heading-bias                                 */
    float p_bb;         /* covariance: bias                                         */
    float rate;         /* last fused yaw rate, rad/s (0 while stopped)             */
    float still_s;      /* how long both wheels have been still, s                  */
    int   zupt;         /* 1 if the last step was a zero-velocity update            */
} heading_filter_t;

/* Values measured on 2026-12-13 (robot 5 AM, ~10 V). */
heading_filter_config_t heading_filter_default_config(void);

void  heading_filter_init(heading_filter_t* f, const heading_filter_config_t* cfg);
void  heading_filter_set_heading(heading_filter_t* f, float theta);   /* e.g. odometry reset */

/* One step. gyro_z in rad/s (raw, CCW positive), dt in s, wheels_still = both wheel encoders
 * moved 0 ticks this step. Returns the new heading. */
float heading_filter_step(heading_filter_t* f, float gyro_z, float dt, int wheels_still);

#ifdef __cplusplus
}
#endif
#endif
