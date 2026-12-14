#ifndef WHEEL_DESAT_H
#define WHEEL_DESAT_H
/*
 * Wheel-target desaturation: if either wheel's target speed is above what that wheel can reach
 * at the present battery voltage, scale BOTH targets by the same factor k <= 1. That keeps the
 * ratio of the wheel speeds, and so the path curvature vx/wz, and only slows the robot. Without
 * it the weaker (right) wheel falls behind on its own and the robot veers right (2026-12-13:
 * 10-18 deg/s at 0.8 m/s commanded; see MOTOR_MODEL.md).
 *
 * Top-speed model per wheel and direction (wheel frame, rad/s):
 *     w_max(V) = w_ref * (V - v_stall) / (v_ref - v_stall) * margin
 * w_ref is the measured plateau at the loaded battery voltage v_ref. v_stall is the voltage
 * equivalent of the friction/deadband offset (the feedforward intercept); it is a guess until the
 * high-speed characterisation measures top speed at two voltages.
 *
 * Pure C, no Pico dependencies (host-testable).
 */
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float w_ref_pos[2];   /* [wheel] top speed for a positive wheel-frame target, rad/s, at v_ref */
    float w_ref_neg[2];   /* [wheel] top speed (magnitude) for a negative wheel-frame target       */
    float v_ref;          /* loaded battery voltage at which w_ref was measured, V               */
    float v_stall;        /* voltage-equivalent offset, V (unverified)                            */
    float v_min_valid;    /* below this the battery reading is not trusted: use v_ref             */
    float margin;         /* fraction of the top speed to allow (headroom for the wheel PID)       */
} wheel_desat_config_t;

wheel_desat_config_t wheel_desat_default_config(void);

/* Top speed (magnitude, rad/s) of wheel `idx` (0 = left, 1 = right) for a target of sign `target`,
 * at battery voltage vbatt, including the margin. */
float wheel_desat_limit(const wheel_desat_config_t* c, int idx, float target, float vbatt);

/* Scale factor k in (0, 1] to apply to both wheel targets. */
float wheel_desat_scale(const wheel_desat_config_t* c, float w_left, float w_right, float vbatt);

#ifdef __cplusplus
}
#endif
#endif
