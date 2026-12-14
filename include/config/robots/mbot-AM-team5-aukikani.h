/* Robot profile: mbot-AM-team5-aukikani (team 5 AM). Selected by CMake from the hostname.
 * Values measured 2026-11-10 (radii) and 2026-12-13 (gyro, top speed); provenance in
 * MOTOR_MODEL.md and ~/development_docs_and_insights/03_odometry_imu_fusion.md.
 * Regenerate with tools/characterisation/robot_characterise.py --apply. */
#ifndef MBOT_ROBOT_PROFILE_H
#define MBOT_ROBOT_PROFILE_H

/* Odometry radii (m): odom_calibration.py, tape and poster, 2026-11-10 */
#define DIFF_WHEEL_RADIUS        0.04172
#define DIFF_BASE_RADIUS         0.08695

/* Gyro scale per turn direction (firmware-integrated gyro, 6 poster spins, 2026-12-13) */
#define MBOT_HF_SCALE_CCW        1.00409f
#define MBOT_HF_SCALE_CW         1.00259f

/* Wheel top speed (rad/s, wheel frame) at loaded battery voltage V_REF (0.8 m/s straights, 2026-12-13).
 * Backward values assumed equal to forward; V_STALL is a guess. */
#define MBOT_DESAT_W_REF_L_POS   15.63f
#define MBOT_DESAT_W_REF_L_NEG   15.63f
#define MBOT_DESAT_W_REF_R_POS   14.84f
#define MBOT_DESAT_W_REF_R_NEG   14.84f
#define MBOT_DESAT_V_REF         9.45f
#define MBOT_DESAT_V_STALL       1.0f
#define MBOT_DESAT_MARGIN        0.95f

#endif
