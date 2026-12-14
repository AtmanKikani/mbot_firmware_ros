#ifndef CONFIG_MBOT_CLASSIC_CONFIG_H
#define CONFIG_MBOT_CLASSIC_CONFIG_H

// Hardware Parameters
#define GEAR_RATIO              78.0
#define ENCODER_RES             48.0  // Default encoder resolution.

// Per-robot profile (set by CMake from the hostname; see characterisation_strategy.md).
// It may define DIFF_WHEEL_RADIUS, DIFF_BASE_RADIUS and the MBOT_HF_* / MBOT_DESAT_* constants.
#ifdef MBOT_ROBOT_PROFILE
#include MBOT_ROBOT_PROFILE
#endif

// MBot Classic Parameters (defaults: robot mbot-AM-team5, calibrated 2026-11-10)
#define DIFF_WHEEL_DIAMETER          0.0837
#ifndef DIFF_WHEEL_RADIUS
#define DIFF_WHEEL_RADIUS            0.04172  // calibrated 2026-11-10, was 0.04183
#endif
#ifndef DIFF_BASE_RADIUS
#define DIFF_BASE_RADIUS             0.08695  // calibrated 2026-11-10, was 0.085
#endif
#define MOT_R                        1   // Right motor slot
#define MOT_L                        0   // Left motor slot
#define MOT_UNUSED                   2   // Unused motor slot
#define MOT_LIDAR                    3   // M3 SERVO motor slot for Lidar
#define NUM_MOT_SLOTS                3   // Total number of wheel motor slots

#endif  /* CONFIG_MBOT_CLASSIC_CONFIG_H */
