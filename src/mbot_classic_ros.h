/**
 * @file mbot_classic_ros.h
 * @brief MicroROS integration for MBot Classic
 */
#ifndef MBOT_CLASSIC_ROS_H
#define MBOT_CLASSIC_ROS_H

// 1 = also run the BHI160 mag-fused rotation vector and publish it on /imu_rv.
// Off by default: on 2026-12-12 it tripled control-loop jitter (IMU IRQ work) and cost publish rate.
#define MBOT_PUBLISH_IMU_RV 0

#include <stdio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <mbot/defs/mbot_params.h>
#include "config/mbot_classic_config.h"
#include <hardware/sync.h>

// Critical section macros
#define ENTER_CRITICAL() uint32_t __irq = save_and_disable_interrupts()
#define EXIT_CRITICAL() restore_interrupts(__irq)

// Drive mode definitions
enum drive_modes
{
    MODE_MOTOR_PWM = 0,      // Direct PWM control
    MODE_MOTOR_VEL = 1,      // motor velocity control
    MODE_MBOT_VEL = 2        // Robot body velocity control
};

// Robot state structure
typedef struct {
    int64_t timestamp_us;
    // Odometry
    float odom_x;
    float odom_y;
    float odom_theta;
    // Gyrodometry
    float gyrodom_x;
    float gyrodom_y;
    float gyrodom_theta;
    // Body velocity
    float vx;
    float vy;
    float wz;
    // Wheel state
    float wheel_vel[NUM_MOT_SLOTS]; 
    int32_t encoder_ticks[NUM_MOT_SLOTS]; 
    int32_t encoder_delta_ticks[NUM_MOT_SLOTS];
    // Motor control
    float motor_pwm[NUM_MOT_SLOTS];
    // IMU data
    float imu_gyro[3];  // x, y, z
    float imu_accel[3]; // x, y, z
    float imu_quat[4];  // w, x, y, z
    float imu_mag[3];   // Magnetometer data (uT)
    uint8_t imu_mag_status;     // BHI160 mag calibration status 0..3
    float imu_quat_mag[4];      // w, x, y, z: mag-fused rotation vector
    int16_t imu_quat_mag_qlty;  // raw BHI160 accuracy of imu_quat_mag
    uint32_t imu_mag_count;     // new-sample counter, so /imu_mag sends each sample once
    float imu_rpy[3];   // Roll, pitch, yaw
    // Analog inputs
    float analog_in[4]; // 4 ADC channels
    // Encoder data
    int64_t last_encoder_time;
    int64_t encoder_delta_t;
#ifdef MBOT_DEBUG_PID
    float debug_pid_left;   // raw left PID output, wheel frame; runtime only, never saved to FRAM
#endif
} mbot_state_t;

// Command structure
typedef struct {
    int64_t timestamp_us;   // pico time
    float vx;
    float vy; // 0 when using diff drive
    float wz;
    float wheel_vel[NUM_MOT_SLOTS]; // 0=left, 1=right, 2=rear
    float motor_pwm[NUM_MOT_SLOTS]; // 0=left, 1=right, 2=rear
    int drive_mode;  // 0=PWM, 1=wheel vel, 2=body vel
} mbot_cmd_t;

// Extern declarations for global state variables defined in mbot_classic_ros.c
extern mbot_state_t mbot_state;
extern mbot_cmd_t mbot_cmd;

/**
 * @brief Initialize microROS communication
 * 
 * @return int MBOT_OK on success, MBOT_ERROR otherwise
 */
int mbot_init_micro_ros(void);

/**
 * @brief Handle incoming ROS messages
 * 
 * @return int MBOT_OK on success, MBOT_ERROR otherwise
 */
int mbot_spin_micro_ros(void);

/**
 * @brief Set up ROS publishers and subscribers
 * 
 * @return int MBOT_OK on success, MBOT_ERROR otherwise
 */
int mbot_init_micro_ros_comm(void);

#endif /* MBOT_CLASSIC_ROS_H */ 