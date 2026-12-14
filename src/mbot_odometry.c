#include "mbot_odometry.h"
#include <math.h>

#ifndef PI
#define PI 3.14159265358979323846f
#endif

void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta) {
    // Update pose
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += wz * dt;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;
}

void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta) {
    // Update pose
    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
    *theta += gyro_z * dt;

    // Normalize theta to [-pi, pi]
    while (*theta > PI) *theta -= 2.0 * PI;
    while (*theta <= -PI) *theta += 2.0 * PI;   

}

void mbot_calculate_odometry_with_heading(float vx, float dt, float theta_prev, float theta_new, float* x, float* y) {
    // Advance along the mid-step heading (the heading itself comes from the heading filter)
    float dth = theta_new - theta_prev;
    while (dth > PI) dth -= 2.0f * PI;
    while (dth <= -PI) dth += 2.0f * PI;
    float th_mid = theta_prev + 0.5f * dth;
    *x += vx * dt * cosf(th_mid);
    *y += vx * dt * sinf(th_mid);
}

//void mbot_calculate_gyro_ekf_odometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta) {
//    // Update pose
//    *x += vx * dt * cos(*theta) - vy * dt * sin(*theta);
//    *y += vx * dt * sin(*theta) + vy * dt * cos(*theta);
//    *theta += gyro_z * dt;
//
//    // Normalize theta to [-pi, pi]
//    while (*theta > PI) *theta -= 2.0 * PI;
//    while (*theta <= -PI) *theta += 2.0 * PI;   
//}                           