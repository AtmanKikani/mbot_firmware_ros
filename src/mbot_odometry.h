#ifndef MBOT_ODOMETRY_H
#define MBOT_ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Calculate odometry based on velocities
 * 
 * @param vx Forward velocity in m/s
 * @param vy Lateral velocity in m/s (always 0 for diff drive)
 * @param wz Angular velocity in rad/s
 * @param dt Time step in seconds
 * @param x Current x position (will be updated)
 * @param y Current y position (will be updated)
 * @param theta Current orientation (will be updated)
 */
void mbot_calculate_odometry(float vx, float vy, float wz, float dt, float* x, float* y, float* theta);

/**
 * @brief Calculate odometry based on velocities and gyro readings
 * 
 * @param vx Forward velocity in m/s
 * @param vy Lateral velocity in m/s (always 0 for diff drive)
 * @param wz Angular velocity in rad/s
 * @param dt Time step in seconds
 * @param gyro_z Gyro reading
 * @param x Current x position (will be updated)
 * @param y Current y position (will be updated)
 * @param theta Current orientation (will be updated)
 */
void mbot_calculate_gyrodometry(float vx, float vy, float wz, float dt, float gyro_z, float* x, float* y, float* theta);

/**
 * @brief Advance the position with wheel distance along a heading supplied from outside
 *        (the heading filter), using the mid-step heading.
 *
 * @param vx Forward velocity in m/s (wheels)
 * @param dt Time step in seconds
 * @param theta_prev Heading at the start of the step (rad)
 * @param theta_new Heading at the end of the step (rad)
 * @param x Current x position (will be updated)
 * @param y Current y position (will be updated)
 */
void mbot_calculate_odometry_with_heading(float vx, float dt, float theta_prev, float theta_new, float* x, float* y);

#ifdef __cplusplus
}
#endif

#endif // MBOT_ODOMETRY_H 