#pragma once

/* SLAM -> PX4 position feedback, the PX4 counterpart of ETH NanoSLAM's
 * correct_position() (stm32-app/src/scan_log.c), which re-initialises the
 * Crazyflie Kalman filter at "current estimate + SLAM shift" after each
 * successful optimisation.
 *
 * PX4 has no "reset to pose" command, but EKF2 (1.15.4, ev_pos_control.cpp)
 * resets its horizontal position to the measurement when external-vision
 * position fusion starts and there is no GPS. The ESP sends a short burst of
 * ODOMETRY messages (MAV_FRAME_LOCAL_FRD + PX4's own attitude, because
 * without a compass EKF2 never sets yaw_align and rejects NED vision data),
 * EKF2 snaps to it, then sees the vision data stop and carries on with
 * optical flow alone. One correction per burst, never a continuous loop.
 *
 * SLAM's odometry is PX4's position, so the step EKF2 makes must be removed
 * from it (as Max's code already does for PX4's own resets), or SLAM would
 * count the correction a second time.
 *
 * Pure functions here; the MAVLink and FreeRTOS side lives in mavlink_task.c,
 * slam_bridge.c and experiment_task.c. Host-tested by
 * laptop/tests/test_ekf2_feedback.py. */

#include <stdbool.h>

/* Correction to push into PX4 so that PX4's position matches SLAM's.
 *
 *   map_x/y   SLAM's current pose (correction (+) jump-free odometry)
 *   px4_x/y   PX4's current local position
 *   base_x/y  PX4 position minus jump-free odometry when this SLAM run
 *             started (arming), so PX4's frame stays where it was at takeoff
 *
 * The correction is target - px4 with target = map + base. It is clipped to
 * max_m (the next hold finishes the rest) and ignored below min_m. Returns
 * false when there is nothing to send. */
bool ekf2_fb_correction(float map_x, float map_y, float px4_x, float px4_y,
                        float base_x, float base_y, float min_m, float max_m,
                        float *dx, float *dy);

/* True if a step in PX4's position that velocity does not explain (rx, ry)
 * is the reset we requested (dx, dy): within 35% of its size, or 2 cm. */
bool ekf2_fb_step_matches(float rx, float ry, float dx, float dy);

/* Vision position sent in the burst: PX4's latest position extrapolated by
 * its velocity over age_s (at most 0.1 s), plus whatever part of the
 * correction PX4 has not applied yet. */
void ekf2_fb_measurement(float px4_x, float px4_y, float vx, float vy, float age_s,
                         float remaining_x, float remaining_y, float *mx, float *my);
