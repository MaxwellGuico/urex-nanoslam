#pragma once
/* Odometry for localisation: EKF2 position and heading, both with EKF2's own
 * resets taken out.
 *  - Position: steps of the jump-free PX4 position (mavlink_task slam_x/y:
 *    LOCAL_POSITION_NED at 100 Hz with position resets removed). Integrating
 *    EKF2 velocity at scan-frame rate instead drifted up to 0.5 m from EKF2's
 *    own position in flight (ndt run 1, 2026-12-08), mostly braking at corners.
 *  - Heading: a heading step that the measured yaw rate does not explain is an
 *    EKF2 yaw reset (e.g. when EV yaw fusion starts). It is added to yaw_off and
 *    removed from the odometry heading; velocity is rotated by -yaw_off so the
 *    odometry frame stays the same across resets. */
#include "loc_types.h"

#define LOC_ODOM_MAX_DT_US      2000000   /* no yaw-reset test over longer gaps */
#define LOC_ODOM_YAW_RESET_RAD  0.05f     /* unexplained heading step that counts as a reset */

typedef struct {
    loc_pose_t pose;
    uint64_t last_us;
    float last_x, last_y, last_heading;
    float yaw_off;          /* sum of detected EKF2 yaw resets; position steps are turned back by it */
    uint16_t resets;
    bool started;
} loc_odom_t;

void loc_odom_init(loc_odom_t *o);
/* x, y: jump-free EKF2 position, m NED; heading: rad clockwise from north;
 * yawspeed: rad/s (body z). */
void loc_odom_update(loc_odom_t *o, float x, float y, float heading, float yawspeed, uint64_t t_us);
/* Motion from a to b expressed in a's body frame. */
loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b);
