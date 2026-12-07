#pragma once
/* Odometry for localisation: EKF2 NED velocity integrated over time and EKF2
 * heading, both with EKF2's own resets taken out.
 *  - Position: integrating velocity keeps PX4 position resets (and EKF2 being
 *    pulled by our own vision poses) out of the prediction.
 *  - Heading: a heading step that the measured yaw rate does not explain is an
 *    EKF2 yaw reset (e.g. when EV yaw fusion starts). It is added to yaw_off and
 *    removed from the odometry heading; velocity is rotated by -yaw_off so the
 *    odometry frame stays the same across resets. */
#include "loc_types.h"

#define LOC_ODOM_MAX_DT_US      2000000   /* longer gaps are not integrated */
#define LOC_ODOM_YAW_RESET_RAD  0.05f     /* unexplained heading step that counts as a reset */

typedef struct {
    loc_pose_t pose;
    uint64_t last_us;
    float last_vn, last_ve, last_heading;
    float yaw_off;          /* sum of detected EKF2 yaw resets */
    uint16_t resets;
    bool started;
} loc_odom_t;

void loc_odom_init(loc_odom_t *o);
/* vn, ve: m/s NED; heading: rad clockwise from north; yawspeed: rad/s (body z). */
void loc_odom_update(loc_odom_t *o, float vn, float ve, float heading, float yawspeed, uint64_t t_us);
/* Motion from a to b expressed in a's body frame. */
loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b);
