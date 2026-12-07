#pragma once
/* Odometry for localisation: EKF2 NED velocity integrated over time, heading
 * from EKF2 attitude. Integrating velocity keeps PX4 position resets (and
 * EKF2 being pulled by our own vision poses) out of the prediction. */
#include "loc_types.h"

#define LOC_ODOM_MAX_DT_US 500000   /* longer gaps are not integrated */

typedef struct {
    loc_pose_t pose;
    uint64_t last_us;
    float last_vn, last_ve;
    bool started;
} loc_odom_t;

void loc_odom_init(loc_odom_t *o);
/* vn, ve: m/s NED; heading: rad clockwise from north. Trapezoidal integration. */
void loc_odom_update(loc_odom_t *o, float vn, float ve, float heading, uint64_t t_us);
/* Motion from a to b expressed in a's body frame. */
loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b);
