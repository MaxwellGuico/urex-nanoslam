#pragma once
/* Flow odometry independent of EKF2's vision fusion (2026-12-18).
 *
 * Dead reckoning from PX4's OPTICAL_FLOW_RAD (the flow sensor's integrated flow,
 * gyro-compensated, times the measured height) and the yaw rate. EKF2's own
 * position already contains every vision fix it fused, so it cannot show that the
 * fixes are wrong: on 18 Dec (SLAM map, T2) MCL/AMCL fixes dragged EKF2 ~3 m back
 * while this dead reckoning, rebuilt from the PX4 logs, ended within 7-12 cm of
 * Vicon (runs 26, 29). loc_gate compares fixes against it (loc_gate.h).
 *
 * Body velocity from one OPTICAL_FLOW_RAD (PX4 v1.16 streams vehicle_optical_flow:
 * integrated_x/y = pixel_flow[0/1], integrated_x/ygyro = delta_angle[0/1]):
 *   vx (forward) = +(integrated_y - integrated_ygyro) / dt * distance
 *   vy (right)   = -(integrated_x - integrated_xgyro) / dt * distance
 * checked against EKF2's own flow velocity (estimator_optical_flow_vel) in the
 * 18 Dec logs: ratio 0.99 forward (log 146), 1.04 sideways (log 150).
 * Pure C, host-tested. */
#include <stdbool.h>
#include <stdint.h>

#include "loc_types.h"

#define FLOW_ODOM_MIN_DIST_M   0.08f    /* below this (on the ground) the drone is not moving */
#define FLOW_ODOM_MAX_DIST_M   4.0f
#define FLOW_ODOM_MAX_DT_US    200000u  /* longer integrations (gaps) are dropped */
#define FLOW_ODOM_MAX_RATE     5.0f     /* rad/s of compensated flow: beyond is a bad sample */

typedef struct {
    loc_pose_t pose;        /* x north, y east (m), yaw rad cw from north: own frame, starts at 0 */
    float path_m;           /* distance travelled */
    uint32_t samples, dropped;
    uint32_t last_yaw_ms;   /* time_boot_ms of the previous yaw-rate sample */
    bool have_yaw;
} flow_odom_t;

void flow_odom_init(flow_odom_t *f);
/* Heading: integrate the yaw rate (rad/s, body z) between PX4 time_boot_ms stamps. */
void flow_odom_yaw_rate(flow_odom_t *f, float yawspeed, uint32_t time_boot_ms);
/* One OPTICAL_FLOW_RAD. Returns false if the sample was dropped. quality 0 = invalid. */
bool flow_odom_flow(flow_odom_t *f, uint32_t integration_us, float ix, float iy, float ixgyro, float iygyro,
                    float distance_m, uint8_t quality);
