#pragma once
/* VISION_POSITION_ESTIMATE for PX4 EKF2 external vision (EKF2_EV_CTRL xy + yaw). */
#include "loc_types.h"
#include "common/mavlink.h"

/* 3x3 (x, y, yaw) covariance -> MAVLink 21-element upper triangle of the 6x6
 * (x, y, z, roll, pitch, yaw). Unmeasured z / roll / pitch get 1e3 variance. */
void ev_covariance(const float cov[3][3], float out[21]);

/* usec: measurement time on the ESP clock (PX4 converts it via TIMESYNC).
 * z, roll, pitch: PX4's current values, passed through (not fused with EV_CTRL 9). */
void ev_pack(mavlink_message_t *msg, uint8_t sysid, uint8_t compid, uint64_t usec,
             loc_pose_t pose, const float cov[3][3], float z, float roll, float pitch);
