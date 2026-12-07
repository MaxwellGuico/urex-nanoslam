#include "loc_odom.h"

void loc_odom_init(loc_odom_t *o) { *o = (loc_odom_t){0}; }

void loc_odom_update(loc_odom_t *o, float vn, float ve, float heading, float yawspeed, uint64_t t_us) {
    if (o->started && t_us > o->last_us && t_us - o->last_us <= LOC_ODOM_MAX_DT_US) {
        float dt = (float)(t_us - o->last_us) * 1e-6f;
        float dh = loc_wrap(heading - o->last_heading), expected = yawspeed * dt;
        if (fabsf(dh - expected) > LOC_ODOM_YAW_RESET_RAD + 0.5f * fabsf(expected)) {
            o->yaw_off = loc_wrap(o->yaw_off + dh - expected);
            o->resets++;
        }
        /* velocities in the odometry frame: EKF2 frame rotated back by yaw_off */
        float c = cosf(o->yaw_off), s = sinf(o->yaw_off);
        float n = 0.5f * (vn + o->last_vn), e = 0.5f * (ve + o->last_ve);
        o->pose.x += (c * n + s * e) * dt;
        o->pose.y += (-s * n + c * e) * dt;
    }
    o->pose.yaw = loc_wrap(heading - o->yaw_off);
    o->last_us = t_us;
    o->last_vn = vn;
    o->last_ve = ve;
    o->last_heading = heading;
    o->started = true;
}

loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b) {
    return loc_compose(loc_inverse(a), b);
}
