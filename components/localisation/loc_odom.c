#include "loc_odom.h"

void loc_odom_init(loc_odom_t *o) { *o = (loc_odom_t){0}; }

void loc_odom_update(loc_odom_t *o, float x, float y, float heading, float yawspeed, uint64_t t_us) {
    if (o->started && t_us > o->last_us) {
        float dt = (float)(t_us - o->last_us) * 1e-6f;
        float dh = loc_wrap(heading - o->last_heading), expected = yawspeed * dt;
        if (dt <= LOC_ODOM_MAX_DT_US * 1e-6f &&
            fabsf(dh - expected) > LOC_ODOM_YAW_RESET_RAD + 0.5f * fabsf(expected)) {
            o->yaw_off = loc_wrap(o->yaw_off + dh - expected);
            o->resets++;
        }
        /* position step in the odometry frame: EKF2 frame rotated back by yaw_off */
        float c = cosf(o->yaw_off), s = sinf(o->yaw_off);
        float n = x - o->last_x, e = y - o->last_y;
        o->pose.x += c * n + s * e;
        o->pose.y += -s * n + c * e;
    }
    o->pose.yaw = loc_wrap(heading - o->yaw_off);
    o->last_us = t_us;
    o->last_x = x;
    o->last_y = y;
    o->last_heading = heading;
    o->started = true;
}

loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b) {
    return loc_compose(loc_inverse(a), b);
}
