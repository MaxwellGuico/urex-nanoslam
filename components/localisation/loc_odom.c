#include "loc_odom.h"

void loc_odom_init(loc_odom_t *o) { *o = (loc_odom_t){0}; }

void loc_odom_update(loc_odom_t *o, float vn, float ve, float heading, uint64_t t_us) {
    if (o->started && t_us > o->last_us && t_us - o->last_us <= LOC_ODOM_MAX_DT_US) {
        float dt = (float)(t_us - o->last_us) * 1e-6f;
        o->pose.x += 0.5f * (vn + o->last_vn) * dt;
        o->pose.y += 0.5f * (ve + o->last_ve) * dt;
    }
    o->pose.yaw = loc_wrap(heading);
    o->last_us = t_us;
    o->last_vn = vn;
    o->last_ve = ve;
    o->started = true;
}

loc_pose_t loc_odom_delta(loc_pose_t a, loc_pose_t b) {
    return loc_compose(loc_inverse(a), b);
}
