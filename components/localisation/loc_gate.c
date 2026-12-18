#include "loc_gate.h"

#define LOC_GATE_RESUME_AFTER 2

loc_gate_cfg_t loc_gate_default(void) {
    return (loc_gate_cfg_t){ .max_jump_m = 0.3f, .max_jump_rad = 0.1745f, .hold_yaw = false,
                             .lost_after_us = 2000000, .resume_after = LOC_GATE_RESUME_AFTER,
                             .drift_xy_m = 0.3f, .drift_xy_per_m = 0.15f,
                             .drift_yaw_rad = 0.0873f, .drift_yaw_rad_per_s = 0.00349f };
}

void loc_gate_init(loc_gate_t *g, loc_pose_t map_T_odom, uint64_t now_us, bool trusted) {
    *g = (loc_gate_t){ .map_T_odom = map_T_odom, .last_ok_us = now_us,
                       .need = trusted ? 1 : LOC_GATE_RESUME_AFTER };
}

loc_pose_t loc_gate_guess(const loc_gate_t *g, loc_pose_t odom) {
    return loc_compose(g->map_T_odom, odom);
}

static void lose(loc_gate_t *g, const loc_gate_cfg_t *c) {
    g->sending = false;
    g->good_in_row = 0;
    g->need = c->resume_after;
}

bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, const loc_indep_t *indep,
                     loc_result_t *r, uint64_t now_us) {
    loc_pose_t guess = loc_gate_guess(g, odom);
    if (indep && !g->anchored) {
        /* The alignment at init, carried to the independent odometry's frame */
        g->map_T_ind0 = loc_compose(guess, loc_inverse(indep->pose));
        g->ind_path0 = indep->path_m;
        g->anchor_us = now_us;
        g->anchored = true;
    }
    bool ok = r->accept;
    if (ok) {
        float jump = hypotf(r->pose.x - guess.x, r->pose.y - guess.y);
        float dyaw = fabsf(loc_wrap(r->pose.yaw - guess.yaw));
        ok = jump <= c->max_jump_m && dyaw <= c->max_jump_rad;
    }
    if (ok && indep && g->anchored) {
        /* Total correction since the anchor vs what the independent odometry can drift */
        loc_pose_t pred = loc_compose(g->map_T_ind0, indep->pose);
        loc_pose_t corr = { r->pose.x - pred.x, r->pose.y - pred.y, loc_wrap(r->pose.yaw - pred.yaw) };
        g->last_corr = corr;
        float path = indep->path_m - g->ind_path0;
        float secs = (float)(now_us - g->anchor_us) * 1e-6f;
        bool xy_bad = c->drift_xy_m > 0.0f && hypotf(corr.x, corr.y) > c->drift_xy_m + c->drift_xy_per_m * path;
        bool yaw_bad = c->drift_yaw_rad > 0.0f && !c->hold_yaw &&
                       fabsf(corr.yaw) > c->drift_yaw_rad + c->drift_yaw_rad_per_s * secs;
        if (xy_bad || yaw_bad) { ok = false; g->inconsistent++; }
    }
    r->accept = ok;
    /* Too long since the last good match (rejections or no scans at all): lost */
    bool stale = now_us - g->last_ok_us > c->lost_after_us;
    if (!ok) {
        g->rejected++;
        g->rejected_in_row++;
        g->good_in_row = 0;
        if (stale) lose(g, c);
        return false;
    }
    if (stale && g->sending) lose(g, c);
    g->accepted++;
    g->rejected_in_row = 0;
    g->last_ok_us = now_us;
    if (c->hold_yaw) r->pose.yaw = guess.yaw;   /* position from the match, heading from odometry */
    g->map_T_odom = loc_compose(r->pose, loc_inverse(odom));
    if (g->good_in_row < 255) g->good_in_row++;
    if (!g->sending && g->good_in_row >= g->need) g->sending = true;
    if (g->sending) g->sent++;
    return g->sending;
}
