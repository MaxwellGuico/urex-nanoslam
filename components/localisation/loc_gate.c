#include "loc_gate.h"

loc_gate_cfg_t loc_gate_default(void) {
    return (loc_gate_cfg_t){ .max_jump_m = 0.3f, .max_jump_rad = 0.1745f,
                             .lost_after_us = 2000000, .resume_after = 2 };
}

void loc_gate_init(loc_gate_t *g, loc_pose_t map_T_odom, uint64_t now_us) {
    /* Not sending until the first good match; at start one is enough (the
     * ground init search already aligned us), after a loss resume_after are needed. */
    *g = (loc_gate_t){ .map_T_odom = map_T_odom, .last_ok_us = now_us };
}

loc_pose_t loc_gate_guess(const loc_gate_t *g, loc_pose_t odom) {
    return loc_compose(g->map_T_odom, odom);
}

bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, loc_result_t *r, uint64_t now_us) {
    loc_pose_t guess = loc_gate_guess(g, odom);
    bool ok = r->accept;
    if (ok) {
        float jump = hypotf(r->pose.x - guess.x, r->pose.y - guess.y);
        float dyaw = fabsf(loc_wrap(r->pose.yaw - guess.yaw));
        ok = jump <= c->max_jump_m && dyaw <= c->max_jump_rad;
    }
    r->accept = ok;
    if (!ok) {
        g->rejected++;
        g->rejected_in_row++;
        g->good_in_row = 0;
        if (now_us - g->last_ok_us > c->lost_after_us) g->sending = false;
        return false;
    }
    g->accepted++;
    g->rejected_in_row = 0;
    g->last_ok_us = now_us;
    g->map_T_odom = loc_compose(r->pose, loc_inverse(odom));
    if (g->good_in_row < 255) g->good_in_row++;
    /* Never sent yet (start) -> first good match sends. Lost -> need resume_after in a row. */
    bool was_lost = !g->sending && (g->sent > 0 || g->rejected > 0);
    if (!g->sending && (!was_lost || g->good_in_row >= c->resume_after)) g->sending = true;
    if (g->sending) g->sent++;
    return g->sending;
}
