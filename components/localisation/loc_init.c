#include "loc_init.h"

#include <string.h>

void loc_init_stack_reset(loc_init_stack_t *s) {
    s->n = 0;
    s->scans = 0;
    s->last_odom = (loc_pose_t){0};
}

void loc_init_stack_add(loc_init_stack_t *s, const loc_pt_t *body, int n, loc_pose_t odom) {
    /* Room for an even share of the remaining scans */
    int left = LOC_INIT_SCANS - s->scans;
    if (left < 1) left = 1;
    int room = (LOC_MAX_POINTS - s->n) / left;
    int step = (n > room && room > 0) ? (n + room - 1) / room : 1;
    for (int k = 0; k < n && s->n < LOC_MAX_POINTS; k += step) {
        loc_pose_t p = loc_compose(odom, (loc_pose_t){ body[k].x, body[k].y, 0 });
        s->pts[s->n++] = (loc_pt_t){ p.x, p.y };
    }
    s->scans++;
    s->last_odom = odom;
}

void loc_init_search(const loc_init_stack_t *s, loc_pose_t prior, uint32_t seed, loc_init_result_t *out) {
    static loc_pt_t body[LOC_MAX_POINTS];
    loc_pose_t inv = loc_inverse(s->last_odom);
    for (int k = 0; k < s->n; k++) {
        loc_pose_t p = loc_compose(inv, (loc_pose_t){ s->pts[k].x, s->pts[k].y, 0 });
        body[k] = (loc_pt_t){ p.x, p.y };
    }
    memset(out, 0, sizeof *out);
    out->prior = prior;
    out->pose = prior;
    out->score = -1.0f;
    const loc_pose_t zero = {0};
    loc_result_t r;

    loc_method_t m = loc_method();
    if (m == LOC_METHOD_MCL || m == LOC_METHOD_AMCL) {
        loc_reset(prior, LOC_INIT_MCL_SPREAD_M, LOC_INIT_YAW_HALF_RAD, seed);
        for (int k = 0; k < LOC_INIT_MCL_ROUNDS; k++) loc_localise(body, s->n, prior, zero, &r);
        out->candidates = 1;
        out->accepted = r.accept;
        out->ok = r.accept;
        out->pose = r.pose;
        out->score = r.score;
        out->n = r.matched;
        return;
    }

    /* NDT: one match on the stacked scans takes ~150 ms on the ESP32-S3, so the
     * 5 x 5 x 9 grid took ~34 s and finished after the drone had landed (18 Dec
     * ndt runs 1-2). NDT's own basin covers the box placement error (+-0.3 m), so
     * it searches heading only (5 candidates, ~0.8 s). ICP keeps the full grid. */
    const int nxy = m == LOC_METHOD_NDT ? 0 : (int)(LOC_INIT_XY_HALF_M / LOC_INIT_XY_STEP_M + 0.5f);
    const int nyaw = m == LOC_METHOD_NDT ? (int)(LOC_INIT_NDT_YAW_HALF_RAD / LOC_INIT_YAW_STEP_RAD + 0.5f)
                                         : (int)(LOC_INIT_YAW_HALF_RAD / LOC_INIT_YAW_STEP_RAD + 0.5f);
    for (int a = -nyaw; a <= nyaw; a++) {
        for (int i = -nxy; i <= nxy; i++) {
            for (int j = -nxy; j <= nxy; j++) {
                loc_pose_t g = { prior.x + LOC_INIT_XY_STEP_M * i, prior.y + LOC_INIT_XY_STEP_M * j,
                                 loc_wrap(prior.yaw + LOC_INIT_YAW_STEP_RAD * a) };
                loc_localise(body, s->n, g, zero, &r);
                out->candidates++;
                if (!r.accept) continue;
                out->accepted++;
                if (r.score > out->score) {
                    out->score = r.score;
                    out->pose = r.pose;
                    out->n = r.matched;
                    out->ok = true;
                }
            }
        }
    }
}
