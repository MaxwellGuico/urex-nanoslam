/* Flat C entry points so Python (ctypes) can drive components/teammerge with
 * plain arrays. Host only; not part of the firmware. */

#include <string.h>

#include "map_config.h"
#include "teammerge.h"
#include "tm_head.h"
#include "tm_internal.h"

#ifdef ICP_LINE_COUNT_OPS
extern long long icp_line_distance_checks;
#endif

static void fill(scan_t *s, const int16_t *dists, const float *frames) {
    memset(s, 0, sizeof(*s));
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        memcpy(s->frames[f].dists, dists + f * SCAN_NUM_DIRS * SCAN_NUM_COLS,
               sizeof(s->frames[f].dists));
        s->frames[f].dx = frames[3 * f];
        s->frames[f].dy = frames[3 * f + 1];
        s->frames[f].dyaw = frames[3 * f + 2];
    }
}

void tmx_geometry(const float yaw[SCAN_NUM_DIRS], float offset_m, int columns) {
    scan_set_geometry(yaw, offset_m);
    scan_set_columns(columns);
}

void *tmx_create(int self, int match, int smooth, int own_new) {
    tm_options_t o = {.match = match != 0, .smooth = smooth != 0, .match_own_new = own_new != 0};
    return tm_create((uint8_t)self, &o);
}

void tmx_destroy(void *tm) { tm_destroy((tm_ctx_t *)tm); }

int tmx_add(void *tm, int drone, const float pose[3], const int16_t *dists, const float *frames, float t) {
    static scan_t s;
    fill(&s, dists, frames);
    tm_pose_t p = {pose[0], pose[1], pose[2]};
    return tm_add_keyframe((tm_ctx_t *)tm, (uint8_t)drone, &p, &s, t);
}

int tmx_refine_per_keyframe(void) { return TM_REFINE_PER_KEYFRAME; }
int tmx_refine(void *tm) { return tm_refine((tm_ctx_t *)tm); }

/* Matches of one teammate: k, own, z[3] per row; returns how many */
int tmx_matches(void *h, int drone, float *out, int max) {
    const tm_ctx_t *tm = (const tm_ctx_t *)h;
    int n = 0;
    for (int k = 0; k < tm->n_kf[drone]; k++)
        for (int m = tm->chain[drone].first_match[k]; m >= 0 && n < max; m = tm->chain[drone].match[m].next, n++) {
            const tm_match_t *x = &tm->chain[drone].match[m];
            const float row[5] = {x->k, x->own, x->z[0], x->z[1], x->z[2]};
            memcpy(out + 5 * n, row, sizeof(row));
        }
    return n;
}

void tmx_reset(void *tm, int drone) { tm_reset_drone((tm_ctx_t *)tm, (uint8_t)drone); }

int tmx_placed(void *tm, int drone, int k, float out[3]) {
    tm_pose_t w;
    if (!tm_placed_pose((tm_ctx_t *)tm, (uint8_t)drone, k, &w)) return 0;
    out[0] = w.x; out[1] = w.y; out[2] = w.yaw;
    return 1;
}

int tmx_points(void *tm, int drone, int k, float *out) {
    static uint8_t buf[POINTS_SIZEOF(POINTS_IN_SCAN)] __attribute__((aligned(8)));
    icp_points_t *p = (icp_points_t *)buf;
    if (!tm_placed_points((tm_ctx_t *)tm, (uint8_t)drone, k, p)) return 0;
    memcpy(out, p->items, p->num * sizeof(icp_point_t));
    return (int)p->num;
}

/* Points of a raw scan at a pose (no merge) */
int tmx_scan_points(const float pose[3], const int16_t *dists, const float *frames, float *out) {
    static scan_t s;
    static uint8_t buf[POINTS_SIZEOF(POINTS_IN_SCAN)] __attribute__((aligned(8)));
    icp_points_t *p = (icp_points_t *)buf;
    fill(&s, dists, frames);
    scan_extract_points(&s, pose[0], pose[1], pose[2], p);
    memcpy(out, p->items, p->num * sizeof(icp_point_t));
    return (int)p->num;
}

/* tried, icp_ok, too_far, gated, used, solves, icp_us, solve_us, checks,
 * then ICP rejects by icp_line_status_t (8) */
void tmx_stats(void *tm, double out[17]) {
    const tm_stats_t *s = tm_get_stats((tm_ctx_t *)tm);
    out[0] = s->match_tried; out[1] = s->match_icp_ok; out[2] = s->match_too_far;
    out[3] = s->match_gated; out[4] = s->match_used; out[5] = s->solves;
    out[6] = (double)s->icp_us; out[7] = (double)s->solve_us;
#ifdef ICP_LINE_COUNT_OPS
    out[8] = (double)s->icp_checks; /* this merge only (the global counter is shared) */
#else
    out[8] = -1;
#endif
    for (int i = 0; i < 8; i++) out[9 + i] = s->icp_rejects[i];
}

/* Renders and copies the merged map; returns cells, writes n, e, res, origin */
int tmx_map(void *tm, int8_t *out, int max_cells, float info[5]) {
    int n, e;
    if (!tm_map_render((tm_ctx_t *)tm)) return -1;
    const int8_t *m = tm_map((tm_ctx_t *)tm, &n, &e);
    info[0] = (float)n; info[1] = (float)e; info[2] = MAP_RES_M;
    info[3] = MAP_ORIGIN_N_M; info[4] = MAP_ORIGIN_E_M;
    if (out && n * e <= max_cells) memcpy(out, m, (size_t)n * (size_t)e);
    return n * e;
}

/* ---- wall heading (sim/replay_heading.py) ---- */

static tm_head_t s_head;

void tmx_head_init(void) { tm_head_init(&s_head); }

int tmx_head_update(double t, uint32_t att_ms, float yawspeed, float heading, float height, float speed, int armed) {
    const tm_head_input_t in = {.att_ms = att_ms, .yawspeed = yawspeed, .heading = heading, .height_m = height,
                                .speed_mps = speed, .armed = armed != 0, .fresh = true};
    tm_head_update(&s_head, t, &in);
    return (int)s_head.state;
}

void tmx_head_frame(double t, const int16_t *dist, const uint8_t *status, float sensor_yaw_deg) {
    tm_head_frame(&s_head, t, dist, status, sensor_yaw_deg);
}

/* 1 and the heading (rad) if it would be sent now */
int tmx_head_yaw(double t, float *yaw) { return tm_head_yaw(&s_head, t, yaw); }

int tmx_head_state(void) { return (int)s_head.state; }

int tmx_head_refs(float ref_deg[4]) {
    memcpy(ref_deg, s_head.hl.wh.ref_deg, 4 * sizeof(float));
    return s_head.hl.wh.nref;
}
