/* Host tests for the three-drone merge: a synthetic 8 x 6 m room flown by
 * three drones. Drone 0 (self) has perfect odometry; drones 1 and 2 start
 * with a measured-pose error and drift (scale and heading). */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "map_config.h"
#include "teammerge.h"

#define PI_F 3.14159265f
#define DEG(x) ((float)(x) * PI_F / 180.0f)

/* ---- room (NED: x north, y east) ---------------------------------------- */
static const float SEGS[][4] = {
    {0, 0, 8, 0}, {8, 0, 8, 6}, {8, 6, 0, 6}, {0, 6, 0, 0},   /* outer */
    {3.5f, 0, 3.5f, 0.8f}, {4.5f, 6, 4.5f, 5.2f},             /* stubs */
    {3.6f, 2.6f, 4.4f, 2.6f}, {4.4f, 2.6f, 4.4f, 3.4f},       /* box   */
    {4.4f, 3.4f, 3.6f, 3.4f}, {3.6f, 3.4f, 3.6f, 2.6f},
};
#define NSEG (int)(sizeof(SEGS) / sizeof(SEGS[0]))

static float ray(float ox, float oy, float b) {
    float dx = cosf(b), dy = sinf(b), best = INFINITY;
    for (int s = 0; s < NSEG; s++) {
        float ax = SEGS[s][0], ay = SEGS[s][1], ex = SEGS[s][2] - ax, ey = SEGS[s][3] - ay;
        float den = dx * ey - dy * ex;
        if (fabsf(den) < 1e-9f) continue;
        float t = ((ax - ox) * ey - (ay - oy) * ex) / den;
        float u = ((ax - ox) * dy - (ay - oy) * dx) / den;
        if (t > 1e-4f && u >= 0 && u <= 1 && t < best) best = t;
    }
    return best;
}

static float seg_dist(float px, float py) {
    float best = INFINITY;
    for (int s = 0; s < NSEG; s++) {
        float ax = SEGS[s][0], ay = SEGS[s][1], ex = SEGS[s][2] - ax, ey = SEGS[s][3] - ay;
        float u = ((px - ax) * ex + (py - ay) * ey) / (ex * ex + ey * ey);
        u = fminf(fmaxf(u, 0), 1);
        best = fminf(best, hypotf(px - ax - u * ex, py - ay - u * ey));
    }
    return best;
}

static unsigned s_rng = 12345;
static float noise(float sigma) {
    float a = 0;
    for (int i = 0; i < 4; i++) { s_rng = s_rng * 1103515245u + 12345u; a += (float)((s_rng >> 8) & 0xffff) / 65536.0f; }
    return (a - 2.0f) * sigma * 1.732f;
}

#define OFFSET_M 0.039f
static void synth(const tm_pose_t *truth, scan_t *sc) {
    const float step = -DEG(45) / 8.0f;
    memset(sc, 0, sizeof(*sc));
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        for (int d = 0; d < SCAN_NUM_DIRS; d++) {
            float dy = truth->yaw - DEG(45 * d);
            float ox = truth->x + OFFSET_M * cosf(dy), oy = truth->y + OFFSET_M * sinf(dy);
            float a = -4.0f * step + step / 2.0f;
            for (int c = 0; c < 8; c++, a += step) {
                float depth = ray(ox, oy, dy + a) * cosf(a) + noise(0.01f); /* axial */
                int mm = (int)lrintf(depth * 1000.0f);
                sc->frames[f].dists[d][c] = mm > SCAN_MAX_VALID_MM ? SCAN_NO_TARGET
                                            : mm < SCAN_MIN_VALID_MM ? -1 : (int16_t)mm;
            }
        }
    }
}

/* ---- trajectories --------------------------------------------------------- */
#define MAXK 200
static tm_pose_t s_truth[3][MAXK], s_odom[3][MAXK];
static int s_n[3];

static void fly(int d, const float (*way)[2], int nway, float yaw) {
    int n = 0;
    for (int l = 0; l + 1 < nway; l++) {
        float len = hypotf(way[l + 1][0] - way[l][0], way[l + 1][1] - way[l][1]);
        int steps = (int)ceilf(len / 0.35f);
        for (int s = 0; s < steps && n < MAXK; s++) {
            float u = (float)s / (float)steps;
            s_truth[d][n].x = way[l][0] + u * (way[l + 1][0] - way[l][0]);
            s_truth[d][n].y = way[l][1] + u * (way[l + 1][1] - way[l][1]);
            s_truth[d][n].yaw = yaw;
            n++;
        }
    }
    s_n[d] = n;
}

/* Odometry: start error about the start point, then scale and heading drift */
static void drift(int d, float ex, float ey, float eyaw, float scale, float yaw_rate) {
    const tm_pose_t *t = s_truth[d];
    tm_pose_t o = {t[0].x + ex, t[0].y + ey, t[0].yaw + eyaw};
    s_odom[d][0] = o;
    float extra = eyaw;
    for (int k = 1; k < s_n[d]; k++) {
        float dx = t[k].x - t[k - 1].x, dy = t[k].y - t[k - 1].y;
        extra += yaw_rate;
        float c = cosf(extra), s = sinf(extra);
        o.x += scale * (c * dx - s * dy);
        o.y += scale * (s * dx + c * dy);
        o.yaw = t[k].yaw + extra;
        s_odom[d][k] = o;
    }
}

static const float LOOP[][2] = {{1.5f, 1.5f}, {6.5f, 1.5f}, {6.5f, 4.5f}, {1.5f, 4.5f}, {1.5f, 1.5f}};
static const float LOOP_REV[][2] = {{6.5f, 4.5f}, {6.5f, 1.5f}, {1.5f, 1.5f}, {1.5f, 4.5f}, {6.5f, 4.5f}};
static const float LOOP_2[][2] = {{6.5f, 1.5f}, {6.5f, 4.5f}, {1.5f, 4.5f}, {1.5f, 1.5f}, {6.5f, 1.5f}};

static void setup(void) {
    float yaw[SCAN_NUM_DIRS];
    for (int k = 0; k < SCAN_NUM_DIRS; k++) yaw[k] = -DEG(45 * k);
    scan_set_geometry(yaw, OFFSET_M);
    scan_set_columns(8);
    fly(0, LOOP, 5, DEG(10));
    fly(1, LOOP_REV, 5, DEG(-30));
    fly(2, LOOP_2, 5, DEG(100));
    drift(0, 0, 0, 0, 1.0f, 0);
    drift(1, 0.15f, -0.10f, DEG(2.5), 1.06f, DEG(0.03));
    drift(2, -0.12f, 0.12f, DEG(-2.0), 1.04f, DEG(-0.04));
}

/* Feed keyframes in time order, drones interleaved, as the radio would */
static tm_ctx_t *run(const tm_options_t *opt) {
    tm_ctx_t *tm = tm_create(0, opt);
    assert(tm != NULL);
    static scan_t sc;
    s_rng = 12345;
    int nmax = s_n[0] > s_n[1] ? s_n[0] : s_n[1];
    if (s_n[2] > nmax) nmax = s_n[2];
    for (int k = 0; k < nmax; k++) {
        for (int d = 0; d < 3; d++) {
            if (k >= s_n[d]) continue;
            synth(&s_truth[d][k], &sc);
            assert(tm_add_keyframe(tm, (uint8_t)d, &s_odom[d][k], &sc, 1.5f * (float)k) == k);
        }
    }
    return tm;
}

static float placed_error(const tm_ctx_t *tm, int d) {
    float e = 0;
    for (int k = 0; k < s_n[d]; k++) {
        tm_pose_t w;
        assert(tm_placed_pose(tm, (uint8_t)d, k, &w));
        e += hypotf(w.x - s_truth[d][k].x, w.y - s_truth[d][k].y);
    }
    return e / (float)s_n[d];
}

/* Share of wall cells in the merged map within 1.5 cells (or 7.5 cm) of a real wall */
static float map_wall_precision(tm_ctx_t *tm) {
    assert(tm_map_render(tm));
    int N, E;
    const int8_t *m = tm_map(tm, &N, &E);
    assert(m != NULL && N == MAP_CELLS_N && E == MAP_CELLS_E);
    int walls = 0, near = 0;
    float tol = fmaxf(1.5f * MAP_RES_M, 0.075f);
    for (int i = 0; i < N; i++)
        for (int j = 0; j < E; j++)
            if (tm_map_cell_state(m[i * E + j]) == 1) {
                walls++;
                float n = MAP_ORIGIN_N_M + (i + 0.5f) * MAP_RES_M, e = MAP_ORIGIN_E_M + (j + 0.5f) * MAP_RES_M;
                near += seg_dist(n, e) < tol;
            }
    assert(walls > 0);
    return (float)near / (float)walls;
}

int main(void) {
    setup();
    tm_options_t none = tm_default_options(), filt = tm_default_options(), full = tm_default_options();
    none.match = false;
    filt.smooth = false;

    tm_ctx_t *a = run(&none), *b = run(&filt), *c = run(&full);
    const tm_stats_t *st = tm_get_stats(c);
    printf("matches: tried %u, icp ok %u, too far %u, gated %u, used %u; solves %u (%.1f ms total)\n",
           st->match_tried, st->match_icp_ok, st->match_too_far, st->match_gated, st->match_used,
           st->solves, st->solve_us / 1000.0);
    for (int d = 1; d < 3; d++) {
        float ea = placed_error(a, d), eb = placed_error(b, d), ec = placed_error(c, d);
        tm_pose_t corr;
        float sig[3];
        assert(tm_correction(c, (uint8_t)d, s_n[d] - 1, &corr, sig));
        printf("drone %d: mean keyframe error, start poses only %.3f m | online filter %.3f m | smoothed %.3f m"
               " (last sigma %.3f m, %.2f deg)\n", d, ea, eb, ec, sig[0], sig[2] * 180 / PI_F);
        assert(ec < 0.5f * ea);
        assert(ec < 0.06f);
        assert(ec <= eb + 0.01f);
    }
    assert(placed_error(c, 0) < 1e-6f); /* own keyframes stay where they are */
    float pa = map_wall_precision(a), pc = map_wall_precision(c);
    printf("merged map %dx%d cells at %.2f m: wall cells near a real wall, start poses only %.0f%% -> merged %.0f%%\n",
           MAP_CELLS_N, MAP_CELLS_E, MAP_RES_M, 100 * pa, 100 * pc);
    assert(pc > pa);

    /* A teammate scan taken 0.7 m from where its pose says must not be used */
    tm_ctx_t *g = tm_create(0, &full);
    static scan_t sc;
    for (int k = 0; k < s_n[0]; k++) { synth(&s_truth[0][k], &sc); tm_add_keyframe(g, 0, &s_truth[0][k], &sc, (float)k); }
    tm_pose_t liar = s_truth[0][5], where = liar;
    where.x += 0.7f;
    synth(&where, &sc);
    tm_add_keyframe(g, 1, &liar, &sc, 0);
    tm_pose_t w;
    tm_placed_pose(g, 1, 0, &w);
    printf("wrong scan: used %u of %u tried, keyframe moved %.3f m\n", tm_get_stats(g)->match_used,
           tm_get_stats(g)->match_tried, hypotf(w.x - liar.x, w.y - liar.y));
    assert(hypotf(w.x - liar.x, w.y - liar.y) < 0.05f);

    /* All teammate keyframes arrive before any of mine: hardly any can match on
     * arrival, so lining them up is tm_refine()'s job. Then a new run must
     * forget it all, and repeating the run must give the same result. */
    tm_ctx_t *r = tm_create(0, &full);
    float first = 0;
    for (int round = 0; round < 2; round++) {
        s_rng = 999;
        for (int k = 0; k < s_n[1]; k++) { synth(&s_truth[1][k], &sc); tm_add_keyframe(r, 1, &s_odom[1][k], &sc, 1.5f * (float)k); }
        for (int k = 0; k < s_n[0]; k++) {
            synth(&s_truth[0][k], &sc);
            tm_add_keyframe(r, 0, &s_odom[0][k], &sc, 1.5f * (float)k);
            for (int i = 0; i < TM_REFINE_PER_KEYFRAME; i++) tm_refine(r);
        }
        const float e = placed_error(r, 1);
        printf("teammate first, run %d: mean keyframe error %.3f m\n", round + 1, e);
        assert(e < 0.06f);
        if (round == 0) first = e; else assert(fabsf(e - first) < 1e-6f);
        tm_reset_drone(r, 0);
        assert(tm_keyframe_count(r, 0) == 0 && tm_keyframe_count(r, 1) == s_n[1]);
        tm_placed_pose(r, 1, s_n[1] - 1, &w);
        assert(hypotf(w.x - s_odom[1][s_n[1] - 1].x, w.y - s_odom[1][s_n[1] - 1].y) < 1e-5f);
        tm_reset_drone(r, 1);
    }
    tm_destroy(r);

    tm_destroy(a); tm_destroy(b); tm_destroy(c); tm_destroy(g);
    printf("teammerge tests passed\n");
    return 0;
}
