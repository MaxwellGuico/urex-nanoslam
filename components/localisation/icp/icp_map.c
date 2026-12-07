/* Point-to-line ICP against the map's points + normals. Port of icp_register()
 * in laptop/localisation/localise_offline.py (nearest map point within 0.25 m,
 * worst 10 % trimmed, Gauss-Newton on the perpendicular distance). */
#include "loc_internal.h"

#include <stdlib.h>
#include <string.h>

#define ICP_MAX_DIST    0.25f
#define ICP_INLIER_PERP 0.10f
#define ICP_TRIM_Q      0.90f
#define ICP_MIN_COND    1e-3f

static const loc_map_t *s_map;
static int16_t match[LOC_MAX_POINTS];
static float err[LOC_MAX_POINTS], abserr[LOC_MAX_POINTS];

size_t icp_static_bytes(void) { return sizeof match + sizeof err + sizeof abserr; }

void icp_bind(const loc_map_t *map) { s_map = map; }

/* Nearest map point to (x, y) within ICP_MAX_DIST (squared distance out); -1 if none.
 * Buckets are res >= ICP_MAX_DIST wide, so the 3x3 neighbourhood is enough. */
static int nearest(float x, float y, float *d2_out) {
    int ci = (int)floorf((x - s_map->x0) / s_map->res), cj = (int)floorf((y - s_map->y0) / s_map->res);
    int best = -1;
    float best_d2 = ICP_MAX_DIST * ICP_MAX_DIST;
    for (int j = cj - 1; j <= cj + 1; j++) {
        if (j < 0 || j >= s_map->h) continue;
        for (int i = ci - 1; i <= ci + 1; i++) {
            if (i < 0 || i >= s_map->w) continue;
            size_t b = (size_t)j * s_map->w + i;
            for (uint32_t k = s_map->starts[b]; k < s_map->starts[b + 1]; k++) {
                const float *p = s_map->points + 4 * k;
                float dx = x - p[0], dy = y - p[1], d2 = dx * dx + dy * dy;
                if (d2 <= best_d2) { best_d2 = d2; best = (int)k; }
            }
        }
    }
    *d2_out = best_d2;
    return best;
}

static int cmp_float(const void *a, const void *b) {
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

/* np.quantile(v, q) with linear interpolation; sorts `v` */
static float quantile(float *v, int m, float q) {
    qsort(v, (size_t)m, sizeof *v, cmp_float);
    float pos = q * (float)(m - 1);
    int lo = (int)floorf(pos);
    if (lo >= m - 1) return v[m - 1];
    return v[lo] + (pos - (float)lo) * (v[lo + 1] - v[lo]);
}

void icp_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_result_t *out) {
    if (n < LOC_MIN_POINTS) { out->status = LOC_ST_TOO_FEW_POINTS; return; }
    loc_pose_t pose = guess;
    float H[3][3] = {{0}};
    bool converged = false, have_h = false;
    int it;
    float rss = 0.0f;
    int used = 0;
    for (it = 0; it < LOC_GN_ITERATIONS; it++) {
        float c = cosf(pose.yaw), s = sinf(pose.yaw);
        int m = 0;
        for (int p = 0; p < n; p++) {
            float wx = pose.x + c * body[p].x - s * body[p].y, wy = pose.y + s * body[p].x + c * body[p].y;
            float d2;
            int k = nearest(wx, wy, &d2);
            match[p] = -1;
            if (k < 0) continue;
            const float *q = s_map->points + 4 * k;
            if (q[2] == 0.0f && q[3] == 0.0f) continue;   /* no line fit at that map point */
            match[p] = (int16_t)k;
            err[p] = q[2] * (wx - q[0]) + q[3] * (wy - q[1]);
            abserr[m++] = fabsf(err[p]);
        }
        out->matched = (uint16_t)m;
        if (m < 3) { have_h = false; break; }
        float thr = quantile(abserr, m, ICP_TRIM_Q);
        float g[3] = {0};
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) H[a][b] = 0.0f;
        rss = 0.0f;
        used = 0;
        for (int p = 0; p < n; p++) {
            if (match[p] < 0 || fabsf(err[p]) > thr) continue;
            const float *q = s_map->points + 4 * match[p];
            float bx = body[p].x, by = body[p].y;
            float J[3] = {q[2], q[3], q[2] * (-s * bx - c * by) + q[3] * (c * bx - s * by)};
            for (int a = 0; a < 3; a++) {
                for (int b = 0; b < 3; b++) H[a][b] += J[a] * J[b];
                g[a] += J[a] * err[p];
            }
            rss += err[p] * err[p];
            used++;
        }
        have_h = true;
        float delta[3], ng[3] = {-g[0], -g[1], -g[2]};
        if (!loc_solve3(H, ng, delta)) { have_h = false; break; }
        if (loc_gn_step(&pose, delta)) { converged = true; it++; break; }
    }
    out->iterations = (uint16_t)it;

    /* Inliers: matched to a wall line within 0.1 m at the final pose */
    float c = cosf(pose.yaw), s = sinf(pose.yaw);
    int inliers = 0;
    for (int p = 0; p < n; p++) {
        float wx = pose.x + c * body[p].x - s * body[p].y, wy = pose.y + s * body[p].x + c * body[p].y;
        float d2;
        int k = nearest(wx, wy, &d2);
        if (k < 0) continue;
        const float *q = s_map->points + 4 * k;
        if (q[2] == 0.0f && q[3] == 0.0f) continue;
        if (fabsf(q[2] * (wx - q[0]) + q[3] * (wy - q[1])) <= ICP_INLIER_PERP) inliers++;
    }
    out->pose = pose;
    out->matched = (uint16_t)inliers;
    out->score = (float)inliers / (float)n;
    float sigma2 = used > 3 ? rss / (float)(used - 3) : 1.0f;
    if (have_h && loc_inv3(H, out->cov)) {
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) out->cov[a][b] *= sigma2;
    } else {
        memset(out->cov, 0, sizeof out->cov);
        out->cov[0][0] = out->cov[1][1] = out->cov[2][2] = 1.0f;
    }
    loc_cov_finish(out->cov);

    if (inliers < LOC_MIN_MATCHED_FRAC * n) out->status = LOC_ST_LOW_OVERLAP;
    else if (!converged) out->status = LOC_ST_NOT_CONVERGED;
    else if (!have_h || loc_condition2(H) < ICP_MIN_COND) out->status = LOC_ST_UNOBSERVABLE;
    else out->status = LOC_ST_OK;
}
