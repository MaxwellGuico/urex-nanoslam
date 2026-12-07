/* 2D NDT (Biber & Strasser 2003): four overlapping grids of Gaussians, scan
 * aligned by Gauss-Newton on the Gaussian score. Port of ndt_register() in
 * laptop/localisation/localise_offline.py. */
#include "loc_internal.h"
#include "map_loader.h"

#define NDT_INLIER_M2   9.21f   /* Mahalanobis^2, 99 % in 2D */
#define NDT_MIN_COND    0.1f    /* translational Hessian condition */

static const loc_map_t *s_map;

void ndt_bind(const loc_map_t *map) { s_map = map; }

/* Up to 4 cells (one per shifted grid) containing p; returns how many. */
static int lookup(float x, float y, const float *cells[4]) {
    int found = 0;
    for (int k = 0; k < 4; k++) {
        float ox = s_map->x0 + LOC_NDT_SHIFT[k][0] * s_map->res;
        float oy = s_map->y0 + LOC_NDT_SHIFT[k][1] * s_map->res;
        int i = (int)floorf((x - ox) / s_map->res), j = (int)floorf((y - oy) / s_map->res);
        if (i < 0 || j < 0 || i >= s_map->w || j >= s_map->h) continue;
        int16_t idx = s_map->grids[(size_t)k * s_map->w * s_map->h + (size_t)j * s_map->w + i];
        if (idx >= 0) cells[found++] = s_map->cells + 5 * idx;
    }
    return found;
}

static float mahal2(const float *c, float qx, float qy) {
    return qx * (c[2] * qx + c[3] * qy) + qy * (c[3] * qx + c[4] * qy);
}

void ndt_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_result_t *out) {
    if (n < LOC_MIN_POINTS) { out->status = LOC_ST_TOO_FEW_POINTS; return; }
    loc_pose_t pose = guess;
    float H[3][3] = {{0}};
    bool converged = false, have_h = false;
    int it;
    for (it = 0; it < LOC_GN_ITERATIONS; it++) {
        float c = cosf(pose.yaw), s = sinf(pose.yaw);
        float g[3] = {0};
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) H[a][b] = 0.0f;
        int matched = 0;
        for (int p = 0; p < n; p++) {
            float bx = body[p].x, by = body[p].y;
            float wx = pose.x + c * bx - s * by, wy = pose.y + s * bx + c * by;
            const float *cells[4];
            int nc = lookup(wx, wy, cells);
            if (!nc) continue;
            matched++;
            /* d(world)/d(x, y, yaw) = [[1, 0, jx], [0, 1, jy]] */
            float jx = -s * bx - c * by, jy = c * bx - s * by;
            for (int q = 0; q < nc; q++) {
                const float *m = cells[q];
                float qx = wx - m[0], qy = wy - m[1];
                float w = expf(-0.5f * mahal2(m, qx, qy));
                if (w < 1e-6f) continue;
                float ixx = m[2], ixy = m[3], iyy = m[4];
                /* J^T I rows */
                float r0x = ixx, r0y = ixy;                              /* column x */
                float r1x = ixy, r1y = iyy;                              /* column y */
                float r2x = jx * ixx + jy * ixy, r2y = jx * ixy + jy * iyy; /* column yaw */
                float Jc[3][2] = {{1, 0}, {0, 1}, {jx, jy}};
                float JtI[3][2] = {{r0x, r0y}, {r1x, r1y}, {r2x, r2y}};
                for (int a = 0; a < 3; a++) {
                    for (int b = 0; b < 3; b++)
                        H[a][b] += w * (JtI[a][0] * Jc[b][0] + JtI[a][1] * Jc[b][1]);
                    g[a] += w * (JtI[a][0] * qx + JtI[a][1] * qy);
                }
            }
        }
        out->matched = (uint16_t)matched;
        if (matched < 3) { have_h = false; break; }
        have_h = true;
        float Hr[3][3];
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) Hr[a][b] = H[a][b] + (a == b ? 1e-6f : 0.0f);
        float delta[3], ng[3] = {-g[0], -g[1], -g[2]};
        if (!loc_solve3(Hr, ng, delta)) break;
        if (loc_gn_step(&pose, delta)) { converged = true; it++; break; }
    }
    out->iterations = (uint16_t)it;

    /* Inliers at the final pose: within ~3 sigma of some cell */
    float c = cosf(pose.yaw), s = sinf(pose.yaw);
    int inliers = 0;
    for (int p = 0; p < n; p++) {
        float wx = pose.x + c * body[p].x - s * body[p].y, wy = pose.y + s * body[p].x + c * body[p].y;
        const float *cells[4];
        int nc = lookup(wx, wy, cells);
        for (int q = 0; q < nc; q++)
            if (mahal2(cells[q], wx - cells[q][0], wy - cells[q][1]) < NDT_INLIER_M2) { inliers++; break; }
    }
    out->pose = pose;
    out->matched = (uint16_t)inliers;
    out->score = (float)inliers / (float)n;
    if (have_h && loc_inv3(H, out->cov)) {
        /* H is an information matrix over all points; scale by 1/score so poor overlap is less trusted */
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) out->cov[a][b] /= fmaxf(out->score, 0.05f);
    } else {
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) out->cov[a][b] = a == b ? 1.0f : 0.0f;
    }
    loc_cov_finish(out->cov);

    if (inliers < LOC_MIN_MATCHED_FRAC * n) out->status = LOC_ST_LOW_OVERLAP;
    else if (!converged) out->status = LOC_ST_NOT_CONVERGED;
    else if (!have_h || loc_condition2(H) < NDT_MIN_COND) out->status = LOC_ST_UNOBSERVABLE;
    else out->status = LOC_ST_OK;
}
