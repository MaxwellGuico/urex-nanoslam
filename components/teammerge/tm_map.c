/*
 * Merged occupancy grid, drawn from every stored keyframe at its current
 * placement. Cell size and area come from config/map_config.h.
 *
 * Same rules as laptop/mapping/make_occupancy_grid.py, simplified for the drone:
 *   1. each keyframe: free space along its hit beams (first frame only, so
 *      five near-identical frames do not count five times), then +hit at
 *      every beam end (all frames);
 *   2. then every "no target" beam clears free space out to
 *      MAP_CLEAR_RANGE_M, stopping before the first wall cell.
 */

#include "tm_internal.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "map_config.h"
#include "nanoslam_port.h"

#define LO_SCALE 10.0f /* int8 cell = log-odds x 10 */

static int8_t lo_to_cell(float lo) { return (int8_t)lrintf(lo * LO_SCALE); }

int tm_map_cell_state(int8_t v) {
    const float occ = logf(MAP_OCCUPIED_P / (1.0f - MAP_OCCUPIED_P)) * LO_SCALE;
    const float fre = logf(MAP_FREE_P / (1.0f - MAP_FREE_P)) * LO_SCALE;
    if ((float)v > occ) return 1;
    if ((float)v < fre) return 0;
    return -1;
}

const int8_t *tm_map(const tm_ctx_t *tm, int *cells_n, int *cells_e) {
    if (cells_n) *cells_n = tm->map_n;
    if (cells_e) *cells_e = tm->map_e;
    return tm->map;
}

static inline void cell_of(float n, float e, int *i, int *j) {
    *i = (int)floorf((n - MAP_ORIGIN_N_M) / MAP_RES_M);
    *j = (int)floorf((e - MAP_ORIGIN_E_M) / MAP_RES_M);
}

static inline void add(int8_t *cell, int delta, int clamp) {
    int v = *cell + delta;
    if (v > clamp) v = clamp;
    if (v < -clamp) v = -clamp;
    *cell = (int8_t)v;
}

/* Walk the cells from (i0, j0) to (i1, j1). mode 0: miss on every cell but
 * the last; mode 1: miss on every cell, stopping before the first wall. */
static void trace(tm_ctx_t *tm, int i0, int j0, int i1, int j1, int mode, int miss, int clamp) {
    const int N = tm->map_n, E = tm->map_e;
    int di = abs(i1 - i0), dj = -abs(j1 - j0);
    int si = i0 < i1 ? 1 : -1, sj = j0 < j1 ? 1 : -1;
    int err = di + dj;
    int i = i0, j = j0;
    for (int guard = 0; guard < 100000; guard++) {
        const bool last = (i == i1 && j == j1);
        if (mode == 0 && last) break;
        if (i >= 0 && i < N && j >= 0 && j < E) {
            int8_t *c = &tm->map[i * E + j];
            if (mode == 1 && tm_map_cell_state(*c) == 1) break;
            add(c, miss, clamp);
        }
        if (last) break;
        int e2 = 2 * err;
        if (e2 >= dj) { err += dj; i += si; }
        if (e2 <= di) { err += di; j += sj; }
    }
}

/* One frame of keyframe (drone, k) alone, with only the wanted columns:
 * hits (SCAN_MIN..MAX_VALID) or no-target beams moved to the clear range */
static void frame_only(const scan_t *src, int f, bool clear, scan_t *out) {
    memcpy(out, src, sizeof(scan_t));
    for (int g = 0; g < SCAN_NUM_FRAMES; g++) {
        for (int d = 0; d < SCAN_NUM_DIRS; d++) {
            for (int c = 0; c < SCAN_NUM_COLS; c++) {
                int16_t v = src->frames[g].dists[d][c];
                int16_t o = -1;
                if (g == f) {
                    if (!clear && v >= SCAN_MIN_VALID_MM && v <= SCAN_MAX_VALID_MM) o = v;
                    if (clear && v == SCAN_NO_TARGET) o = (int16_t)lrintf(MAP_CLEAR_RANGE_M * 1000.0f);
                }
                out->frames[g].dists[d][c] = o;
            }
        }
    }
}

static void draw_keyframe(tm_ctx_t *tm, int drone, int k, bool clear_pass) {
    const int hit = lo_to_cell(MAP_HIT_LOGODDS), miss = lo_to_cell(MAP_MISS_LOGODDS);
    const int clamp = lo_to_cell(MAP_CLAMP_LOGODDS);
    scan_t *rot = &tm->work->rot, *one = &tm->work->one;
    tm_pose_t w;
    float c[3];
    tm_placed_pose(tm, (uint8_t)drone, k, &w);
    tm_get_c(tm, drone, k, c);
    tm_rotate_frames(&tm->kf[drone][k].scan, c[2], rot);
    icp_points_t *pts = (icp_points_t *)tm->work->p;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        frame_only(rot, f, clear_pass, one);
        scan_extract_points(one, w.x, w.y, w.yaw, pts);
        if (pts->num == 0) continue;
        int i0, j0;
        cell_of(w.x + rot->frames[f].dx, w.y + rot->frames[f].dy, &i0, &j0);
        for (size_t p = 0; p < pts->num; p++) {
            int i1, j1;
            cell_of(pts->items[p].x, pts->items[p].y, &i1, &j1);
            if (clear_pass) {
                trace(tm, i0, j0, i1, j1, 1, miss, clamp);
            } else if (f == 0) {
                trace(tm, i0, j0, i1, j1, 0, miss, clamp);
            }
        }
        if (clear_pass) continue;
        /* hits after this frame's free space, so a keyframe never erases its
         * own walls */
        for (size_t p = 0; p < pts->num; p++) {
            int i1, j1;
            cell_of(pts->items[p].x, pts->items[p].y, &i1, &j1);
            if (i1 >= 0 && i1 < tm->map_n && j1 >= 0 && j1 < tm->map_e)
                add(&tm->map[i1 * tm->map_e + j1], hit, clamp);
        }
    }
}

bool tm_map_render(tm_ctx_t *tm) {
    if (tm->map == NULL) {
        tm->map_n = MAP_CELLS_N;
        tm->map_e = MAP_CELLS_E;
        if (tm->map_n <= 0 || tm->map_e <= 0) return false;
        tm->map = (int8_t *)ns_large_calloc((size_t)tm->map_n * (size_t)tm->map_e, 1);
        if (tm->map == NULL) return false;
    }
    memset(tm->map, 0, (size_t)tm->map_n * (size_t)tm->map_e);
    for (int pass = 0; pass < 2; pass++) {
        for (int d = 0; d < TM_MAX_DRONES; d++) {
            for (int k = 0; k < tm->n_kf[d]; k++) {
                draw_keyframe(tm, d, k, pass == 1);
                if ((k & 15) == 15) NS_YIELD();
            }
        }
    }
    return true;
}
