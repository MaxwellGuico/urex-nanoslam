#include "wall_heading.h"

#include <math.h>
#include <string.h>

#define WH_PI 3.14159265358979f
#define DEG(r) ((r) * 180.0f / WH_PI)
#define RAD(d) ((d) * WH_PI / 180.0f)

float wh_wrap180(float a) {
    a = fmodf(a + 90.0f, 180.0f);
    if (a < 0.0f) a += 180.0f;
    return a - 90.0f;
}

static float mod180(float a) {
    a = fmodf(a, 180.0f);
    return a < 0.0f ? a + 180.0f : a;
}

wh_cfg_t wh_default_cfg(void) {
    return (wh_cfg_t){ .cluster_deg = 8.0f, .min_ref_count = 10.0f, .min_ref_share = 0.2f, .ref_sep_deg = 20.0f,
                       .assoc_deg = 6.0f, .clip_deg = 3.0f, .k = 0.01f, .ki = 0.0002f, .rate_max_dps = 0.3f,
                       .stale_s = 2.0f, .decay_tau_s = 5.0f };
}

/* --- segment --------------------------------------------------------------- */

/* Column range (m) as scan.c, or < 0 if the column has no consistent return. */
static float column_range(const int16_t d[64], const uint8_t st[64], int col) {
    int h[4], n = 0;
    for (int row = 2; row < 6; row++) {
        int z = row * 8 + col;
        if ((st[z] == 5 || st[z] == 9) && d[z] >= WH_MIN_MM && d[z] <= WH_MAX_MM) h[n++] = d[z];
    }
    if (n < 2) return -1.0f;
    for (int i = 1; i < n; i++)                       /* insertion sort, n <= 4 */
        for (int j = i; j > 0 && h[j] < h[j - 1]; j--) { int t = h[j]; h[j] = h[j - 1]; h[j - 1] = t; }
    if (h[n - 1] - h[0] > WH_ROW_SPREAD_MM) return -1.0f;
    float mm = (n & 1) ? (float)h[n / 2] : 0.5f * (float)(h[n / 2] + h[n / 2 - 1]);
    return mm / 1000.0f;
}

bool wh_segment(const int16_t dist_mm[64], const uint8_t status[64], float sensor_yaw_deg, wh_segment_t *out) {
    float px[8], py[8];
    int n = 0;
    for (int col = 0; col < 8; col++) {
        float r = column_range(dist_mm, status, col);
        if (r < 0.0f) continue;
        float a = WH_PI / 8.0f - WH_PI / 64.0f - (float)col * WH_PI / 32.0f;   /* col 0 most clockwise */
        px[n] = r + WH_LENS_M;
        py[n] = r * tanf(a);
        n++;
    }
    if (n < WH_MIN_COLS) return false;
    /* largest subset within WH_INLIER_M of a line through two points (first best kept) */
    uint8_t best = 0;
    int best_n = 0;
    for (int i = 0; i < n; i++)
        for (int j = i + 1; j < n; j++) {
            float dx = px[j] - px[i], dy = py[j] - py[i], l = sqrtf(dx * dx + dy * dy);
            if (l < 0.05f) continue;
            float nx = -dy / l, ny = dx / l;
            uint8_t m = 0;
            int k = 0;
            for (int q = 0; q < n; q++)
                if (fabsf((px[q] - px[i]) * nx + (py[q] - py[i]) * ny) < WH_INLIER_M) { m |= (uint8_t)(1u << q); k++; }
            if (k > best_n) { best_n = k; best = m; }
        }
    if (best_n < WH_MIN_COLS) return false;
    float mx = 0, my = 0;
    for (int q = 0; q < n; q++) if (best & (1u << q)) { mx += px[q]; my += py[q]; }
    mx /= (float)best_n; my /= (float)best_n;
    float a = 0, b = 0, c = 0;
    for (int q = 0; q < n; q++) if (best & (1u << q)) {
        float dx = px[q] - mx, dy = py[q] - my;
        a += dx * dx; b += dx * dy; c += dy * dy;
    }
    float h = 0.5f * (a - c), root = sqrtf(h * h + b * b), mean = 0.5f * (a + c);
    float lmin = mean - root;
    if (lmin < 0.0f) lmin = 0.0f;
    if (sqrtf(lmin / (float)best_n) > WH_MAX_RMS_M) return false;
    float th = 0.5f * atan2f(2.0f * b, a - c);        /* major axis direction */
    float ux = cosf(th), uy = sinf(th), lo = 1e9f, hi = -1e9f;
    for (int q = 0; q < n; q++) if (best & (1u << q)) {
        float s = (px[q] - mx) * ux + (py[q] - my) * uy;
        if (s < lo) lo = s;
        if (s > hi) hi = s;
    }
    if (hi - lo < WH_MIN_SPAN_M) return false;
    out->dir_deg = mod180(sensor_yaw_deg + DEG(th));
    out->span_m = hi - lo;
    out->dist_m = mx;
    out->cols = best_n;
    return true;
}

/* --- filter ---------------------------------------------------------------- */

void wh_init(wh_t *w, const wh_cfg_t *c) {
    memset(w, 0, sizeof *w);
    w->cfg = *c;
}

static float cluster_mean(const wh_t *w, int k) { return mod180(0.5f * DEG(atan2f(w->cl_s[k], w->cl_c[k]))); }

void wh_seed_add(wh_t *w, float dir_deg) {
    float dm = mod180(dir_deg), s = sinf(RAD(2.0f * dm)), c = cosf(RAD(2.0f * dm));
    for (int k = 0; k < w->ncl; k++)
        if (fabsf(wh_wrap180(dm - cluster_mean(w, k))) < w->cfg.cluster_deg) {
            w->cl_s[k] += s; w->cl_c[k] += c; w->cl_n[k]++;
            return;
        }
    if (w->ncl >= WH_MAX_CLUSTERS) return;
    w->cl_s[w->ncl] = s; w->cl_c[w->ncl] = c; w->cl_n[w->ncl] = 1;
    w->ncl++;
}

int wh_seed_finish(wh_t *w) {
    int order[WH_MAX_CLUSTERS];
    for (int k = 0; k < w->ncl; k++) order[k] = k;
    for (int i = 1; i < w->ncl; i++)                  /* stable sort by count, largest first */
        for (int j = i; j > 0 && w->cl_n[order[j]] > w->cl_n[order[j - 1]]; j--) {
            int t = order[j]; order[j] = order[j - 1]; order[j - 1] = t;
        }
    w->nref = 0;
    float top = w->ncl ? (float)w->cl_n[order[0]] : 0.0f;
    float need = fmaxf(w->cfg.min_ref_count, w->cfg.min_ref_share * top);
    for (int i = 0; i < w->ncl && w->nref < WH_MAX_REFS; i++) {
        int k = order[i];
        if ((float)w->cl_n[k] < need) continue;
        float mu = cluster_mean(w, k);
        bool apart = true;
        for (int r = 0; r < w->nref; r++)
            if (fabsf(wh_wrap180(mu - w->ref_deg[r])) < w->cfg.ref_sep_deg) apart = false;
        if (!apart) continue;
        w->ref_deg[w->nref] = mu;
        w->ref_n[w->nref] = w->cl_n[k];
        w->nref++;
    }
    return w->nref;
}

void wh_advance(wh_t *w, double t_s) {
    if (!w->started) {
        w->started = true;
        w->t_last = w->t_last_match = t_s;
        return;
    }
    double dt = t_s - w->t_last;
    if (dt <= 0.0) return;
    if (t_s - w->t_last_match > w->cfg.stale_s) w->rate_dps *= expf(-(float)dt / w->cfg.decay_tau_s);
    w->corr_deg += w->rate_dps * (float)dt;
    w->t_last = t_s;
}

bool wh_observe(wh_t *w, double t_s, float dir_deg, float *innov_deg) {
    if (innov_deg) *innov_deg = 0.0f;
    if (w->nref == 0) return false;
    wh_advance(w, t_s);
    w->seen++;
    float dm = mod180(dir_deg + w->corr_deg), innov = 0.0f, best = 1e9f;
    for (int r = 0; r < w->nref; r++) {
        float e = wh_wrap180(w->ref_deg[r] - dm);
        if (fabsf(e) < best) { best = fabsf(e); innov = e; }
    }
    if (best > w->cfg.assoc_deg) return false;
    if (innov_deg) *innov_deg = innov;
    float ci = fminf(fmaxf(innov, -w->cfg.clip_deg), w->cfg.clip_deg);
    w->corr_deg += w->cfg.k * ci;
    w->rate_dps = fminf(fmaxf(w->rate_dps + w->cfg.ki * ci, -w->cfg.rate_max_dps), w->cfg.rate_max_dps);
    w->t_last_match = t_s;
    w->any_match = true;
    w->matched++;
    return true;
}

bool wh_should_send(const wh_t *w, double t_s) {
    return w->nref > 0 && w->any_match && t_s - w->t_last_match <= w->cfg.stale_s;
}
