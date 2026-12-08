/* Monte Carlo localisation against a likelihood field.
 *   MCL : 200 particles, odometry prediction, likelihood-field weights,
 *         low-variance resampling when N_eff < N/2.
 *   AMCL: MCL + KLD-sampling particle count (50..400) and random particles
 *         injected near the estimate when the short-term average likelihood
 *         drops below half the long-term one.
 * The estimate is the weighted mean (circular yaw) and its spread. */
#include "loc_internal.h"

#include <string.h>

#define MCL_N            200
#define AMCL_N_MIN       50
#define AMCL_N_MAX       400
#define MCL_BEAMS        60       /* scan points used per particle (evenly subsampled) */
#define MCL_Z_HIT        0.95f
#define MCL_Z_RAND       0.05f
#define MCL_BEAM_WEIGHT  10.0f    /* effective independent beams: tempers the product */
#define MCL_NOISE_XY     0.05f    /* m per update, + 10 % of the distance moved */
/* 2 deg per update lets the particles follow EKF2's heading drift: with the
 * compass off, Drone 8's gyro heading drifted ~0.1 deg/s (25 deg in mcl run 1,
 * 2026-12-08), and MCL tracked it. Do not lower this below the gyro drift. */
#define MCL_NOISE_YAW    0.035f   /* rad (2 deg) per update, + 10 % of the turn */
#define MCL_NOISE_YAW_TURN 0.1f
#define MCL_MAX_SPREAD   0.15f    /* m, accept only below this */
#define MCL_MIN_SCORE    0.30f    /* mean field value at the estimate, 0..1 */
#define KLD_BIN_XY       0.20f
#define KLD_BIN_YAW      0.1745f  /* 10 deg */
#define KLD_EPS          0.05f
#define KLD_Z            2.33f    /* 0.99 quantile */
#define AMCL_ALPHA_SLOW  0.05f
#define AMCL_ALPHA_FAST  0.5f
#define AMCL_INJECT_XY   0.5f
#define AMCL_INJECT_YAW  0.26f    /* 15 deg */

typedef struct { float x, y, yaw, w; } particle_t;

static const loc_map_t *s_map;
static bool s_adaptive;
static particle_t s_p[AMCL_N_MAX], s_tmp[AMCL_N_MAX];
static int s_n;
static uint32_t s_rng = 1;
static float s_w_slow, s_w_fast;
static loc_pose_t s_est;

/* --- random numbers (deterministic: xorshift32) --- */
static float urand(void) {
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5;
    return (float)(s_rng >> 8) * (1.0f / 16777216.0f);
}
static float nrand(void) {   /* Box-Muller */
    float u = fmaxf(urand(), 1e-7f), v = urand();
    return sqrtf(-2.0f * logf(u)) * cosf(6.2831853f * v);
}

void mcl_bind(const loc_map_t *map, bool adaptive) {
    s_map = map;
    s_adaptive = adaptive;
    s_n = 0;
}

int mcl_particle_count(void) { return s_n; }

void mcl_reset(loc_pose_t start, float spread_xy, float spread_yaw, uint32_t seed) {
    s_rng = seed ? seed : 1;
    s_n = s_adaptive ? AMCL_N_MAX : MCL_N;
    for (int i = 0; i < s_n; i++)
        s_p[i] = (particle_t){start.x + spread_xy * nrand(), start.y + spread_xy * nrand(),
                              loc_wrap(start.yaw + spread_yaw * nrand()), 1.0f / (float)s_n};
    s_w_slow = s_w_fast = 0.0f;
    s_est = start;
}

static float field_at(float x, float y) {
    int i = (int)floorf((x - s_map->x0) / s_map->res), j = (int)floorf((y - s_map->y0) / s_map->res);
    if (i < 0 || j < 0 || i >= s_map->w || j >= s_map->h) return 0.0f;
    return (float)s_map->field[(size_t)j * s_map->w + i] * (1.0f / 255.0f);
}

/* Mean log-likelihood of the beams at pose p, and mean raw field value. */
static float beam_loglik(const loc_pt_t *body, const int *idx, int m, particle_t p, float *mean_field) {
    float c = cosf(p.yaw), s = sinf(p.yaw), ll = 0.0f, f = 0.0f;
    for (int k = 0; k < m; k++) {
        const loc_pt_t *b = &body[idx[k]];
        float v = field_at(p.x + c * b->x - s * b->y, p.y + s * b->x + c * b->y);
        f += v;
        ll += logf(MCL_Z_HIT * v + MCL_Z_RAND);
    }
    if (mean_field) *mean_field = f / (float)m;
    return ll / (float)m;
}

static void predict(loc_pose_t d) {
    float trans = hypotf(d.x, d.y), rot = fabsf(d.yaw);
    float sxy = MCL_NOISE_XY + 0.1f * trans, syaw = MCL_NOISE_YAW + MCL_NOISE_YAW_TURN * rot;
    for (int i = 0; i < s_n; i++) {
        loc_pose_t noisy = {d.x + sxy * nrand(), d.y + sxy * nrand(), d.yaw + syaw * nrand()};
        loc_pose_t q = loc_compose((loc_pose_t){s_p[i].x, s_p[i].y, s_p[i].yaw}, noisy);
        s_p[i].x = q.x; s_p[i].y = q.y; s_p[i].yaw = q.yaw;
    }
}

/* KLD bound on the particle count for k occupied bins */
static int kld_limit(int k) {
    if (k <= 1) return AMCL_N_MIN;
    float a = 2.0f / (9.0f * (float)(k - 1));
    float b = 1.0f - a + sqrtf(a) * KLD_Z;
    int n = (int)ceilf((float)(k - 1) / (2.0f * KLD_EPS) * b * b * b);
    return n < AMCL_N_MIN ? AMCL_N_MIN : n > AMCL_N_MAX ? AMCL_N_MAX : n;
}

#define KLD_HASH 1024
static uint32_t s_bins[KLD_HASH];

size_t mcl_static_bytes(void) { return sizeof s_p + sizeof s_tmp + sizeof s_bins + MCL_BEAMS * sizeof(int); }

static bool bin_insert(particle_t p) {   /* true if the bin was new */
    int32_t bx = (int32_t)floorf(p.x / KLD_BIN_XY), by = (int32_t)floorf(p.y / KLD_BIN_XY);
    int32_t bt = (int32_t)floorf((p.yaw + 3.1415927f) / KLD_BIN_YAW);
    uint32_t key = ((uint32_t)(bx & 0x3FF) << 20) | ((uint32_t)(by & 0x3FF) << 10) | (uint32_t)(bt & 0x3FF);
    key += 1;   /* 0 = empty slot */
    uint32_t h = (key * 2654435761u) & (KLD_HASH - 1);
    while (s_bins[h]) {
        if (s_bins[h] == key) return false;
        h = (h + 1) & (KLD_HASH - 1);
    }
    s_bins[h] = key;
    return true;
}

/* Low-variance resampling (fixed count, or KLD-adaptive with random injection) */
static void resample(float inject_frac) {
    int target = s_adaptive ? AMCL_N_MAX : s_n;
    float step = 1.0f / (float)target, r = urand() * step, cum = s_p[0].w;
    int i = 0, out = 0, k = 0;
    if (s_adaptive) memset(s_bins, 0, sizeof s_bins);
    for (int m = 0; m < target; m++) {
        float u = r + (float)m * step;
        while (u > cum && i < s_n - 1) cum += s_p[++i].w;
        particle_t p = s_p[i];
        if (s_adaptive && urand() < inject_frac)
            p = (particle_t){s_est.x + AMCL_INJECT_XY * (2.0f * urand() - 1.0f),
                             s_est.y + AMCL_INJECT_XY * (2.0f * urand() - 1.0f),
                             loc_wrap(s_est.yaw + AMCL_INJECT_YAW * (2.0f * urand() - 1.0f)), 0.0f};
        s_tmp[out++] = p;
        if (s_adaptive) {
            k += bin_insert(p);
            if (out >= kld_limit(k)) break;
        }
    }
    s_n = out;
    for (int m = 0; m < s_n; m++) { s_p[m] = s_tmp[m]; s_p[m].w = 1.0f / (float)s_n; }
}

void mcl_localise(const loc_pt_t *body, int n, loc_pose_t odom_delta, loc_result_t *out) {
    out->iterations = (uint16_t)s_n;
    if (s_n == 0) { out->status = LOC_ST_NO_MAP; return; }
    predict(odom_delta);
    if (n < LOC_MIN_POINTS) { out->pose = s_est; out->status = LOC_ST_TOO_FEW_POINTS; return; }

    static int idx[MCL_BEAMS];
    int m = n < MCL_BEAMS ? n : MCL_BEAMS;
    for (int k = 0; k < m; k++) idx[k] = (int)((long)k * n / m);

    /* Weights: exp(K * mean log-likelihood), normalised with the max subtracted */
    float best = -1e30f, avg_lik = 0.0f;
    for (int i = 0; i < s_n; i++) {
        s_p[i].w = MCL_BEAM_WEIGHT * beam_loglik(body, idx, m, s_p[i], NULL);
        if (s_p[i].w > best) best = s_p[i].w;
        avg_lik += expf(s_p[i].w / MCL_BEAM_WEIGHT);
    }
    avg_lik /= (float)s_n;
    float sum = 0.0f;
    for (int i = 0; i < s_n; i++) { s_p[i].w = expf(s_p[i].w - best); sum += s_p[i].w; }
    float neff_inv = 0.0f;
    for (int i = 0; i < s_n; i++) { s_p[i].w /= sum; neff_inv += s_p[i].w * s_p[i].w; }

    /* Estimate: weighted mean with circular yaw, weighted spread */
    float mx = 0, my = 0, cs = 0, sn = 0;
    for (int i = 0; i < s_n; i++) {
        mx += s_p[i].w * s_p[i].x; my += s_p[i].w * s_p[i].y;
        cs += s_p[i].w * cosf(s_p[i].yaw); sn += s_p[i].w * sinf(s_p[i].yaw);
    }
    s_est = (loc_pose_t){mx, my, atan2f(sn, cs)};
    memset(out->cov, 0, sizeof out->cov);
    for (int i = 0; i < s_n; i++) {
        float d[3] = {s_p[i].x - mx, s_p[i].y - my, loc_wrap(s_p[i].yaw - s_est.yaw)};
        for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) out->cov[a][b] += s_p[i].w * d[a] * d[b];
    }
    float spread = sqrtf(out->cov[0][0] + out->cov[1][1]);
    loc_cov_finish(out->cov);

    float mean_field;
    particle_t at_est = {s_est.x, s_est.y, s_est.yaw, 0};
    beam_loglik(body, idx, m, at_est, &mean_field);
    out->pose = s_est;
    out->score = mean_field;
    out->matched = (uint16_t)(mean_field * (float)n);

    /* AMCL recovery: inject when the short-term likelihood falls behind the long-term */
    float inject = 0.0f;
    if (s_adaptive) {
        s_w_slow = s_w_slow == 0.0f ? avg_lik : s_w_slow + AMCL_ALPHA_SLOW * (avg_lik - s_w_slow);
        s_w_fast = s_w_fast == 0.0f ? avg_lik : s_w_fast + AMCL_ALPHA_FAST * (avg_lik - s_w_fast);
        if (s_w_fast < 0.5f * s_w_slow) inject = fmaxf(0.0f, 1.0f - s_w_fast / s_w_slow);
    }
    if (s_adaptive || 1.0f / neff_inv < 0.5f * (float)s_n) resample(inject);
    out->iterations = (uint16_t)s_n;

    if (spread > MCL_MAX_SPREAD) out->status = LOC_ST_SPREAD;
    else if (mean_field < MCL_MIN_SCORE) out->status = LOC_ST_LOW_OVERLAP;
    else out->status = LOC_ST_OK;
}
