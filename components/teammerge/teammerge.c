/*
 * Three-drone map merge: keyframe store, scan matching between drones and the
 * per-teammate correction solve. See include/teammerge.h.
 */

#include "tm_internal.h"

#include <math.h>
#include <string.h>

#include "icp_line.h"
#include "nanoslam_port.h"

static const char *TAG __attribute__((unused)) = "teammerge";

#ifdef ICP_LINE_COUNT_OPS
extern long long icp_line_distance_checks; /* global in icp_line.c, never reset */
#define CHECKS_NOW() icp_line_distance_checks
#else
#define CHECKS_NOW() 0LL
#endif

#define TM_PI 3.14159265358979323846f
#define DEG2RAD(d) ((float)(d) * TM_PI / 180.0f)

/* ---- small maths ------------------------------------------------------------ */

static float wrap(float a) {
    while (a > TM_PI) a -= 2.0f * TM_PI;
    while (a < -TM_PI) a += 2.0f * TM_PI;
    return a;
}

/* a (+) b */
static tm_pose_t compose(const float a[3], const tm_pose_t *b) {
    float c = cosf(a[2]), s = sinf(a[2]);
    tm_pose_t o = {a[0] + c * b->x - s * b->y, a[1] + s * b->x + c * b->y, wrap(a[2] + b->yaw)};
    return o;
}

/* a^-1 (+) b */
static void between(const tm_pose_t *a, const tm_pose_t *b, float z[3]) {
    float c = cosf(a->yaw), s = sinf(a->yaw);
    float dx = b->x - a->x, dy = b->y - a->y;
    z[0] = c * dx + s * dy;
    z[1] = -s * dx + c * dy;
    z[2] = wrap(b->yaw - a->yaw);
}

static void m3_mul(const float A[9], const float B[9], float C[9]) {
    float T[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            T[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j];
    memcpy(C, T, sizeof(T));
}

/* C = A B^T */
static void m3_mul_bt(const float A[9], const float B[9], float C[9]) {
    float T[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            T[3 * i + j] = A[3 * i] * B[3 * j] + A[3 * i + 1] * B[3 * j + 1] + A[3 * i + 2] * B[3 * j + 2];
    memcpy(C, T, sizeof(T));
}

static bool m3_inv(const float A[9], float B[9]) {
    float c00 = A[4] * A[8] - A[5] * A[7];
    float c01 = A[5] * A[6] - A[3] * A[8];
    float c02 = A[3] * A[7] - A[4] * A[6];
    float det = A[0] * c00 + A[1] * c01 + A[2] * c02;
    if (!(fabsf(det) > 1e-30f)) return false;
    float id = 1.0f / det;
    B[0] = c00 * id;
    B[1] = (A[2] * A[7] - A[1] * A[8]) * id;
    B[2] = (A[1] * A[5] - A[2] * A[4]) * id;
    B[3] = c01 * id;
    B[4] = (A[0] * A[8] - A[2] * A[6]) * id;
    B[5] = (A[2] * A[3] - A[0] * A[5]) * id;
    B[6] = c02 * id;
    B[7] = (A[1] * A[6] - A[0] * A[7]) * id;
    B[8] = (A[0] * A[4] - A[1] * A[3]) * id;
    return true;
}

static void m3_sym(float A[9]) {
    float a = 0.5f * (A[1] + A[3]), b = 0.5f * (A[2] + A[6]), c = 0.5f * (A[5] + A[7]);
    A[1] = A[3] = a;
    A[2] = A[6] = b;
    A[5] = A[7] = c;
}

/* J diag(sxy2, sxy2, syaw2) J^T, J = [[1,0,ay],[0,1,-ax],[0,0,1]]: a random
 * translation plus a rotation about a point (a = point - correction origin) */
static void lever_cov(float ax, float ay, float sxy2, float syaw2, float Q[9]) {
    Q[0] = sxy2 + ay * ay * syaw2;
    Q[1] = -ax * ay * syaw2;
    Q[2] = ay * syaw2;
    Q[3] = Q[1];
    Q[4] = sxy2 + ax * ax * syaw2;
    Q[5] = -ax * syaw2;
    Q[6] = Q[2];
    Q[7] = Q[5];
    Q[8] = syaw2;
}

/* d placed / d correction at correction c, for a keyframe at q */
static void placed_jacobian(const float c[3], const tm_pose_t *q, float H[9]) {
    float cs = cosf(c[2]), sn = sinf(c[2]);
    H[0] = 1; H[1] = 0; H[2] = -sn * q->x - cs * q->y;
    H[3] = 0; H[4] = 1; H[5] = cs * q->x - sn * q->y;
    H[6] = 0; H[7] = 0; H[8] = 1;
}

static void match_noise(float R[9]) {
    memset(R, 0, 9 * sizeof(float));
    R[0] = R[4] = TM_MATCH_SIGMA_XY_M * TM_MATCH_SIGMA_XY_M;
    R[8] = DEG2RAD(TM_MATCH_SIGMA_YAW_DEG) * DEG2RAD(TM_MATCH_SIGMA_YAW_DEG);
}

/* ---- context ---------------------------------------------------------------- */

tm_options_t tm_default_options(void) {
    tm_options_t o = {.match = true, .smooth = true, .match_own_new = true};
    return o;
}

tm_ctx_t *tm_create(uint8_t self, const tm_options_t *options) {
    if (self >= TM_MAX_DRONES) return NULL;
    tm_ctx_t *tm = (tm_ctx_t *)ns_large_calloc(1, sizeof(tm_ctx_t));
    if (tm == NULL) return NULL;
    tm->self = self;
    tm->opt = options ? *options : tm_default_options();
    tm->work = (tm_work_t *)ns_large_calloc(1, sizeof(tm_work_t));
    if (tm->work == NULL) goto fail;
    for (int d = 0; d < TM_MAX_DRONES; d++) {
        tm->kf[d] = (tm_kf_t *)ns_large_calloc(TM_MAX_KEYFRAMES, sizeof(tm_kf_t));
        if (tm->kf[d] == NULL) goto fail;
        if (d == self) continue;
        tm_chain_t *ch = &tm->chain[d];
        ch->node = (tm_node_t *)ns_large_calloc(TM_MAX_KEYFRAMES, sizeof(tm_node_t));
        ch->first_match = (int16_t *)ns_large_calloc(TM_MAX_KEYFRAMES, sizeof(int16_t));
        ch->match = (tm_match_t *)ns_large_calloc(TM_MAX_MATCHES, sizeof(tm_match_t));
        if (!ch->node || !ch->first_match || !ch->match) goto fail;
    }
    return tm;
fail:
    tm_destroy(tm);
    return NULL;
}

void tm_destroy(tm_ctx_t *tm) {
    if (tm == NULL) return;
    for (int d = 0; d < TM_MAX_DRONES; d++) {
        if (tm->kf[d]) ns_large_free(tm->kf[d]);
        if (tm->chain[d].node) ns_large_free(tm->chain[d].node);
        if (tm->chain[d].first_match) ns_large_free(tm->chain[d].first_match);
        if (tm->chain[d].match) ns_large_free(tm->chain[d].match);
    }
    if (tm->map) ns_large_free(tm->map);
    if (tm->work) ns_large_free(tm->work);
    ns_large_free(tm);
}

uint8_t tm_self(const tm_ctx_t *tm) { return tm->self; }

int tm_keyframe_count(const tm_ctx_t *tm, uint8_t drone) {
    return drone < TM_MAX_DRONES ? tm->n_kf[drone] : 0;
}

const tm_stats_t *tm_get_stats(const tm_ctx_t *tm) { return &tm->stats; }

void tm_get_c(const tm_ctx_t *tm, int drone, int k, float c[3]) {
    if (drone == tm->self || !tm->opt.match) {
        c[0] = c[1] = c[2] = 0.0f;
    } else if (tm->opt.smooth) {
        memcpy(c, tm->chain[drone].node[k].c, 3 * sizeof(float));
    } else {
        memcpy(c, tm->kf[drone][k].c_arrival, 3 * sizeof(float));
    }
}

bool tm_placed_pose(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *out) {
    if (drone >= TM_MAX_DRONES || k < 0 || k >= tm->n_kf[drone]) return false;
    float c[3];
    tm_get_c(tm, drone, k, c);
    *out = compose(c, &tm->kf[drone][k].pose);
    return true;
}

bool tm_correction(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *corr, float sigma[3]) {
    if (drone >= TM_MAX_DRONES || drone == tm->self || k < 0 || k >= tm->n_kf[drone]) return false;
    const tm_node_t *nd = &tm->chain[drone].node[k];
    float c[3];
    tm_get_c(tm, drone, k, c);
    corr->x = c[0];
    corr->y = c[1];
    corr->yaw = c[2];
    if (sigma) {
        /* position sigma at the keyframe, not at the map origin */
        float H[9], HP[9], S[9];
        placed_jacobian(nd->c, &tm->kf[drone][k].pose, H);
        m3_mul(H, nd->P, HP);
        m3_mul_bt(HP, H, S);
        sigma[0] = sqrtf(fmaxf(S[0], 0.0f));
        sigma[1] = sqrtf(fmaxf(S[4], 0.0f));
        sigma[2] = sqrtf(fmaxf(S[8], 0.0f));
    }
    return true;
}

void tm_rotate_frames(const scan_t *in, float yaw, scan_t *out) {
    if (out != in) memcpy(out, in, sizeof(scan_t));
    float c = cosf(yaw), s = sinf(yaw);
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        float dx = in->frames[f].dx, dy = in->frames[f].dy;
        out->frames[f].dx = c * dx - s * dy;
        out->frames[f].dy = s * dx + c * dy;
    }
}

bool tm_placed_points(const tm_ctx_t *tm, uint8_t drone, int k, icp_points_t *points) {
    tm_pose_t w;
    if (!tm_placed_pose(tm, drone, k, &w)) return false;
    float c[3];
    tm_get_c(tm, drone, k, c);
    tm_rotate_frames(&tm->kf[drone][k].scan, c[2], &tm->work->rot);
    scan_extract_points(&tm->work->rot, w.x, w.y, w.yaw, points);
    return true;
}

/* ---- the per-teammate chain ------------------------------------------------- */

static void start_cov(const tm_pose_t *q0, float P[9]) {
    /* The measured start heading turns the teammate's frame about its start */
    float sxy = TM_START_SIGMA_XY_M, syaw = DEG2RAD(TM_START_SIGMA_YAW_DEG);
    lever_cov(q0->x, q0->y, sxy * sxy, syaw * syaw, P);
}

static void process_cov(const tm_kf_t *a, const tm_kf_t *b, const float c_prev[3], float Q[9]) {
    float travel = hypotf(b->pose.x - a->pose.x, b->pose.y - a->pose.y);
    float dt = fmaxf(b->t_s - a->t_s, 0.0f);
    float sxy2 = TM_DRIFT_XY_PER_SQRT_M * TM_DRIFT_XY_PER_SQRT_M * travel +
                 TM_DRIFT_XY_PER_SQRT_S * TM_DRIFT_XY_PER_SQRT_S * dt;
    float ym = DEG2RAD(TM_DRIFT_YAW_DEG_PER_SQRT_M), ys = DEG2RAD(TM_DRIFT_YAW_DEG_PER_SQRT_S);
    float syaw2 = ym * ym * travel + ys * ys * dt + 1e-12f;
    /* the teammate's frame turns about where the teammate is */
    tm_pose_t p = compose(c_prev, &a->pose);
    lever_cov(p.x - c_prev[0], p.y - c_prev[1], sxy2 + 1e-10f, syaw2, Q);
}

/* Kalman update of (x, P) with one match, linearised at c_lin. Returns the
 * squared Mahalanobis distance before down-weighting. */
static float update_one(float x[3], float P[9], const float c_lin[3], const tm_pose_t *q,
                        const tm_pose_t *measured) {
    float H[9], R[9], HP[9], S[9], Si[9], y[3];
    placed_jacobian(c_lin, q, H);
    tm_pose_t h0 = compose(c_lin, q);
    float dx[3] = {x[0] - c_lin[0], x[1] - c_lin[1], x[2] - c_lin[2]};
    float Hdx[3];
    for (int i = 0; i < 3; i++) Hdx[i] = H[3 * i] * dx[0] + H[3 * i + 1] * dx[1] + H[3 * i + 2] * dx[2];
    y[0] = measured->x - h0.x - Hdx[0];
    y[1] = measured->y - h0.y - Hdx[1];
    y[2] = wrap(measured->yaw - h0.yaw) - Hdx[2];
    match_noise(R);
    m3_mul(H, P, HP);
    m3_mul_bt(HP, H, S);
    for (int i = 0; i < 9; i++) S[i] += R[i];
    if (!m3_inv(S, Si)) return INFINITY;
    float d2 = 0;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) d2 += y[i] * Si[3 * i + j] * y[j];
    if (d2 > TM_HUBER_CHI2) {
        float scale = d2 / TM_HUBER_CHI2;
        m3_mul_bt(HP, H, S);
        for (int i = 0; i < 9; i++) S[i] += R[i] * scale;
        if (!m3_inv(S, Si)) return INFINITY;
    }
    /* K = P H^T S^-1 = (HP)^T Si */
    float K[9];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            K[3 * i + j] = HP[i] * Si[j] + HP[3 + i] * Si[3 + j] + HP[6 + i] * Si[6 + j];
    for (int i = 0; i < 3; i++) x[i] += K[3 * i] * y[0] + K[3 * i + 1] * y[1] + K[3 * i + 2] * y[2];
    /* P -= K H P */
    float KHP[9];
    m3_mul(K, HP, KHP);
    for (int i = 0; i < 9; i++) P[i] -= KHP[i];
    m3_sym(P);
    return d2;
}

static tm_pose_t match_world(const tm_ctx_t *tm, const tm_match_t *m) {
    const tm_pose_t *o = &tm->kf[tm->self][m->own].pose;
    float oc[3] = {o->x, o->y, o->yaw};
    tm_pose_t z = {m->z[0], m->z[1], m->z[2]};
    return compose(oc, &z);
}

/* Forward Kalman filter + RTS smoother over all of a teammate's keyframes */
static void chain_solve(tm_ctx_t *tm, int j) {
    uint64_t t0 = NS_NOW_US();
    tm_chain_t *ch = &tm->chain[j];
    const tm_kf_t *kf = tm->kf[j];
    const int n = tm->n_kf[j];
    if (n == 0) return;
    for (int it = 0; it < TM_SOLVE_ITERS; it++) {
        float x[3] = {0, 0, 0}, P[9];
        start_cov(&kf[0].pose, P);
        for (int k = 0; k < n; k++) {
            tm_node_t *nd = &ch->node[k];
            if (k > 0) {
                float Q[9];
                process_cov(&kf[k - 1], &kf[k], ch->node[k - 1].c, Q);
                for (int i = 0; i < 9; i++) P[i] += Q[i];
            }
            memcpy(nd->Pp, P, sizeof(P));
            for (int m = ch->first_match[k]; m >= 0; m = ch->match[m].next) {
                tm_pose_t w = match_world(tm, &ch->match[m]);
                update_one(x, P, nd->c, &kf[k].pose, &w);
            }
            memcpy(nd->xf, x, sizeof(x));
            memcpy(nd->Pf, P, sizeof(P));
        }
        /* backward */
        tm_node_t *last = &ch->node[n - 1];
        memcpy(last->c, last->xf, sizeof(last->c));
        memcpy(last->P, last->Pf, sizeof(last->P));
        for (int k = n - 2; k >= 0; k--) {
            tm_node_t *nd = &ch->node[k], *nx = &ch->node[k + 1];
            float Ppi[9], C[9];
            if (!m3_inv(nx->Pp, Ppi)) {
                memcpy(nd->c, nd->xf, sizeof(nd->c));
                memcpy(nd->P, nd->Pf, sizeof(nd->P));
                continue;
            }
            m3_mul(nd->Pf, Ppi, C);
            /* x_{k+1|k} = xf[k] (random walk) */
            float d[3] = {nx->c[0] - nd->xf[0], nx->c[1] - nd->xf[1], nx->c[2] - nd->xf[2]};
            for (int i = 0; i < 3; i++)
                nd->c[i] = nd->xf[i] + C[3 * i] * d[0] + C[3 * i + 1] * d[1] + C[3 * i + 2] * d[2];
            float D[9], CD[9], CDC[9];
            for (int i = 0; i < 9; i++) D[i] = nx->P[i] - nx->Pp[i];
            m3_mul(C, D, CD);
            m3_mul_bt(CD, C, CDC);
            for (int i = 0; i < 9; i++) nd->P[i] = nd->Pf[i] + CDC[i];
            m3_sym(nd->P);
        }
    }
    tm->stats.solves++;
    tm->stats.solve_us += NS_NOW_US() - t0;
}

/* New last keyframe without a match: extend the chain by one prediction step
 * (what a full solve would give for it) */
static void chain_extend(tm_ctx_t *tm, int j) {
    tm_chain_t *ch = &tm->chain[j];
    const int k = tm->n_kf[j] - 1;
    tm_node_t *nd = &ch->node[k];
    ch->first_match[k] = -1;
    if (k == 0) {
        memset(nd->c, 0, sizeof(nd->c));
        start_cov(&tm->kf[j][0].pose, nd->P);
    } else {
        const tm_node_t *pv = &ch->node[k - 1];
        float Q[9];
        process_cov(&tm->kf[j][k - 1], &tm->kf[j][k], pv->c, Q);
        memcpy(nd->c, pv->c, sizeof(nd->c));
        for (int i = 0; i < 9; i++) nd->P[i] = pv->P[i] + Q[i];
    }
    memcpy(nd->xf, nd->c, sizeof(nd->c));
    memcpy(nd->Pf, nd->P, sizeof(nd->P));
    memcpy(nd->Pp, nd->P, sizeof(nd->P));
}

/* ---- matching ---------------------------------------------------------------- */

/* The match of keyframe k whose partner is farthest away: the two scans share
 * the least there, so it is the least reliable one */
static int farthest_match(const tm_chain_t *ch, int k, float *dist) {
    int far = -1;
    float fd = -1.0f;
    for (int m = ch->first_match[k]; m >= 0; m = ch->match[m].next) {
        const float d = hypotf(ch->match[m].z[0], ch->match[m].z[1]);
        if (d > fd) { fd = d; far = m; }
    }
    if (dist) *dist = fd;
    return far;
}

static void unlink_match(tm_chain_t *ch, int k, int slot) {
    int16_t *link = &ch->first_match[k];
    while (*link >= 0 && *link != slot) link = &ch->match[*link].next;
    if (*link == slot) *link = ch->match[slot].next;
}

/* ICP of teammate j's keyframe k onto my keyframe own. On success stores the
 * match, in place of the farthest one if k has its full number already, and
 * re-solves the chain. */
static bool try_match(tm_ctx_t *tm, int j, int k, int own) {
    tm_kf_t *tk = &tm->kf[j][k];
    const tm_kf_t *ok = &tm->kf[tm->self][own];
    tm_chain_t *ch = &tm->chain[j];
    const bool replace = tm->kf[j][k].n_matches >= TM_MAX_MATCHES_PER_KF;
    if (ch->n_match >= TM_MAX_MATCHES && !replace) return false;

    const tm_node_t *nd = &ch->node[k];
    tm_pose_t w = compose(nd->c, &tk->pose);
    const tm_pose_t o = ok->pose;

    /* Both clouds in a frame centred on my keyframe (as slam.c does) */
    icp_points_t *Q = (icp_points_t *)tm->work->q, *P = (icp_points_t *)tm->work->p;
    scan_extract_points(&ok->scan, 0.0f, 0.0f, o.yaw, Q);
    tm_rotate_frames(&tk->scan, nd->c[2], &tm->work->rot);
    const float px = w.x - o.x, py = w.y - o.y;
    scan_extract_points(&tm->work->rot, px, py, w.yaw, P);
    if ((int)Q->num < TM_MATCH_MIN_POINTS || (int)P->num < TM_MATCH_MIN_POINTS) return false;

    /* How far the match may move the keyframe: the usual limit (as slam.c),
     * or 3 sigma of the current estimate while it is still uncertain */
    float H[9], HP[9], S[9], Si[9], R[9];
    placed_jacobian(nd->c, &tk->pose, H);
    m3_mul(H, nd->P, HP);
    m3_mul_bt(HP, H, S);
    const float sig_xy = sqrtf(fmaxf(fmaxf(S[0], S[4]), 0.0f)), sig_yaw = sqrtf(fmaxf(S[8], 0.0f));
    const float max_corr = fminf(fmaxf(TM_MATCH_MAX_CORR_M, 3.0f * sig_xy), TM_MATCH_COARSE_MAX_M);
    const float max_rot = fmaxf(TM_MATCH_MAX_CORR_RAD, 3.0f * sig_yaw);

    tk->tried_own = (int16_t)own;
    memcpy(tk->tried_c, nd->c, sizeof(tk->tried_c));
    tm->stats.match_tried++;
    uint64_t t0 = NS_NOW_US();
    const long long checks0 = CHECKS_NOW();
    icp_point_t tr = {0};
    float rot = 0;
    icp_line_info_t info = {0};
    bool good = true;
    if (max_corr > TM_MATCH_MAX_CORR_M) {
        /* Coarse pass: pair points up to max_corr apart, then move P there */
        icp_line_config_t coarse = icp_line_default_config();
        coarse.max_distance_m = max_corr;
        good = icp_point_to_line(Q, P, &coarse, &tr, &rot, &info);
        if (good) {
            float c1 = cosf(rot), s1 = sinf(rot);
            for (size_t i = 0; i < P->num; i++) {
                float qx = P->items[i].x, qy = P->items[i].y;
                P->items[i].x = c1 * qx - s1 * qy + tr.x;
                P->items[i].y = s1 * qx + c1 * qy + tr.y;
            }
        }
    }
    if (good) {
        icp_point_t tr2 = {0};
        float rot2 = 0;
        good = icp_point_to_line(Q, P, NULL, &tr2, &rot2, &info);
        if (good) { /* (rot2, tr2) after (rot, tr) */
            float c2 = cosf(rot2), s2 = sinf(rot2);
            icp_point_t t = {c2 * tr.x - s2 * tr.y + tr2.x, s2 * tr.x + c2 * tr.y + tr2.y};
            tr = t;
            rot += rot2;
        }
    }
    tm->stats.icp_us += NS_NOW_US() - t0;
    tm->stats.icp_checks += (uint64_t)(CHECKS_NOW() - checks0);
    NS_YIELD();
    if (!good || !isfinite(tr.x) || !isfinite(tr.y) || !isfinite(rot)) {
        tm->stats.icp_rejects[good ? 0 : (info.status & 7)]++;
        return false;
    }
    tm->stats.match_icp_ok++;

    float c = cosf(rot), s = sinf(rot);
    float x = c * px - s * py + tr.x, y = s * px + c * py + tr.y;
    if (fabsf(rot) > max_rot || hypotf(x - px, y - py) > max_corr) {
        tm->stats.match_too_far++;
        return false;
    }
    tm_pose_t measured = {x + o.x, y + o.y, wrap(w.yaw + rot)};

    /* Gate against the current estimate */
    match_noise(R);
    for (int i = 0; i < 9; i++) S[i] += R[i];
    float r[3] = {measured.x - w.x, measured.y - w.y, wrap(measured.yaw - w.yaw)};
    float d2 = INFINITY;
    if (m3_inv(S, Si)) {
        d2 = 0;
        for (int i = 0; i < 3; i++)
            for (int jj = 0; jj < 3; jj++) d2 += r[i] * Si[3 * i + jj] * r[jj];
    }
    if (!(d2 < TM_MATCH_GATE_CHI2)) {
        tm->stats.match_gated++;
        NS_LOGD(TAG, "match %d:%d -> own %d gated (chi2 %.1f, moved %.2f m %.1f deg)", j, k, own, d2,
                hypotf(r[0], r[1]), r[2] * 180.0f / TM_PI);
        return false;
    }

    int slot;
    if (replace) {
        slot = farthest_match(ch, k, NULL); /* this one gives way */
        unlink_match(ch, k, slot);
    } else {
        slot = ch->n_match++;
        tk->n_matches++;
    }
    tm_match_t *m = &ch->match[slot];
    m->k = (uint16_t)k;
    m->own = (uint16_t)own;
    between(&o, &measured, m->z);
    m->next = ch->first_match[k];
    ch->first_match[k] = (int16_t)slot;
    tm->stats.match_used++;
    chain_solve(tm, j);
    return true;
}

/* My keyframe nearest to where teammate keyframe k is placed */
static int nearest_own(const tm_ctx_t *tm, const tm_pose_t *w) {
    const int self = tm->self;
    int best = -1;
    float bd = TM_MATCH_MAX_DIST_M;
    for (int m = 0; m < tm->n_kf[self]; m++) {
        const tm_kf_t *o = &tm->kf[self][m];
        if (o->n_valid < TM_MATCH_MIN_POINTS) continue;
        if (fabsf(wrap(o->pose.yaw - w->yaw)) > TM_MATCH_MAX_DYAW_RAD) continue;
        float d = hypotf(o->pose.x - w->x, o->pose.y - w->y);
        if (d <= bd) { bd = d; best = m; }
    }
    return best;
}

/* Teammate j's keyframe (placed) nearest to my pose o, among those not yet
 * matched too often */
static int nearest_teammate(const tm_ctx_t *tm, int j, const tm_pose_t *o) {
    int best = -1;
    float bd = TM_MATCH_MAX_DIST_M;
    for (int k = 0; k < tm->n_kf[j]; k++) {
        const tm_kf_t *t = &tm->kf[j][k];
        if (t->n_valid < TM_MATCH_MIN_POINTS || t->n_matches >= TM_MAX_MATCHES_PER_KF) continue;
        tm_pose_t w = compose(tm->chain[j].node[k].c, &t->pose);
        if (fabsf(wrap(o->yaw - w.yaw)) > TM_MATCH_MAX_DYAW_RAD) continue;
        float d = hypotf(o->x - w.x, o->y - w.y);
        if (d <= bd) { bd = d; best = k; }
    }
    return best;
}

int tm_add_keyframe(tm_ctx_t *tm, uint8_t drone, const tm_pose_t *pose, const scan_t *scan, float t_s) {
    if (drone >= TM_MAX_DRONES || tm->n_kf[drone] >= TM_MAX_KEYFRAMES) {
        tm->stats.dropped++;
        return -1;
    }
    const int k = tm->n_kf[drone];
    tm_kf_t *kf = &tm->kf[drone][k];
    kf->pose = *pose;
    kf->pose.yaw = wrap(pose->yaw);
    kf->t_s = t_s;
    kf->n_matches = 0;
    kf->tried_own = -1;
    kf->scan = *scan;
    kf->n_valid = (int16_t)scan_count_valid(scan);
    tm->n_kf[drone]++;
    tm->stats.keyframes[drone]++;

    if (drone != tm->self) {
        chain_extend(tm, drone);
        if (tm->opt.match && kf->n_valid >= TM_MATCH_MIN_POINTS) {
            tm_pose_t w = compose(tm->chain[drone].node[k].c, &kf->pose);
            int own = nearest_own(tm, &w);
            if (own >= 0) try_match(tm, drone, k, own);
        }
        memcpy(kf->c_arrival, tm->chain[drone].node[k].c, sizeof(kf->c_arrival));
    } else if (tm->opt.match && tm->opt.match_own_new && kf->n_valid >= TM_MATCH_MIN_POINTS) {
        for (int j = 0; j < TM_MAX_DRONES; j++) {
            if (j == tm->self || tm->n_kf[j] == 0) continue;
            int t = nearest_teammate(tm, j, &kf->pose);
            if (t >= 0) try_match(tm, j, t, k);
        }
    }
    return k;
}

static bool already_matched(const tm_chain_t *ch, int k, int own) {
    for (int m = ch->first_match[k]; m >= 0; m = ch->match[m].next)
        if (ch->match[m].own == own) return true;
    return false;
}

bool tm_refine(tm_ctx_t *tm) {
    if (!tm->opt.match || tm->n_kf[tm->self] == 0) return false;
    for (int looked = 0; looked < TM_REFINE_LOOK; looked++) {
        if (++tm->refine_k >= tm->n_kf[tm->refine_drone] || tm->refine_drone == tm->self) {
            tm->refine_drone = (tm->refine_drone + 1) % TM_MAX_DRONES;
            tm->refine_k = -1;
            continue;
        }
        const int j = tm->refine_drone, k = tm->refine_k;
        const tm_kf_t *t = &tm->kf[j][k];
        if (t->n_valid < TM_MATCH_MIN_POINTS) continue;
        const float *c = tm->chain[j].node[k].c;
        tm_pose_t w = compose(c, &t->pose);
        const int own = nearest_own(tm, &w);
        if (own < 0 || already_matched(&tm->chain[j], k, own)) continue;
        if (t->n_matches >= TM_MAX_MATCHES_PER_KF) {
            /* Full: only a clearly nearer partner is worth a swap. My nearest
             * keyframe was often not recorded yet when k arrived. */
            const tm_pose_t *o = &tm->kf[tm->self][own].pose;
            float far;
            farthest_match(&tm->chain[j], k, &far);
            if (hypotf(o->x - w.x, o->y - w.y) > TM_REFINE_NEARER * far) continue;
        }
        if (own == t->tried_own) {
            /* Same pair as last time: only worth it from a different start */
            tm_pose_t was = compose(t->tried_c, &t->pose);
            if (hypotf(w.x - was.x, w.y - was.y) < TM_REFINE_MOVED_M &&
                fabsf(wrap(w.yaw - was.yaw)) < DEG2RAD(TM_REFINE_MOVED_DEG)) continue;
        }
        try_match(tm, j, k, own);
        return true;
    }
    return false;
}

bool tm_get_keyframe(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *pose, scan_t *scan, float *t_s) {
    if (drone >= TM_MAX_DRONES || k < 0 || k >= tm->n_kf[drone]) return false;
    const tm_kf_t *kf = &tm->kf[drone][k];
    if (pose) *pose = kf->pose;
    if (scan) *scan = kf->scan;
    if (t_s) *t_s = kf->t_s;
    return true;
}

static void forget_matches(tm_ctx_t *tm, int j) {
    tm_chain_t *ch = &tm->chain[j];
    ch->n_match = 0;
    for (int k = 0; k < tm->n_kf[j]; k++) {
        ch->first_match[k] = -1;
        memset(ch->node[k].c, 0, sizeof(ch->node[k].c));
        tm->kf[j][k].n_matches = 0;
        tm->kf[j][k].tried_own = -1;
        memset(tm->kf[j][k].c_arrival, 0, sizeof(tm->kf[j][k].c_arrival));
    }
}

void tm_reset_drone(tm_ctx_t *tm, uint8_t drone) {
    if (drone >= TM_MAX_DRONES) return;
    tm->n_kf[drone] = 0;
    if (drone != tm->self) {
        tm->chain[drone].n_match = 0;
        return;
    }
    tm->refine_drone = tm->refine_k = 0;
    /* Every match was against one of my keyframes: start the chains over */
    for (int j = 0; j < TM_MAX_DRONES; j++) {
        if (j == tm->self) continue;
        forget_matches(tm, j);
        chain_solve(tm, j);
    }
}

bool tm_set_pose(tm_ctx_t *tm, uint8_t drone, int k, const tm_pose_t *pose) {
    if (drone >= TM_MAX_DRONES || k < 0 || k >= tm->n_kf[drone]) return false;
    tm->kf[drone][k].pose = *pose;
    if (drone == tm->self) {
        /* matches are stored relative to my keyframes: every chain moves */
        for (int j = 0; j < TM_MAX_DRONES; j++)
            if (j != tm->self && tm->chain[j].n_match > 0) chain_solve(tm, j);
    } else if (tm->chain[drone].n_match > 0) {
        chain_solve(tm, drone);
    }
    return true;
}
