#include "loc_internal.h"

#include <string.h>

static loc_method_t s_method = LOC_METHOD_NDT;
static bool s_ready;

loc_err_t loc_init(loc_method_t method, const loc_map_t *map) {
    static const loc_map_kind_t need[] = {LOC_MAP_NDT, LOC_MAP_ICP, LOC_MAP_FIELD, LOC_MAP_FIELD};
    s_ready = false;
    if ((unsigned)method > LOC_METHOD_AMCL || !map) return LOC_ERR_KIND;
    if (map->kind != need[method]) return LOC_ERR_KIND;
    s_method = method;
    switch (method) {
    case LOC_METHOD_NDT: ndt_bind(map); break;
    case LOC_METHOD_ICP: icp_bind(map); break;
    default: mcl_bind(map, method == LOC_METHOD_AMCL); break;
    }
    s_ready = true;
    return LOC_OK;
}

void loc_reset(loc_pose_t start, float spread_xy, float spread_yaw, uint32_t seed) {
    if (s_ready && (s_method == LOC_METHOD_MCL || s_method == LOC_METHOD_AMCL))
        mcl_reset(start, spread_xy, spread_yaw, seed);
}

void loc_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_pose_t odom_delta,
                  loc_result_t *out) {
    memset(out, 0, sizeof *out);
    out->pose = guess;
    out->n = (uint16_t)(n > 0 ? n : 0);
    if (!s_ready) { out->status = LOC_ST_NO_MAP; return; }
    if (n > LOC_MAX_POINTS) n = LOC_MAX_POINTS;
    switch (s_method) {
    case LOC_METHOD_NDT: ndt_localise(body, n, guess, out); break;
    case LOC_METHOD_ICP: icp_localise(body, n, guess, out); break;
    default: mcl_localise(body, n, odom_delta, out); break;
    }
    out->accept = out->status == LOC_ST_OK;
}

loc_method_t loc_method(void) { return s_method; }
int loc_mcl_particle_count(void) { return mcl_particle_count(); }
size_t loc_static_bytes(void) { return icp_static_bytes() + mcl_static_bytes(); }

const char *loc_method_name(loc_method_t m) {
    switch (m) {
    case LOC_METHOD_NDT: return "ndt";
    case LOC_METHOD_ICP: return "icp";
    case LOC_METHOD_MCL: return "mcl";
    case LOC_METHOD_AMCL: return "amcl";
    }
    return "?";
}

const char *loc_status_name(loc_status_t s) {
    switch (s) {
    case LOC_ST_OK: return "ok";
    case LOC_ST_TOO_FEW_POINTS: return "too_few_points";
    case LOC_ST_LOW_OVERLAP: return "low_overlap";
    case LOC_ST_NOT_CONVERGED: return "not_converged";
    case LOC_ST_UNOBSERVABLE: return "unobservable";
    case LOC_ST_SPREAD: return "spread";
    case LOC_ST_NO_MAP: return "no_map";
    case LOC_ST_WAIT_INIT: return "waiting_init";
    }
    return "?";
}

/* --- small linear algebra ---------------------------------------------------- */

static double det3(const double a[3][3]) {
    return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
         - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
         + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
}

bool loc_inv3(const float A[3][3], float out[3][3]) {
    double a[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) a[i][j] = A[i][j];
    double d = det3(a);
    if (!(d > 1e-30 || d < -1e-30)) return false;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            int i1 = (j + 1) % 3, i2 = (j + 2) % 3, j1 = (i + 1) % 3, j2 = (i + 2) % 3;
            out[i][j] = (float)((a[i1][j1] * a[i2][j2] - a[i1][j2] * a[i2][j1]) / d);
        }
    return true;
}

bool loc_solve3(const float A[3][3], const float b[3], float x[3]) {
    float inv[3][3];
    if (!loc_inv3(A, inv)) return false;
    for (int i = 0; i < 3; i++) x[i] = inv[i][0] * b[0] + inv[i][1] * b[1] + inv[i][2] * b[2];
    return true;
}

float loc_condition2(const float A[3][3]) {
    float a = A[0][0], b = A[0][1], d = A[1][1];
    float tr = a + d, disc = sqrtf(fmaxf(0.0f, (a - d) * (a - d) * 0.25f + b * b));
    float hi = tr * 0.5f + disc, lo = tr * 0.5f - disc;
    return hi > 0.0f ? lo / hi : 0.0f;
}

void loc_cov_finish(float cov[3][3]) {
    for (int i = 0; i < 3; i++)
        for (int j = i + 1; j < 3; j++) cov[i][j] = cov[j][i] = 0.5f * (cov[i][j] + cov[j][i]);
    float floor_[3] = {LOC_COV_FLOOR_XY, LOC_COV_FLOOR_XY, LOC_COV_FLOOR_YAW};
    for (int i = 0; i < 3; i++)
        if (!(cov[i][i] >= floor_[i])) cov[i][i] = floor_[i];
}

bool loc_gn_step(loc_pose_t *pose, float delta[3]) {
    float nrm = hypotf(delta[0], delta[1]);
    if (nrm > LOC_GN_MAX_STEP_M) { delta[0] *= LOC_GN_MAX_STEP_M / nrm; delta[1] *= LOC_GN_MAX_STEP_M / nrm; }
    if (delta[2] > LOC_GN_MAX_STEP_RAD) delta[2] = LOC_GN_MAX_STEP_RAD;
    if (delta[2] < -LOC_GN_MAX_STEP_RAD) delta[2] = -LOC_GN_MAX_STEP_RAD;
    pose->x += delta[0];
    pose->y += delta[1];
    pose->yaw = loc_wrap(pose->yaw + delta[2]);
    return hypotf(delta[0], delta[1]) < LOC_GN_CONVERGED && fabsf(delta[2]) < LOC_GN_CONVERGED;
}
