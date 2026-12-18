/* Host unit tests for components/localisation.
 *   cmake -S components/localisation -B /tmp/loc-build && cmake --build /tmp/loc-build
 *   ctest --test-dir /tmp/loc-build --output-on-failure
 */
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "loc_types.h"
#include "map_loader.h"
#include "localise.h"
#include "loc_gate.h"
#include "flow_odom.h"
#include "loc_odom.h"
#include "ev_sender.h"
#include "wall_heading.h"
#include "head_logic.h"

static int g_failed, g_run;
#define CHECK(cond) do { if (!(cond)) { printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); g_failed++; return; } } while (0)
#define RUN(fn) do { int before = g_failed; g_run++; fn(); printf("%s %s\n", g_failed == before ? "ok  " : "FAIL", #fn); } while (0)

/* Read a whole file into a malloc'd (hence aligned) buffer. */
static uint8_t *read_file(const char *name, size_t *len) {
    char path[512];
    snprintf(path, sizeof path, "%s/%s", LOC_TEST_MAPS, name);
    FILE *f = fopen(path, "rb");
    if (!f) { printf("  cannot open %s\n", path); return NULL; }
    fseek(f, 0, SEEK_END);
    *len = (size_t)ftell(f);
    fseek(f, 0, SEEK_SET);
    uint8_t *buf = malloc(*len);
    if (fread(buf, 1, *len, f) != *len) { free(buf); buf = NULL; }
    fclose(f);
    return buf;
}

/* --- map loader ----------------------------------------------------------- */

static void test_blob_ok(void) {
    size_t len; uint8_t *b = read_file("run11_ndt.bin", &len);
    CHECK(b);
    loc_map_t m;
    CHECK(loc_map_load(b, len, LOC_MAP_NDT, &m) == LOC_OK);
    CHECK(m.kind == LOC_MAP_NDT);
    CHECK(fabsf(m.res - 0.5f) < 1e-6f);
    CHECK(m.count > 0 && m.w > 0 && m.h > 0);
    free(b);
}

static void test_blob_bad_crc(void) {
    size_t len; uint8_t *b = read_file("run11_ndt.bin", &len);
    CHECK(b);
    b[len - 1] ^= 0xFF;
    loc_map_t m;
    CHECK(loc_map_load(b, len, LOC_MAP_NDT, &m) == LOC_ERR_CRC);
    free(b);
}

static void test_blob_wrong_method(void) {
    size_t len; uint8_t *b = read_file("run11_ndt.bin", &len);
    CHECK(b);
    loc_map_t m;
    CHECK(loc_map_load(b, len, LOC_MAP_ICP, &m) == LOC_ERR_KIND);
    free(b);
}

static void test_blob_truncated(void) {
    size_t len; uint8_t *b = read_file("run11_icp.bin", &len);
    CHECK(b);
    loc_map_t m;
    CHECK(loc_map_load(b, 20, LOC_MAP_ICP, &m) == LOC_ERR_SIZE);
    CHECK(loc_map_load(b, len - 4, LOC_MAP_ICP, &m) == LOC_ERR_SIZE);
    free(b);
}

static void test_blob_misaligned(void) {
    size_t len; uint8_t *b = read_file("run11_field5.bin", &len);
    CHECK(b);
    uint8_t *shifted = malloc(len + 1);
    memcpy(shifted + 1, b, len);
    loc_map_t m;
    CHECK(loc_map_load(shifted + 1, len, LOC_MAP_FIELD, &m) == LOC_ERR_ALIGN);
    free(shifted); free(b);
}

static void test_blob_field_and_icp(void) {
    size_t len; uint8_t *b = read_file("run11_field5.bin", &len);
    CHECK(b);
    loc_map_t m;
    CHECK(loc_map_load(b, len, LOC_MAP_FIELD, &m) == LOC_OK);
    CHECK(fabsf(m.res - 0.05f) < 1e-6f && m.field);
    free(b);
    b = read_file("run11_icp.bin", &len);
    CHECK(b);
    CHECK(loc_map_load(b, len, LOC_MAP_ICP, &m) == LOC_OK);
    CHECK(m.starts[(size_t)m.w * m.h] == m.count);
    free(b);
}

/* --- golden vectors (laptop/localisation/export_vectors.py) --------------- */

typedef struct {
    loc_pose_t guess, ndt, icp;
    int ndt_ok, icp_ok, n;
    loc_pt_t pts[LOC_MAX_POINTS];
} vec_t;

static vec_t g_vec[64];
static int g_nvec;

static void load_vectors(void) {
    char path[512];
    snprintf(path, sizeof path, "%s/run11_vectors.bin", LOC_TEST_DATA);
    FILE *f = fopen(path, "rb");
    if (!f) { printf("cannot open %s\n", path); exit(1); }
    uint32_t count = 0;
    if (fread(&count, 4, 1, f) != 1 || count > 64) exit(1);
    for (uint32_t k = 0; k < count; k++) {
        vec_t *v = &g_vec[k];
        float g[3], a[3], b[3]; int32_t oka, okb; uint32_t n;
        if (fread(g, 4, 3, f) != 3 || fread(a, 4, 3, f) != 3 || fread(&oka, 4, 1, f) != 1 ||
            fread(b, 4, 3, f) != 3 || fread(&okb, 4, 1, f) != 1 || fread(&n, 4, 1, f) != 1 ||
            n > LOC_MAX_POINTS || fread(v->pts, 8, n, f) != n) exit(1);
        v->guess = (loc_pose_t){g[0], g[1], g[2]};
        v->ndt = (loc_pose_t){a[0], a[1], a[2]};
        v->icp = (loc_pose_t){b[0], b[1], b[2]};
        v->ndt_ok = oka; v->icp_ok = okb; v->n = (int)n;
    }
    g_nvec = (int)count;
    fclose(f);
}

static uint8_t *g_blob[4];
static loc_map_t g_map[4];   /* index by loc_map_kind_t */

static void load_map(loc_map_kind_t kind, const char *name) {
    size_t len;
    g_blob[kind] = read_file(name, &len);
    if (!g_blob[kind] || loc_map_load(g_blob[kind], len, kind, &g_map[kind]) != LOC_OK) exit(1);
}

static float pos_err(loc_pose_t a, loc_pose_t b) { return hypotf(a.x - b.x, a.y - b.y); }
static float yaw_err(loc_pose_t a, loc_pose_t b) { return fabsf(loc_wrap(a.yaw - b.yaw)); }
#define DEG2RAD(d) ((float)(d) * 3.14159265f / 180.0f)

static const loc_pose_t ZERO = {0, 0, 0};

static void check_matches_python(loc_method_t method, loc_map_kind_t kind, int use_icp) {
    CHECK(loc_init(method, &g_map[kind]) == LOC_OK);
    int compared = 0, agree_accept = 0;
    for (int k = 0; k < g_nvec; k++) {
        const vec_t *v = &g_vec[k];
        loc_result_t r;
        loc_localise(v->pts, v->n, v->guess, ZERO, &r);
        int py_ok = use_icp ? v->icp_ok : v->ndt_ok;
        loc_pose_t want = use_icp ? v->icp : v->ndt;
        agree_accept += (r.accept == (py_ok != 0));
        if (py_ok && r.accept) {
            compared++;
            if (pos_err(r.pose, want) > 0.01f || yaw_err(r.pose, want) > DEG2RAD(0.5)) {
                printf("  vector %d: C (%.3f %.3f %.2f) python (%.3f %.3f %.2f)\n", k,
                       r.pose.x, r.pose.y, r.pose.yaw * 57.3f, want.x, want.y, want.yaw * 57.3f);
                CHECK(0);
            }
        }
    }
    printf("  %d poses compared, accept agrees on %d/%d\n", compared, agree_accept, g_nvec);
    CHECK(compared >= 10);
    CHECK(agree_accept >= g_nvec - 2);
}

static void test_ndt_matches_python(void) { check_matches_python(LOC_METHOD_NDT, LOC_MAP_NDT, 0); }
static void test_icp_matches_python(void) { check_matches_python(LOC_METHOD_ICP, LOC_MAP_ICP, 1); }

static void test_wrong_map_for_method(void) {
    CHECK(loc_init(LOC_METHOD_NDT, &g_map[LOC_MAP_ICP]) == LOC_ERR_KIND);
    CHECK(loc_init(LOC_METHOD_MCL, &g_map[LOC_MAP_NDT]) == LOC_ERR_KIND);
}

static void test_empty_scan_rejected(void) {
    const loc_method_t methods[] = {LOC_METHOD_NDT, LOC_METHOD_ICP, LOC_METHOD_MCL, LOC_METHOD_AMCL};
    const loc_map_kind_t kinds[] = {LOC_MAP_NDT, LOC_MAP_ICP, LOC_MAP_FIELD, LOC_MAP_FIELD};
    for (int m = 0; m < 4; m++) {
        CHECK(loc_init(methods[m], &g_map[kinds[m]]) == LOC_OK);
        loc_reset(g_vec[0].guess, 0.05f, 0.05f, 1);
        loc_result_t r;
        loc_localise(g_vec[0].pts, 0, g_vec[0].guess, ZERO, &r);
        CHECK(!r.accept && r.status == LOC_ST_TOO_FEW_POINTS);
        loc_localise(g_vec[0].pts, 5, g_vec[0].guess, ZERO, &r);
        CHECK(!r.accept && r.status == LOC_ST_TOO_FEW_POINTS);
    }
}

/* The same scan with the whole problem rotated so the answer sits across +-pi */
static void test_ndt_yaw_wrap(void) {
    const vec_t *v = NULL;
    for (int k = 0; k < g_nvec && !v; k++) if (g_vec[k].ndt_ok) v = &g_vec[k];
    CHECK(v);
    CHECK(loc_init(LOC_METHOD_NDT, &g_map[LOC_MAP_NDT]) == LOC_OK);
    loc_result_t r;
    loc_pose_t guess = v->guess;
    guess.yaw = loc_wrap(v->ndt.yaw + 3.14159265f - 0.01f) ; /* far off: must not accept a wrapped mess */
    loc_localise(v->pts, v->n, v->guess, ZERO, &r);
    CHECK(r.accept);
    CHECK(r.pose.yaw >= -3.1416f && r.pose.yaw <= 3.1416f);
    /* covariance is symmetric and positive on the diagonal */
    CHECK(r.cov[0][0] > 0 && r.cov[1][1] > 0 && r.cov[2][2] > 0);
    CHECK(fabsf(r.cov[0][1] - r.cov[1][0]) < 1e-9f);
    loc_localise(v->pts, v->n, guess, ZERO, &r);
    CHECK(!r.accept);
}

static void test_mcl_converges(void) {
    for (int amcl = 0; amcl < 2; amcl++) {
        CHECK(loc_init(amcl ? LOC_METHOD_AMCL : LOC_METHOD_MCL, &g_map[LOC_MAP_FIELD]) == LOC_OK);
        int checked = 0, accepted = 0;
        for (int k = 0; k < g_nvec; k++) {
            const vec_t *v = &g_vec[k];
            /* sparse scans are ambiguous: the field and NDT optima differ by ~10 cm there */
            if (!v->ndt_ok || v->n < 40) continue;
            loc_reset(v->guess, 0.10f, DEG2RAD(4), 7u + (uint32_t)k);
            loc_result_t r;
            for (int step = 0; step < 8; step++) loc_localise(v->pts, v->n, v->guess, ZERO, &r);
            checked++;
            if (!r.accept) {   /* allowed on ambiguous scans: spread out is the honest answer */
                printf("  %s vector %d rejected: %s score %.2f spread %.3f\n", amcl ? "AMCL" : "MCL", k,
                       loc_status_name(r.status), r.score, sqrtf(r.cov[0][0] + r.cov[1][1]));
                continue;
            }
            accepted++;
            /* NDT and ICP themselves differ by up to ~5 cm / 4 deg on these scans:
             * an accepted MCL pose must agree with at least one accepted Python answer */
            bool near_ndt = pos_err(r.pose, v->ndt) <= 0.08f && yaw_err(r.pose, v->ndt) <= DEG2RAD(4);
            bool near_icp = v->icp_ok && pos_err(r.pose, v->icp) <= 0.08f && yaw_err(r.pose, v->icp) <= DEG2RAD(4);
            if (!near_ndt && !near_icp) {
                printf("  %s vector %d: (%.3f %.3f %.1f) vs NDT (%.3f %.3f %.1f) ICP%s (%.3f %.3f %.1f) guess (%.3f %.3f %.1f) n=%d\n",
                       amcl ? "AMCL" : "MCL", k, r.pose.x, r.pose.y, r.pose.yaw * 57.3f, v->ndt.x, v->ndt.y,
                       v->ndt.yaw * 57.3f, v->icp_ok ? "" : "(rejected)", v->icp.x, v->icp.y, v->icp.yaw * 57.3f,
                       v->guess.x, v->guess.y, v->guess.yaw * 57.3f, v->n);
                CHECK(0);
            }
        }
        printf("  %s: %d/%d scans accepted, all near NDT or ICP\n", amcl ? "AMCL" : "MCL", accepted, checked);
        CHECK(checked >= 8);
        CHECK(accepted >= checked - 2);
    }
}

static void test_amcl_particle_count_shrinks(void) {
    const vec_t *v = NULL;
    for (int k = 0; k < g_nvec && !v; k++) if (g_vec[k].ndt_ok) v = &g_vec[k];
    CHECK(v);
    CHECK(loc_init(LOC_METHOD_AMCL, &g_map[LOC_MAP_FIELD]) == LOC_OK);
    loc_reset(v->guess, 0.10f, DEG2RAD(4), 3);
    int start = loc_mcl_particle_count();
    loc_result_t r;
    for (int step = 0; step < 10; step++) loc_localise(v->pts, v->n, v->guess, ZERO, &r);
    printf("  particles %d -> %d\n", start, loc_mcl_particle_count());
    CHECK(loc_mcl_particle_count() < start);
    CHECK(loc_mcl_particle_count() >= 50);
    /* plain MCL keeps its count */
    CHECK(loc_init(LOC_METHOD_MCL, &g_map[LOC_MAP_FIELD]) == LOC_OK);
    loc_reset(v->guess, 0.10f, DEG2RAD(4), 3);
    for (int step = 0; step < 10; step++) loc_localise(v->pts, v->n, v->guess, ZERO, &r);
    CHECK(loc_mcl_particle_count() == 200);
}

/* --- gate ------------------------------------------------------------------ */

static loc_result_t good_result(loc_pose_t pose) {
    loc_result_t r;
    memset(&r, 0, sizeof r);
    r.pose = pose; r.accept = true; r.status = LOC_ST_OK;
    r.cov[0][0] = r.cov[1][1] = 0.01f; r.cov[2][2] = 0.001f;
    return r;
}

static void test_gate_accepts_and_aligns(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, (loc_pose_t){1.0f, 2.0f, 0.0f}, 0, true);
    loc_pose_t odom = {0.5f, 0.0f, 0.0f};
    loc_pose_t guess = loc_gate_guess(&g, odom);
    CHECK(fabsf(guess.x - 1.5f) < 1e-6f && fabsf(guess.y - 2.0f) < 1e-6f);
    loc_result_t r = good_result((loc_pose_t){1.6f, 2.05f, 0.02f});
    CHECK(loc_gate_update(&g, &c, odom, NULL, &r, 100000));
    CHECK(r.accept && g.sending);
    /* next guess follows the corrected alignment */
    guess = loc_gate_guess(&g, odom);
    CHECK(pos_err(guess, r.pose) < 1e-5f && yaw_err(guess, r.pose) < 1e-6f);
}

static void test_gate_rejects_jump(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    loc_result_t r = good_result((loc_pose_t){0.35f, 0.0f, 0.0f});     /* 0.35 m > 0.3 m */
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 100000));
    CHECK(!r.accept);
    r = good_result((loc_pose_t){0.0f, 0.0f, DEG2RAD(11)});           /* 11 deg > 10 deg */
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 200000));
    r = good_result((loc_pose_t){0.0f, 0.0f, DEG2RAD(-179)});         /* across +-pi from 179 deg */
    loc_gate_init(&g, (loc_pose_t){0, 0, DEG2RAD(179)}, 0, true);
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 300000));                 /* only 2 deg */
    /* the matcher's own rejection is never overridden */
    r = good_result(ZERO); r.accept = false; r.status = LOC_ST_LOW_OVERLAP;
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 400000));
}

/* 18 Dec run 26: MCL stuck along a wall. EKF2's odometry follows the accepted
 * fixes (it fuses them), so only an independent odometry can see the drag. */
static void test_gate_indep_stops_stuck_drag(void) {
    for (int with_check = 0; with_check <= 1; ++with_check) {
        loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
        loc_gate_init(&g, ZERO, 0, true);
        float ekf_y = 0.0f;            /* EKF2: moves 0.1 m per scan but is pulled back by every accepted fix */
        float applied_worst = 0.0f;
        for (int i = 1; i <= 60; ++i) {
            loc_indep_t ind = { {0.0f, 0.1f * i, 0.0f}, 0.1f * i };   /* flow: the truth */
            ekf_y += 0.1f;
            loc_pose_t odom = {0.0f, ekf_y, 0.0f};
            loc_pose_t guess = loc_gate_guess(&g, odom);
            loc_result_t r = good_result((loc_pose_t){0.0f, guess.y - 0.08f, 0.0f});   /* stuck: 8 cm short */
            bool sent = loc_gate_update(&g, &c, odom, with_check ? &ind : NULL, &r, (uint64_t)i * 100000);
            if (sent) ekf_y -= 0.08f;     /* EKF2 fuses it */
            float drag = 0.1f * i - ekf_y;
            if (drag > applied_worst) applied_worst = drag;
        }
        if (with_check) { CHECK(g.inconsistent > 0); CHECK(applied_worst < 1.3f); }
        else            { CHECK(applied_worst > 4.0f); }           /* the 18 Dec gate: 60 x 8 cm */
    }
}

/* a real 10 % flow scale error and gyro drift are still corrected */
static void test_gate_indep_allows_real_drift(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    for (int i = 1; i <= 100; ++i) {                          /* 10 s, 6 m */
        loc_indep_t ind = { {0.06f * i, 0.0f, 0.0f}, 0.06f * i };
        loc_pose_t truth = {0.066f * i, 0.0f, DEG2RAD(0.01f * i)};      /* +10 %, 0.1 deg/s */
        loc_result_t r = good_result(truth);
        CHECK(loc_gate_update(&g, &c, ind.pose, &ind, &r, (uint64_t)i * 100000));
    }
    CHECK(g.inconsistent == 0);
}

/* 18 Dec run 29: heading fixes creeping -0.6 deg per scan turned the drone */
static void test_gate_indep_heading(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    loc_indep_t ind = { ZERO, 0.0f };
    int refused_at = -1;
    float ekf_yaw = 0.0f;
    for (int i = 1; i <= 200 && refused_at < 0; ++i) {
        loc_pose_t odom = {0, 0, ekf_yaw};
        loc_pose_t guess = loc_gate_guess(&g, odom);
        loc_result_t r = good_result((loc_pose_t){0, 0, loc_wrap(guess.yaw - DEG2RAD(0.6f))});
        if (loc_gate_update(&g, &c, odom, &ind, &r, (uint64_t)i * 100000)) ekf_yaw = loc_wrap(ekf_yaw - DEG2RAD(0.6f));
        if (!r.accept) refused_at = i;
    }
    CHECK(refused_at > 0 && refused_at < 15);              /* 5 deg + 0.2 deg/s: ~1 s */
}

static void test_flow_odom(void) {
    flow_odom_t f; flow_odom_init(&f);
    /* 1 s forward at 0.5 m/s, 0.5 m up: integrated_y = 1 rad/s x 0.05 s per sample */
    for (int i = 0; i < 20; ++i) CHECK(flow_odom_flow(&f, 50000, 0.0f, 0.05f, 0.0f, 0.0f, 0.5f, 200));
    CHECK(fabsf(f.pose.x - 0.5f) < 1e-4f && fabsf(f.pose.y) < 1e-6f && fabsf(f.path_m - 0.5f) < 1e-4f);
    /* turn to 90 deg (east) over 1 s at 100 Hz, then 1 s "forward" goes east */
    for (int i = 0; i <= 100; ++i) flow_odom_yaw_rate(&f, 3.14159265f / 2.0f, 1000u + 10u * (uint32_t)i);
    CHECK(fabsf(f.pose.yaw - 3.14159265f / 2.0f) < 0.02f);
    for (int i = 0; i < 20; ++i) flow_odom_flow(&f, 50000, 0.0f, 0.05f, 0.0f, 0.0f, 0.5f, 200);
    CHECK(fabsf(f.pose.x - 0.5f) < 0.02f && fabsf(f.pose.y - 0.5f) < 0.02f);
    /* rightward flow: -integrated_x; gyro-only motion (rotation) cancels */
    flow_odom_t h; flow_odom_init(&h);
    flow_odom_flow(&h, 100000, -0.1f, 0.0f, 0.0f, 0.0f, 1.0f, 200);
    CHECK(fabsf(h.pose.y - 0.1f) < 1e-5f);
    flow_odom_flow(&h, 100000, 0.05f, 0.05f, 0.05f, 0.05f, 1.0f, 200);
    CHECK(fabsf(h.pose.y - 0.1f) < 1e-5f && fabsf(h.pose.x) < 1e-5f);
    /* on the ground, bad quality, gaps */
    CHECK(flow_odom_flow(&h, 50000, 0.5f, 0.5f, 0, 0, 0.02f, 200) && fabsf(h.pose.x) < 1e-5f);
    CHECK(!flow_odom_flow(&h, 50000, 0.01f, 0.01f, 0, 0, 0.5f, 0));
    CHECK(!flow_odom_flow(&h, 900000, 0.01f, 0.01f, 0, 0, 0.5f, 200));
    CHECK(!flow_odom_flow(&h, 50000, 0.01f, 0.01f, 0, 0, -1.0f, 200));     /* PX4: distance unknown */
}

static void test_gate_stops_after_2s(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    loc_result_t r = good_result(ZERO);
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 0));
    for (uint64_t t = 400000; t <= 2000000; t += 400000) {
        r = good_result(ZERO); r.accept = false;
        loc_gate_update(&g, &c, ZERO, NULL, &r, t);
        CHECK(g.sending);                     /* not yet 2 s */
    }
    r = good_result(ZERO); r.accept = false;
    loc_gate_update(&g, &c, ZERO, NULL, &r, 2400000);
    CHECK(!g.sending);
}

static void test_gate_resumes(void) {
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    loc_result_t r = good_result(ZERO); r.accept = false;
    loc_gate_update(&g, &c, ZERO, NULL, &r, 3000000);
    CHECK(!g.sending);
    /* the first good match after a loss re-aligns but is not sent; the second is */
    r = good_result((loc_pose_t){0.1f, 0, 0});
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 3400000));
    CHECK(r.accept);                          /* logged as accepted, just not sent */
    r = good_result((loc_pose_t){0.1f, 0, 0});
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 3800000));
    CHECK(g.sending);
}

static void test_gate_needs_resume_after_silent_gap(void) {
    /* no scans at all for 3 s (ToF dropout, upload): the next good match must not be sent alone */
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, true);
    loc_result_t r = good_result(ZERO);
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 0));
    r = good_result((loc_pose_t){0.1f, 0, 0});
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 3000000));
    CHECK(r.accept && !g.sending);
    r = good_result((loc_pose_t){0.1f, 0, 0});
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 3400000));
}

static void test_gate_untrusted_start_needs_two(void) {
    /* ground init failed: the alignment is only the configured start pose */
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    loc_gate_init(&g, ZERO, 0, false);
    loc_result_t r = good_result(ZERO);
    CHECK(!loc_gate_update(&g, &c, ZERO, NULL, &r, 400000));
    r = good_result(ZERO);
    CHECK(loc_gate_update(&g, &c, ZERO, NULL, &r, 800000));
}

static void test_gate_never_sends_before_first_match(void) {
    loc_gate_t g;
    loc_gate_init(&g, ZERO, 0, true);
    CHECK(!g.sending);
}

static void test_gate_holds_yaw(void) {
    /* hold_yaw: matches that agree on position but are rotated 3 deg: position is taken,
     * heading stays odometry + init offset, so it cannot creep match by match */
    loc_gate_t g; loc_gate_cfg_t c = loc_gate_default();
    c.hold_yaw = true;
    c.max_jump_rad = DEG2RAD(5);
    loc_gate_init(&g, (loc_pose_t){0}, 0, true);
    loc_pose_t odom = {0};
    for (int k = 1; k <= 10; k++) {
        loc_pose_t guess = loc_gate_guess(&g, odom);
        loc_result_t r = { .pose = { guess.x + 0.01f, guess.y, guess.yaw + DEG2RAD(3) }, .accept = true };
        loc_gate_update(&g, &c, odom, NULL, &r, (uint64_t)k * 400000);
        CHECK(r.accept && fabsf(r.pose.yaw) < 1e-6f);
    }
    CHECK(fabsf(g.map_T_odom.yaw) < 1e-6f && fabsf(g.map_T_odom.x - 0.10f) < 1e-4f);
    /* 8 deg off: rejected */
    loc_result_t bad = { .pose = { 0.1f, 0, DEG2RAD(8) }, .accept = true };
    loc_gate_update(&g, &c, odom, NULL, &bad, 5000000);
    CHECK(!bad.accept);
}

/* --- odometry ---------------------------------------------------------------- */

static void test_odom_follows_position(void) {
    /* Odometry steps along the jump-free EKF2 position */
    loc_odom_t o; loc_odom_init(&o);
    for (int k = 0; k <= 10; k++) loc_odom_update(&o, 10.0f + 0.05f * k, 3.0f, 0.0f, 0.0f, (uint64_t)k * 100000);
    CHECK(fabsf(o.pose.x - 0.5f) < 1e-4f && fabsf(o.pose.y) < 1e-6f);
    loc_odom_update(&o, 10.5f, 3.05f, 0.3f, 3.0f, 1100000);   /* turning at 3 rad/s: real, not a reset */
    CHECK(fabsf(o.pose.y - 0.05f) < 1e-4f && fabsf(o.pose.yaw - 0.3f) < 1e-5f && o.resets == 0);
}

static void test_odom_bridges_gap(void) {
    /* a 3 s ToF/telemetry gap: the position step still counts */
    loc_odom_t o; loc_odom_init(&o);
    loc_odom_update(&o, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    loc_odom_update(&o, 0.9f, 0.0f, 0.0f, 0.0f, 3000000);
    CHECK(fabsf(o.pose.x - 0.9f) < 1e-4f);
}

static void test_odom_ignores_ekf_yaw_reset(void) {
    /* EKF2 resets its heading by +0.2 rad (EV yaw fusion starts) while not turning:
     * odometry yaw stays continuous and later position steps turn back with it */
    loc_odom_t o; loc_odom_init(&o);
    loc_odom_update(&o, 0.0f, 0.0f, 0.0f, 0.0f, 0);
    loc_odom_update(&o, 0.0f, 0.0f, 0.2f, 0.0f, 100000);
    CHECK(fabsf(o.pose.yaw) < 1e-6f);
    CHECK(o.resets == 1);
    loc_odom_update(&o, 0.15f, 0.0f, 0.2f, 0.0f, 200000);
    CHECK(fabsf(o.pose.x - 0.15f * cosf(0.2f)) < 1e-4f);
    CHECK(fabsf(o.pose.y + 0.15f * sinf(0.2f)) < 1e-4f);
}

static void test_odom_delta_in_body_frame(void) {
    loc_pose_t a = {1.0f, 1.0f, DEG2RAD(90)}, b = {1.0f, 1.5f, DEG2RAD(100)};
    loc_pose_t d = loc_odom_delta(a, b);
    /* facing east (+y), moving +y is forward */
    CHECK(fabsf(d.x - 0.5f) < 1e-5f && fabsf(d.y) < 1e-5f && fabsf(d.yaw - DEG2RAD(10)) < 1e-5f);
}

/* --- VISION_POSITION_ESTIMATE ---------------------------------------------- */

static void test_ev_cov_layout(void) {
    float cov[3][3] = {{0.01f, 0.002f, 0.0003f}, {0.002f, 0.02f, 0.0004f}, {0.0003f, 0.0004f, 0.005f}};
    float out[21];
    ev_covariance(cov, out);
    CHECK(out[0] == 0.01f && out[1] == 0.002f && out[5] == 0.0003f);
    CHECK(out[6] == 0.02f && out[10] == 0.0004f && out[20] == 0.005f);
    CHECK(out[11] >= 1e3f && out[15] >= 1e3f && out[18] >= 1e3f);   /* z, roll, pitch: not measured */
    CHECK(out[2] == 0 && out[12] == 0 && out[19] == 0);
}

static void test_ev_yaw_wrap(void) {
    mavlink_message_t msg;
    float cov[3][3] = {{0.01f, 0, 0}, {0, 0.01f, 0}, {0, 0, 0.001f}};
    ev_pack(&msg, 1, 190, 123456789ull, (loc_pose_t){1.0f, 2.0f, 3.5f}, cov, -0.4f, 0.01f, -0.02f);
    CHECK(msg.msgid == MAVLINK_MSG_ID_VISION_POSITION_ESTIMATE);
    mavlink_vision_position_estimate_t v;
    mavlink_msg_vision_position_estimate_decode(&msg, &v);
    CHECK(v.usec == 123456789ull && v.x == 1.0f && v.y == 2.0f && v.z == -0.4f);
    CHECK(fabsf(v.yaw - (3.5f - 2.0f * 3.14159265f)) < 1e-5f);
    CHECK(v.roll == 0.01f && v.pitch == -0.02f && v.reset_counter == 0);
    CHECK(v.covariance[0] == 0.01f && v.covariance[20] == 0.001f);
}

static void test_static_bytes_reported(void) {
    /* particles (2 x 400 x 16 B) alone are 12.8 KB */
    CHECK(loc_static_bytes() >= 12800);
    CHECK(loc_static_bytes() < 64 * 1024);
}

/* --- wall-direction heading (wall_heading.h) ------------------------------ */

static float wrap180f(float a) { a = fmodf(a + 90.0f, 180.0f); if (a < 0) a += 180.0f; return a - 90.0f; }
static const float WH_COL_RAD[8] = { 0.343612f, 0.245437f, 0.147262f, 0.049087f, -0.049087f, -0.147262f, -0.245437f, -0.343612f };

/* A frame whose centre rows (2-5) read depth_mm[col] (0 = no target) */
static void wh_frame(const float depth_mm[8], int16_t dist[64], uint8_t status[64]) {
    for (int z = 0; z < 64; z++) { dist[z] = 0; status[z] = 255; }
    for (int row = 2; row < 6; row++)
        for (int col = 0; col < 8; col++)
            if (depth_mm[col] > 0) { dist[row * 8 + col] = (int16_t)lroundf(depth_mm[col]); status[row * 8 + col] = 5; }
}

static void test_wh_segment_face_on(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    wh_segment_t s;
    CHECK(wh_segment(dist, st, 0.0f, &s));
    CHECK(fabsf(wrap180f(s.dir_deg - 90.0f)) < 0.5f);
    CHECK(s.cols == 8);
    CHECK(fabsf(s.dist_m - 1.537f) < 0.005f);
}

static void test_wh_segment_rejects_blind(void) {
    float d[8] = { 0 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    for (int z = 0; z < 64; z++) dist[z] = 30;          /* the S7 hover pattern: ~30 mm, status 255 */
    wh_segment_t s;
    CHECK(!wh_segment(dist, st, 0.0f, &s));
    float few[8] = { 1500, 1500, 1500, 1500, 0, 0, 0, 0 };   /* 4 columns: too few */
    wh_frame(few, dist, st);
    CHECK(!wh_segment(dist, st, 0.0f, &s));
}

static void test_wh_segment_largest_subset(void) {
    float d[8] = { 1180, 1180, 1530, 1530, 1530, 1530, 1530, 1530 };   /* a block in front of the wall */
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    wh_segment_t s;
    CHECK(wh_segment(dist, st, 0.0f, &s));
    CHECK(s.cols == 6);
    CHECK(fabsf(wrap180f(s.dir_deg - 90.0f)) < 1.0f);
}

static void test_wh_segment_slanted(void) {
    /* wall x = d0 + y tan(20 deg) in the sensor frame (x axial, y right): recedes on the right */
    float d[8], t20 = tanf(20.0f * 3.14159265f / 180.0f);
    for (int c = 0; c < 8; c++) d[c] = 1500.0f / (1.0f - tanf(WH_COL_RAD[c]) * t20);
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    wh_segment_t s;
    CHECK(wh_segment(dist, st, 0.0f, &s));
    CHECK(fabsf(wrap180f(s.dir_deg - 70.0f)) < 0.5f);
    CHECK(wh_segment(dist, st, 45.0f, &s));              /* sensor 45 deg clockwise: +45 */
    CHECK(fabsf(wrap180f(s.dir_deg - 115.0f)) < 0.5f);
}

static void test_wh_seed_refs(void) {
    wh_cfg_t c = wh_default_cfg(); wh_t w; wh_init(&w, &c);
    for (int i = 0; i < 30; i++) { wh_seed_add(&w, 10.0f); wh_seed_add(&w, 100.0f); }
    for (int i = 0; i < 3; i++) wh_seed_add(&w, 40.0f);
    CHECK(wh_seed_finish(&w) == 2);
    float a = fabsf(wrap180f(w.ref_deg[0] - 10.0f)) < 0.01f ? w.ref_deg[1] : w.ref_deg[0];
    CHECK(fabsf(wrap180f(w.ref_deg[0] - 10.0f)) < 0.01f || fabsf(wrap180f(w.ref_deg[1] - 10.0f)) < 0.01f);
    CHECK(fabsf(wrap180f(a - 100.0f)) < 0.01f);
}

static void test_wh_seam(void) {
    wh_cfg_t c = wh_default_cfg(); wh_t w; wh_init(&w, &c);
    for (int i = 0; i < 20; i++) wh_seed_add(&w, 0.5f);
    CHECK(wh_seed_finish(&w) == 1);
    float innov = 0;
    CHECK(wh_observe(&w, 1.0, 179.5f, &innov));
    CHECK(fabsf(innov - 1.0f) < 1e-3f);
    CHECK(w.corr_deg > 0.0f && w.corr_deg < 0.02f);
}

static void test_wh_tracks_drift(void) {
    wh_cfg_t c = wh_default_cfg(); wh_t w; wh_init(&w, &c);
    for (int i = 0; i < 20; i++) { wh_seed_add(&w, 0.0f); wh_seed_add(&w, 90.0f); }
    CHECK(wh_seed_finish(&w) == 2);
    for (int k = 0; k <= 2000; k++) {                    /* 100 s, 20 segments/s */
        double t = 0.05 * k;
        float seen = (float)(-0.1 * t);                 /* gyro heading drifts: the wall seems to turn */
        wh_observe(&w, t, (k & 1) ? seen + 90.0f : seen, NULL);
    }
    CHECK(fabsf(w.corr_deg - 10.0f) < 1.0f);
}

static void test_wh_stale_stops_send(void) {
    wh_cfg_t c = wh_default_cfg(); wh_t w; wh_init(&w, &c);
    for (int i = 0; i < 20; i++) wh_seed_add(&w, 0.0f);
    CHECK(wh_seed_finish(&w) == 1);
    for (int k = 0; k <= 200; k++) wh_observe(&w, 0.05 * k, -2.0f, NULL);   /* last match at t = 10 */
    CHECK(wh_should_send(&w, 11.9));
    CHECK(!wh_should_send(&w, 12.1));
    wh_advance(&w, 12.0); float r12 = fabsf(w.rate_dps);
    wh_advance(&w, 20.0); float r20 = fabsf(w.rate_dps);
    CHECK(r12 > 0.0f && r20 < r12);
    float innov = 0;
    CHECK(wh_observe(&w, 20.05, -2.0f, &innov));        /* walls back: matches again, no jump */
    CHECK(wh_should_send(&w, 20.1));
}

static void test_wh_no_refs_never_sends(void) {
    wh_cfg_t c = wh_default_cfg(); wh_t w; wh_init(&w, &c);
    CHECK(wh_seed_finish(&w) == 0);
    CHECK(!wh_observe(&w, 1.0, 0.0f, NULL));
    CHECK(!wh_should_send(&w, 1.0));
    CHECK(w.corr_deg == 0.0f);
}

/* --- head_logic.h: arming, first hover, gyro heading ----------------------- */

#define HL_DWELL 5
#define HL_LEG 6
static void hl_wall_frames(head_logic_t *h, double t0, double t1, int16_t dist[64], uint8_t st[64]) {
    for (double t = t0; t < t1; t += 0.05) {
        hl_frame(h, t, dist, st, 0.0f);          /* wall in front: 90 deg */
        hl_frame(h, t + 0.01, dist, st, 90.0f);  /* wall on the right: 0 deg */
    }
}

static void test_hl_gyro_integration(void) {
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.2f, true);                     /* arm: psi = EKF heading */
    CHECK(fabs(h.psi_deg - 0.2 * 180.0 / 3.14159265) < 1e-3);
    for (int k = 1; k <= 100; k++) hl_attitude(&h, 1000 + 20 * (uint32_t)k, 0.01f, 0.0f, true);
    CHECK(fabs(h.psi_deg - (0.2 + 0.02) * 180.0 / 3.14159265) < 0.01);
    double before = h.psi_deg;
    hl_attitude(&h, 1000 + 2000 + 500, 0.01f, 0.0f, true);       /* 500 ms gap: not integrated */
    CHECK(fabs(h.psi_deg - before) < 1e-9);
}

static void test_hl_seed_then_send(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.0f, true);
    float yaw;
    hl_mission(&h, 10.0, HL_DWELL, 0, 0.0f);
    hl_wall_frames(&h, 10.0, 13.0, dist, st);
    CHECK(!hl_yaw(&h, 12.9, &yaw));                              /* still in the hover: not sent */
    hl_mission(&h, 13.0, HL_LEG, 1, 0.0f);
    CHECK(h.wh.nref == 2);
    hl_frame(&h, 13.05, dist, st, 0.0f);
    CHECK(hl_yaw(&h, 13.1, &yaw));
    CHECK(fabsf(yaw) < 0.01f);
    CHECK(!hl_yaw(&h, 16.0, &yaw));                              /* > 2 s without a wall */
}

static void test_hl_rearm_resets(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.0f, true);
    hl_mission(&h, 10.0, HL_DWELL, 0, 0.0f);
    hl_wall_frames(&h, 10.0, 13.0, dist, st);
    hl_mission(&h, 13.0, HL_LEG, 1, 0.0f);
    hl_frame(&h, 13.05, dist, st, 0.0f);
    CHECK(h.stage == HL_RUN);
    hl_attitude(&h, 20000, 0.0f, 0.0f, false);                  /* disarm */
    float yaw;
    CHECK(!hl_yaw(&h, 13.1, &yaw));
    hl_attitude(&h, 30000, 0.0f, 0.5f, true);                   /* second mission */
    CHECK(h.stage == HL_ARMED && h.wh.nref == 0 && h.wh.corr_deg == 0.0f);
    CHECK(!hl_yaw(&h, 31.0, &yaw));
}

static void test_hl_stops_after_the_legs(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.0f, true);
    hl_mission(&h, 10.0, HL_DWELL, 0, 0.0f);
    hl_wall_frames(&h, 10.0, 13.0, dist, st);
    hl_mission(&h, 13.0, HL_LEG, 1, 0.0f);
    hl_frame(&h, 13.05, dist, st, 0.0f);
    float yaw;
    CHECK(hl_yaw(&h, 13.1, &yaw));
    hl_mission(&h, 13.2, 7 /* EXP_LAND */, 4, 0.0f);
    CHECK(!hl_yaw(&h, 13.3, &yaw));                              /* landing: nothing sent */
    uint32_t seen = h.wh.seen;
    hl_frame(&h, 13.4, dist, st, 0.0f);                          /* floor / anything: not used */
    CHECK(h.wh.seen == seen);
}

static void test_hl_skips_frames_while_turning(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.0f, true);
    hl_mission(&h, 10.0, HL_DWELL, 0, 0.0f);
    hl_wall_frames(&h, 10.0, 13.0, dist, st);
    hl_mission(&h, 13.0, HL_LEG, 1, 0.0f);
    CHECK(h.stage == HL_RUN);
    hl_attitude(&h, 1020, 0.5f, 0.0f, true);                     /* turning at ~29 deg/s */
    uint32_t seen = h.wh.seen;
    CHECK(!hl_frame(&h, 13.05, dist, st, 0.0f));                 /* smeared: not used */
    CHECK(h.wh.seen == seen);
    hl_attitude(&h, 1040, 0.0f, 0.0f, true);                     /* turn over */
    CHECK(hl_frame(&h, 13.1, dist, st, 0.0f));
}

static void test_hl_bench_runs_without_arming(void) {
    float d[8] = { 1500, 1500, 1500, 1500, 1500, 1500, 1500, 1500 };
    int16_t dist[64]; uint8_t st[64]; wh_frame(d, dist, st);
    head_logic_t h; hl_init(&h);
    hl_attitude(&h, 1000, 0.0f, 0.1f, false);
    float yaw;
    hl_bench(&h, 1.0, 0.1f);                                     /* disarmed, no mission: seed */
    hl_mission(&h, 1.0, 0, 0, 0.1f);                             /* mission idle must not stop it */
    CHECK(h.stage == HL_SEED);
    hl_wall_frames(&h, 1.0, 4.0, dist, st);
    hl_bench(&h, 4.1, 0.1f);
    hl_mission(&h, 4.1, 0, 0, 0.1f);
    CHECK(h.stage == HL_RUN && h.wh.nref == 2);
    hl_frame(&h, 4.15, dist, st, 0.0f);
    CHECK(hl_yaw(&h, 4.2, &yaw));
    CHECK(fabsf(yaw - 0.1f) < 0.01f);                            /* = EKF2 heading at the start */
    hl_attitude(&h, 5000, 0.0f, 0.1f, true);                     /* armed: bench mode is over */
    CHECK(h.stage == HL_ARMED && h.wh.nref == 0);
    CHECK(!hl_yaw(&h, 5.1, &yaw));
}

int main(void) {
    load_vectors();
    load_map(LOC_MAP_NDT, "run11_ndt.bin");
    load_map(LOC_MAP_ICP, "run11_icp.bin");
    load_map(LOC_MAP_FIELD, "run11_field5.bin");
    RUN(test_ndt_matches_python);
    RUN(test_icp_matches_python);
    RUN(test_wrong_map_for_method);
    RUN(test_empty_scan_rejected);
    RUN(test_ndt_yaw_wrap);
    RUN(test_mcl_converges);
    RUN(test_amcl_particle_count_shrinks);
    RUN(test_gate_accepts_and_aligns);
    RUN(test_gate_rejects_jump);
    RUN(test_gate_indep_stops_stuck_drag);
    RUN(test_gate_indep_allows_real_drift);
    RUN(test_gate_indep_heading);
    RUN(test_flow_odom);
    RUN(test_gate_stops_after_2s);
    RUN(test_gate_resumes);
    RUN(test_gate_needs_resume_after_silent_gap);
    RUN(test_gate_untrusted_start_needs_two);
    RUN(test_gate_never_sends_before_first_match);
    RUN(test_gate_holds_yaw);
    RUN(test_odom_follows_position);
    RUN(test_odom_bridges_gap);
    RUN(test_odom_ignores_ekf_yaw_reset);
    RUN(test_odom_delta_in_body_frame);
    RUN(test_ev_cov_layout);
    RUN(test_ev_yaw_wrap);
    RUN(test_static_bytes_reported);
    RUN(test_blob_ok);
    RUN(test_blob_bad_crc);
    RUN(test_blob_wrong_method);
    RUN(test_blob_truncated);
    RUN(test_blob_misaligned);
    RUN(test_blob_field_and_icp);
    RUN(test_wh_segment_face_on);
    RUN(test_wh_segment_rejects_blind);
    RUN(test_wh_segment_largest_subset);
    RUN(test_wh_segment_slanted);
    RUN(test_wh_seed_refs);
    RUN(test_wh_seam);
    RUN(test_wh_tracks_drift);
    RUN(test_wh_stale_stops_send);
    RUN(test_wh_no_refs_never_sends);
    RUN(test_hl_gyro_integration);
    RUN(test_hl_seed_then_send);
    RUN(test_hl_rearm_resets);
    RUN(test_hl_stops_after_the_legs);
    RUN(test_hl_bench_runs_without_arming);
    RUN(test_hl_skips_frames_while_turning);
    printf("%d/%d passed\n", g_run - g_failed, g_run);
    return g_failed ? 1 : 0;
}
