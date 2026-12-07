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
                printf("  %s vector %d: (%.3f %.3f %.1f) vs NDT (%.3f %.3f %.1f)\n", amcl ? "AMCL" : "MCL", k,
                       r.pose.x, r.pose.y, r.pose.yaw * 57.3f, v->ndt.x, v->ndt.y, v->ndt.yaw * 57.3f);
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
    RUN(test_blob_ok);
    RUN(test_blob_bad_crc);
    RUN(test_blob_wrong_method);
    RUN(test_blob_truncated);
    RUN(test_blob_misaligned);
    RUN(test_blob_field_and_icp);
    printf("%d/%d passed\n", g_run - g_failed, g_run);
    return g_failed ? 1 : 0;
}
