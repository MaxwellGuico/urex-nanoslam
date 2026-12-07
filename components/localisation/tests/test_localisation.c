/* Host unit tests for components/localisation.
 *   cmake -S components/localisation -B /tmp/loc-build && cmake --build /tmp/loc-build
 *   ctest --test-dir /tmp/loc-build --output-on-failure
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "loc_types.h"
#include "map_loader.h"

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

int main(void) {
    RUN(test_blob_ok);
    RUN(test_blob_bad_crc);
    RUN(test_blob_wrong_method);
    RUN(test_blob_truncated);
    RUN(test_blob_misaligned);
    RUN(test_blob_field_and_icp);
    printf("%d/%d passed\n", g_run - g_failed, g_run);
    return g_failed ? 1 : 0;
}
