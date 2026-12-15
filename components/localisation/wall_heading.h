#pragma once
/* Heading from the direction of straight walls (docs/superpowers/specs/
 * 2026-12-15-wall-heading-design.md).
 *
 * wh_segment(): one ToF sensor frame (8x8) -> a straight wall segment, if any:
 *   columns as scan.c (centre rows 2-5, status 5/9, 300-2500 mm, >= 2 rows within
 *   100 mm, median); points (r + lens, r * tan(col angle)) in the sensor frame
 *   (x along the axis, y to the right); the largest subset within WH_INLIER_M of a
 *   line through two columns; >= WH_MIN_COLS columns, rms <= WH_MAX_RMS_M, span
 *   >= WH_MIN_SPAN_M. Direction = sensor heading + direction in the sensor frame,
 *   degrees clockwise from the nose, mod 180.
 *
 * Filter: references = wall directions seen in the first hover (in the psi frame,
 * psi = the caller's gyro heading); later segments pull the correction c toward
 * the nearest reference; a drift rate is learned. Heading = psi + c.
 * All angles in degrees, times in seconds. */
#include <stdbool.h>
#include <stdint.h>

#define WH_LENS_M     0.037f
#define WH_MIN_MM     300
#define WH_MAX_MM     2500
#define WH_ROW_SPREAD_MM 100
#define WH_INLIER_M   0.03f
#define WH_MIN_COLS   5
#define WH_MAX_RMS_M  0.02f
#define WH_MIN_SPAN_M 0.3f
#define WH_MAX_REFS   4
#define WH_MAX_CLUSTERS 16

typedef struct { float dir_deg; float span_m; float dist_m; int cols; } wh_segment_t;

bool wh_segment(const int16_t dist_mm[64], const uint8_t status[64], float sensor_yaw_deg, wh_segment_t *out);

typedef struct {
    float cluster_deg;     /* 8: seed directions within this join a cluster */
    float min_ref_count;   /* 10 segments */
    float min_ref_share;   /* 0.2 of the largest cluster */
    float ref_sep_deg;     /* 20: a reference this close to a stronger one is dropped */
    float assoc_deg;       /* 6: segments farther from every reference are ignored */
    float clip_deg;        /* 3 */
    float k;               /* 0.01 per segment */
    float ki;              /* 0.0002 per segment (rate, deg/s per deg) */
    float rate_max_dps;    /* 0.3 */
    float stale_s;         /* 2: no match for this long -> stop sending, decay the rate */
    float decay_tau_s;     /* 5 */
} wh_cfg_t;

wh_cfg_t wh_default_cfg(void);

typedef struct {
    wh_cfg_t cfg;
    /* seed clusters: doubled-angle sums */
    int ncl;
    float cl_s[WH_MAX_CLUSTERS], cl_c[WH_MAX_CLUSTERS];
    int cl_n[WH_MAX_CLUSTERS];
    /* references */
    int nref;
    float ref_deg[WH_MAX_REFS];
    int ref_n[WH_MAX_REFS];
    /* state */
    float corr_deg, rate_dps;
    double t_last, t_last_match;
    bool started, any_match;
    uint32_t matched, seen;
} wh_t;

void  wh_init(wh_t *w, const wh_cfg_t *c);
void  wh_seed_add(wh_t *w, float dir_deg);
int   wh_seed_finish(wh_t *w);
/* dir_deg: segment direction in the psi frame (body direction + psi), without the
 * correction. Advances time to t_s. Returns true if it matched a reference
 * (innov_deg, if not NULL, gets the innovation before clipping; 0 otherwise). */
bool  wh_observe(wh_t *w, double t_s, float dir_deg, float *innov_deg);
void  wh_advance(wh_t *w, double t_s);
bool  wh_should_send(const wh_t *w, double t_s);
float wh_wrap180(float a);   /* to [-90, 90) */
