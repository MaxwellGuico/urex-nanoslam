#pragma once
/* One interface for every onboard localisation method:
 *   localise(scan, guess) -> pose + covariance + accept flag
 * Body points are the scan in the drone's body frame at the scan's reference
 * time (x forward, y right, metres); poses are map-frame NED. */

#include "loc_types.h"

#define LOC_MAX_POINTS 320      /* POINTS_IN_SCAN */
#define LOC_MIN_POINTS 12       /* fewer: not attempted */

typedef enum { LOC_METHOD_NDT = 0, LOC_METHOD_ICP, LOC_METHOD_MCL, LOC_METHOD_AMCL } loc_method_t;

typedef enum {
    LOC_ST_OK = 0,
    LOC_ST_TOO_FEW_POINTS,
    LOC_ST_LOW_OVERLAP,     /* < 50 % of the scan matched the map */
    LOC_ST_NOT_CONVERGED,
    LOC_ST_UNOBSERVABLE,    /* e.g. one straight wall: sliding along it is free */
    LOC_ST_SPREAD,          /* MCL: particles too spread out */
    LOC_ST_NO_MAP,
    LOC_ST_WAIT_INIT,       /* loc_task: no fix yet (on the ground, or before the in-air init) */
} loc_status_t;

typedef struct {
    loc_pose_t pose;        /* map frame */
    float cov[3][3];        /* x, y, yaw */
    float score;            /* NDT/ICP: matched fraction; MCL: mean field likelihood (0..1) */
    uint16_t n, matched;
    uint16_t iterations;    /* NDT/ICP: Gauss-Newton steps; MCL: particle count */
    loc_status_t status;
    bool accept;            /* matcher's own verdict; loc_gate adds jump checks */
    uint32_t us;            /* filled by the caller (time per scan) */
} loc_result_t;

/* Select the method and its map (the map must match: NDT -> LOC_MAP_NDT,
 * ICP -> LOC_MAP_ICP, MCL/AMCL -> LOC_MAP_FIELD). */
loc_err_t loc_init(loc_method_t method, const loc_map_t *map);

/* MCL/AMCL: spawn particles around `start` (Gaussian, spread in m / rad).
 * NDT/ICP: no-op. */
void loc_reset(loc_pose_t start, float spread_xy, float spread_yaw, uint32_t seed);

/* Match one scan. guess: predicted map pose (NDT/ICP start point). odom_delta:
 * motion since the previous call in the previous body frame (MCL prediction). */
void loc_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_pose_t odom_delta,
                  loc_result_t *out);

loc_method_t loc_method(void);
const char *loc_method_name(loc_method_t method);
const char *loc_status_name(loc_status_t status);

/* Bytes of static (.bss) working memory used by all matchers (internal RAM). */
size_t loc_static_bytes(void);

/* MCL internals, exposed for tests and logging */
int loc_mcl_particle_count(void);
