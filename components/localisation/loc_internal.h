#pragma once
/* Shared helpers for the matchers (not part of the public interface). */
#include "localise.h"

/* Gauss-Newton limits, as laptop/localisation/localise_offline.py */
#define LOC_GN_ITERATIONS   30
#define LOC_GN_MAX_STEP_M   0.10f
#define LOC_GN_MAX_STEP_RAD 0.05f
#define LOC_GN_CONVERGED    1e-4f
#define LOC_MIN_MATCHED_FRAC 0.5f

/* Covariance floors: the matchers' own estimates are optimistic (they assume
 * independent points); EKF2 gets at least these. */
#define LOC_COV_FLOOR_XY    (0.03f * 0.03f)
#define LOC_COV_FLOOR_YAW   (0.0175f * 0.0175f)   /* 1 deg */

void ndt_bind(const loc_map_t *map);
void ndt_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_result_t *out);
void icp_bind(const loc_map_t *map);
void icp_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_result_t *out);
void mcl_bind(const loc_map_t *map, bool adaptive);
void mcl_reset(loc_pose_t start, float spread_xy, float spread_yaw, uint32_t seed);
void mcl_localise(const loc_pt_t *body, int n, loc_pose_t odom_delta, loc_result_t *out);
int  mcl_particle_count(void);
size_t icp_static_bytes(void);
size_t mcl_static_bytes(void);

/* Solve A x = b for symmetric 3x3 A (double internally). false if singular. */
bool loc_solve3(const float A[3][3], const float b[3], float x[3]);
/* Inverse of symmetric 3x3 A. false if singular. */
bool loc_inv3(const float A[3][3], float out[3][3]);
/* Smallest / largest eigenvalue ratio of the 2x2 block A[0..1][0..1]. */
float loc_condition2(const float A[3][3]);
/* Symmetrise and apply the floors above. */
void loc_cov_finish(float cov[3][3]);
/* Clamp a Gauss-Newton step and apply it. Returns true once converged. */
bool loc_gn_step(loc_pose_t *pose, float delta[3]);
