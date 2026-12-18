#pragma once
/* Initial fix in the air (all methods).
 *
 * The map was built at hover altitude, so the first fix is taken in the first
 * hover after takeoff, not on the ground (where the ring sees ~30 points and
 * no mapped walls). One 60-point scan does not pin the pose down, so the
 * settled hover's scans are stacked into one cloud (through odometry; the
 * drone is nearly still) and that cloud is matched.
 *
 * The drone drifts off the start box while it climbs and EKF2 does not see
 * all of it, so the prior (start box + odometry since arming) is searched
 * over a wider window than the old ground init: +-0.4 m, +-10 deg. */
#include "localise.h"

#define LOC_INIT_SCANS          5       /* scans stacked (~2 s at 400 ms) */
#define LOC_INIT_SETTLED_MS     3000    /* hover stable this long before stacking */
#define LOC_INIT_XY_HALF_M      0.4f
#define LOC_INIT_XY_STEP_M      0.2f
#define LOC_INIT_YAW_HALF_RAD   (10.0f * 3.14159265f / 180.0f)
#define LOC_INIT_YAW_STEP_RAD   (2.5f * 3.14159265f / 180.0f)
#define LOC_INIT_NDT_YAW_HALF_RAD (5.0f * 3.14159265f / 180.0f)   /* NDT: heading-only search */
#define LOC_INIT_MCL_SPREAD_M   0.25f
#define LOC_INIT_MCL_ROUNDS     10

typedef struct {
    loc_pt_t pts[LOC_MAX_POINTS];   /* odometry frame */
    int n;
    int scans;
    loc_pose_t last_odom;           /* odometry of the newest stacked scan */
} loc_init_stack_t;

typedef struct {
    loc_pose_t prior;       /* search centre, map frame, at last_odom */
    loc_pose_t pose;        /* chosen fix, map frame, at last_odom */
    float score;
    uint16_t n;             /* points matched */
    uint16_t candidates, accepted;
    bool ok;
} loc_init_result_t;

void loc_init_stack_reset(loc_init_stack_t *s);
/* Add one scan (body points at odometry pose `odom`). Points beyond
 * LOC_MAX_POINTS are dropped evenly (every k-th) so each scan contributes. */
void loc_init_stack_add(loc_init_stack_t *s, const loc_pt_t *body, int n, loc_pose_t odom);
static inline bool loc_init_stack_full(const loc_init_stack_t *s) { return s->scans >= LOC_INIT_SCANS; }

/* Match the stacked cloud around prior (map pose at s->last_odom) with the
 * method selected by loc_init(). NDT/ICP: grid search, the accepted match with
 * the best score wins. MCL/AMCL: particles spread around prior, a few rounds
 * on the cloud. */
void loc_init_search(const loc_init_stack_t *s, loc_pose_t prior, uint32_t seed, loc_init_result_t *out);
