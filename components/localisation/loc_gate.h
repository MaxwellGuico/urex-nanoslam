#pragma once
/* Gating and map<-odom alignment.
 *   guess = map_T_odom (+) odom
 * An accepted match moves map_T_odom so the guess lands on the match. A match
 * is passed on to PX4 only if the matcher accepted it and it is within
 * max_jump of the guess. After lost_after_us without a passed match the gate
 * stops sending (EKF2 falls back to flow), whether those were rejected scans
 * or no scans at all; it resumes after resume_after consecutive good matches.
 *
 * With hold_yaw the map<-odom heading never moves after init (see the cfg).
 *
 * Independent-odometry check (2026-12-18). Each match may move the guess at most
 * max_jump, but on 18 Dec (SLAM map, T2) MCL/AMCL got "stuck" along a wall and
 * dozens of small accepted fixes dragged EKF2 ~3 m back (the drone flew 6 m
 * instead of 3); heading fixes 8-11 deg off turned it 16 deg. The odometry above
 * is EKF2's, which already holds those fixes, so it cannot catch this. With an
 * independent odometry (flow_odom.h: flow sensor + yaw rate, untouched by vision)
 * the gate also refuses a match whose total correction since the first update
 * exceeds what that odometry can drift: drift_xy_m + drift_xy_per_m x its path,
 * and drift_yaw_rad + drift_yaw_rad_per_s x time. 0 disables either part. */
#include "localise.h"

typedef struct {
    float max_jump_m;       /* 0.3 */
    float max_jump_rad;     /* 10 deg: heading disagreement with the guess */
    bool hold_yaw;          /* false (default): matches correct heading too. true: heading =
                             * odometry + the offset fixed at init, matches only correct position.
                             * Only for a drone whose EKF2 heading does not drift: Drone 8 flies
                             * compass-off and its gyro heading drifts (~0.1 deg/s). */
    uint64_t lost_after_us; /* 2 s */
    uint8_t resume_after;   /* 2 */
    /* Independent-odometry check. Flow scale is tuned to ~5 % (17 Dec) and the
     * yaw rate drifts ~0.1 deg/s: these leave a margin of about 2-3x. */
    float drift_xy_m;           /* 0.3 */
    float drift_xy_per_m;       /* 0.15 */
    float drift_yaw_rad;        /* 5 deg */
    float drift_yaw_rad_per_s;  /* 0.2 deg/s */
} loc_gate_cfg_t;

/* Independent odometry sample (flow_odom.h), at the scan's time */
typedef struct {
    loc_pose_t pose;
    float path_m;
} loc_indep_t;

typedef struct {
    loc_pose_t map_T_odom;
    uint64_t last_ok_us;
    uint16_t rejected_in_row;
    uint8_t good_in_row;
    uint8_t need;           /* good matches in a row needed before sending (re)starts */
    bool sending;
    uint32_t accepted, rejected, sent;
    /* Independent-odometry check */
    bool anchored;          /* map_T_ind0 set (first update with an independent odometry) */
    loc_pose_t map_T_ind0;  /* map <- independent odometry, at the anchor */
    float ind_path0;
    uint64_t anchor_us;
    uint32_t inconsistent;  /* matches refused by the check */
    loc_pose_t last_corr;   /* correction the last checked match would have meant */
} loc_gate_t;

loc_gate_cfg_t loc_gate_default(void);
/* trusted: map_T_odom comes from a successful ground init (one good match then
 * starts sending); otherwise it is only the configured start pose and
 * resume_after good matches are needed. */
void loc_gate_init(loc_gate_t *g, loc_pose_t map_T_odom, uint64_t now_us, bool trusted);
loc_pose_t loc_gate_guess(const loc_gate_t *g, loc_pose_t odom);
/* Updates r->accept (matcher verdict AND jump check). Returns true if the pose
 * should be sent to PX4 now. */
#define LOC_GATE_RESEED_AFTER 5   /* rejections in a row before MCL is re-seeded at the guess */
/* MCL/AMCL keep their own estimate and ignore the guess: after
 * LOC_GATE_RESEED_AFTER rejections in a row (and every as many after) they
 * must be re-seeded around the guess, or a filter that wandered off never
 * comes back. NDT/ICP start from the guess anyway. */
static inline bool loc_gate_should_reseed(const loc_gate_t *g) {
    return g->rejected_in_row > 0 && g->rejected_in_row % LOC_GATE_RESEED_AFTER == 0;
}
#define LOC_GATE_RESEED_XY_M   0.15f
#define LOC_GATE_RESEED_YAW_RAD 0.0524f   /* 3 deg: heading is held from odometry */
/* indep: the independent odometry at this scan, or NULL (no check, the gate as
 * before 18 Dec). */
bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, const loc_indep_t *indep,
                     loc_result_t *r, uint64_t now_us);
