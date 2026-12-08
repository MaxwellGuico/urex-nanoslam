#pragma once
/* Gating and map<-odom alignment.
 *   guess = map_T_odom (+) odom
 * An accepted match moves map_T_odom so the guess lands on the match. A match
 * is passed on to PX4 only if the matcher accepted it and it is within
 * max_jump of the guess. After lost_after_us without a passed match the gate
 * stops sending (EKF2 falls back to flow), whether those were rejected scans
 * or no scans at all; it resumes after resume_after consecutive good matches.
 *
 * With hold_yaw the map<-odom heading never moves after init (see the cfg). */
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
} loc_gate_cfg_t;

typedef struct {
    loc_pose_t map_T_odom;
    uint64_t last_ok_us;
    uint16_t rejected_in_row;
    uint8_t good_in_row;
    uint8_t need;           /* good matches in a row needed before sending (re)starts */
    bool sending;
    uint32_t accepted, rejected, sent;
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
bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, loc_result_t *r, uint64_t now_us);
