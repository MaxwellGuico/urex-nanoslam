#pragma once
/* Gating and map<-odom alignment.
 *   guess = map_T_odom (+) odom
 * An accepted match moves map_T_odom so the guess lands on the match. A match
 * is passed on to PX4 only if the matcher accepted it and it is within
 * max_jump of the guess. After lost_after_us without a passed match the gate
 * stops sending (EKF2 falls back to flow); it resumes after resume_after
 * consecutive good matches. */
#include "localise.h"

typedef struct {
    float max_jump_m;       /* 0.3 */
    float max_jump_rad;     /* 10 deg */
    uint64_t lost_after_us; /* 2 s */
    uint8_t resume_after;   /* 2 */
} loc_gate_cfg_t;

typedef struct {
    loc_pose_t map_T_odom;
    uint64_t last_ok_us;
    uint16_t rejected_in_row;
    uint8_t good_in_row;
    bool sending;
    uint32_t accepted, rejected, sent;
} loc_gate_t;

loc_gate_cfg_t loc_gate_default(void);
void loc_gate_init(loc_gate_t *g, loc_pose_t map_T_odom, uint64_t now_us);
loc_pose_t loc_gate_guess(const loc_gate_t *g, loc_pose_t odom);
/* Updates r->accept (matcher verdict AND jump check). Returns true if the pose
 * should be sent to PX4 now. */
bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, loc_result_t *r, uint64_t now_us);
