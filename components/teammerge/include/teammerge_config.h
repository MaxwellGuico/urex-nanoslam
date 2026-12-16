/*
 * Tuning for the three-drone map merge (components/teammerge).
 *
 * Map resolution and the map's area are not here: they are in
 * config/map_config.h, the one file to edit for those.
 */

#ifndef TEAMMERGE_CONFIG_H
#define TEAMMERGE_CONFIG_H

/* ---- Sizes --------------------------------------------------------------- */

/* Drones in the team, this one included (ids 0 .. TM_MAX_DRONES-1) */
#define TM_MAX_DRONES               3
/* Keyframes kept per drone. 10 min at one per 1.5 s is 400. Each costs
 * ~730 B (scan + pose) plus 132 B of solver state per teammate, in PSRAM:
 * 512 x 3 drones = 1.3 MB. */
#define TM_MAX_KEYFRAMES            512
/* Accepted scan matches kept per teammate */
#define TM_MAX_MATCHES              1024

/* ---- How well the start poses are known ---------------------------------- */

/* Measured start position and heading of each drone (1 sigma). The merge
 * locks on reliably up to ~0.2 m of start error (real flights 18-24, 39-40). */
#define TM_START_SIGMA_XY_M         0.10f
#define TM_START_SIGMA_YAW_DEG      3.0f

/* ---- How fast a teammate's frame drifts against mine (1 sigma) ---------- */

/* Random walk between consecutive keyframes: grows with the distance the
 * teammate flew (flow scale error) and with time (gyro bias, hover drift). */
#define TM_DRIFT_XY_PER_SQRT_M      0.05f
#define TM_DRIFT_XY_PER_SQRT_S      0.005f
#define TM_DRIFT_YAW_DEG_PER_SQRT_M 0.10f
#define TM_DRIFT_YAW_DEG_PER_SQRT_S 0.10f

/* ---- Scan matching between drones ---------------------------------------- */

/* Candidate keyframes: closer than this (placed with the current estimate) */
#define TM_MATCH_MAX_DIST_M         1.5f
/* ...and headings within this. Off (pi): the ring sees all round, so two
 * drones facing different ways still see the same walls. The loop-closure
 * value in slam.c (0.8 rad) blocked a teammate flying 90 deg to this drone. */
#define TM_MATCH_MAX_DYAW_RAD       3.1416f
/* Fewer ToF points than this in either scan: not tried */
#define TM_MATCH_MIN_POINTS         15
/* A match may move the teammate keyframe at most this far (as slam.c) */
#define TM_MATCH_MAX_CORR_M         0.30f
#define TM_MATCH_MAX_CORR_RAD       0.2618f
/* ...unless the estimate is less certain than that: then up to 3 sigma, at
 * most this far, with a first ICP pass that pairs points that far apart.
 * Drones that drift apart before they first meet need it (the plain 0.25 m
 * ICP pairing could not lock on in the simulator). */
#define TM_MATCH_COARSE_MAX_M       0.80f
/* Accuracy of one accepted match (1 sigma) */
#define TM_MATCH_SIGMA_XY_M         0.05f
#define TM_MATCH_SIGMA_YAW_DEG      2.0f
/* Reject a match this unlikely given the current estimate (chi-square, 3
 * dof: 16 = 0.1 % false rejection) */
#define TM_MATCH_GATE_CHI2          16.0f
/* At most this many matches per teammate keyframe (avoids counting the same
 * overlap many times over) */
#define TM_MAX_MATCHES_PER_KF       2

/* ---- Second chances (tm_refine) ------------------------------------------- */

/* A keyframe that found no partner when it arrived is tried again later, when
 * the estimate has moved at least this much or a nearer partner exists. With
 * late radio arrivals, flights 39/40 otherwise sometimes failed to line up. */
#define TM_REFINE_MOVED_M           0.05f
#define TM_REFINE_MOVED_DEG         2.0f
/* ...or, if it has all its matches, when a partner this much nearer than its
 * farthest one exists */
#define TM_REFINE_NEARER            0.7f
/* Keyframes looked at per call, which bounds the time without an ICP */
#define TM_REFINE_LOOK              16
/* tm_refine() calls after each keyframe added. Real flights in 300 random
 * arrival orders: the share of 39/40 orders ending below 80 % wall agreement
 * was 26 % with 0 calls, 8 % with 2, 7 % with 4, 3 % with 8; the other groups
 * stayed at or under 0.2 %. Predicted cost: about 15 to 25 ms per keyframe. */
#define TM_REFINE_PER_KEYFRAME      8

/* ---- Solver -------------------------------------------------------------- */

/* Relinearisation passes per solve (the problem is nearly linear) */
#define TM_SOLVE_ITERS              2
/* Matches further out than this (chi-square) are down-weighted (Huber) */
#define TM_HUBER_CHI2               9.0f

#endif /* TEAMMERGE_CONFIG_H */
