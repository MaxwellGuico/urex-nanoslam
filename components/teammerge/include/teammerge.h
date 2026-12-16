/*
 * Three-drone map merge, run on every drone.
 *
 * Every drone keeps its own keyframes (pose + 400 ms ToF scan, as recorded
 * for NanoSLAM) and the keyframes its teammates broadcast. Its merged map is
 * its own keyframes where they are, plus each teammate keyframe moved by a
 * small correction (x, y, heading) that says where the teammate's frame sits
 * in this drone's map.
 *
 *   - All drones start from measured poses in one shared frame, so every
 *     correction starts at zero with the start-pose uncertainty.
 *   - The correction drifts slowly (flow scale error, gyro bias): it is a
 *     random walk along the teammate's keyframes.
 *   - Where the two drones saw the same walls, ICP between a teammate
 *     keyframe and one of this drone's keyframes measures the correction
 *     at that keyframe. Both directions are used: the teammate's new
 *     keyframe against this drone's map, and this drone's new keyframe
 *     against the teammate's earlier keyframes.
 *   - The corrections along each teammate's keyframes are solved together
 *     (Kalman filter forward, RTS smoother back), so a match also corrects
 *     the keyframes just before and after it. Cost is linear in keyframes.
 *
 * Nothing here is shared between the teammates' solves, so with three drones
 * each drone solves two small independent chains.
 *
 * Frames: NED, metres, yaw clockwise from north in radians, as in
 * components/nanoslam. Pure C, float only, no ESP-IDF calls except the
 * allocation and logging shims in nanoslam_port.h. Not thread-safe: call
 * from one task.
 */

#ifndef TEAMMERGE_H
#define TEAMMERGE_H

#include <stdbool.h>
#include <stdint.h>

#include "scan.h"
#include "teammerge_config.h"

typedef struct {
    float x, y, yaw;
} tm_pose_t;

typedef struct {
    /* false: corrections stay zero (the maps are overlaid on the measured
     * start poses only) */
    bool match;
    /* false: each keyframe keeps the correction known when it arrived, as an
     * online filter would; true: later matches also correct earlier
     * keyframes (better for the recorded map) */
    bool smooth;
    /* false: only teammates' new keyframes are matched against my map */
    bool match_own_new;
} tm_options_t;

typedef struct {
    uint32_t keyframes[TM_MAX_DRONES];
    uint32_t dropped;          /* keyframes refused: store full or bad drone id */
    uint32_t match_tried;      /* ICP runs */
    uint32_t match_icp_ok;     /* ...that ICP accepted */
    uint32_t icp_rejects[8];   /* ...that ICP refused, by icp_line_status_t */
    uint32_t match_too_far;    /* ...rejected: correction above the limits */
    uint32_t match_gated;      /* ...rejected: inconsistent with the estimate */
    uint32_t match_used;       /* ...used */
    uint32_t solves;
    uint64_t icp_us;           /* time spent in ICP (this machine) */
    uint64_t solve_us;         /* time spent solving */
    uint64_t icp_checks;       /* ICP point-pair distance checks by this merge
                                  (host builds with ICP_LINE_COUNT_OPS; else 0) */
} tm_stats_t;

typedef struct tm_ctx tm_ctx_t;

tm_options_t tm_default_options(void);

/* self: this drone's id, 0 .. TM_MAX_DRONES-1. Allocates ~1.3 MB (PSRAM on
 * the drone). Returns NULL if out of memory. */
tm_ctx_t *tm_create(uint8_t self, const tm_options_t *options);
void tm_destroy(tm_ctx_t *tm);

/* Add a keyframe: this drone's own (drone == self) or one received from a
 * teammate. pose is in the owner's frame, scan as recorded by slam_bridge.c
 * (frames' dx, dy, dyaw relative to frame 0, which is at pose). Runs at most
 * one ICP per teammate. Returns the keyframe's index for that drone, or -1. */
int tm_add_keyframe(tm_ctx_t *tm, uint8_t drone, const tm_pose_t *pose,
                    const scan_t *scan, float t_s);

/* Replace a stored keyframe pose, e.g. after the owner's SLAM pass moved it */
bool tm_set_pose(tm_ctx_t *tm, uint8_t drone, int k, const tm_pose_t *pose);

/* Use spare time: look for one teammate keyframe that deserves another match
 * attempt, and run it. At most one ICP. Returns false if it ran none. */
bool tm_refine(tm_ctx_t *tm);

/* Copy of a stored keyframe, pose in the owner's frame. Any output may be NULL. */
bool tm_get_keyframe(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *pose,
                     scan_t *scan, float *t_s);

/* Forget a drone's keyframes because it started a new run. For this drone
 * (self) the teammates' keyframes stay but go back to their start poses. */
void tm_reset_drone(tm_ctx_t *tm, uint8_t drone);

int tm_keyframe_count(const tm_ctx_t *tm, uint8_t drone);
uint8_t tm_self(const tm_ctx_t *tm);

/* Keyframe k of a drone as placed in this drone's merged map */
bool tm_placed_pose(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *out);

/* Correction applied to keyframe k of a teammate (x, y, yaw about the map
 * origin, so placed = correction (+) pose) and its 1-sigma uncertainty, the
 * yaw sigma in radians and the x/y sigma at the keyframe's position. */
bool tm_correction(const tm_ctx_t *tm, uint8_t drone, int k, tm_pose_t *corr,
                   float sigma[3]);

/* World points of keyframe k as placed in the merged map. points must hold
 * POINTS_IN_SCAN items. */
bool tm_placed_points(const tm_ctx_t *tm, uint8_t drone, int k, icp_points_t *points);

const tm_stats_t *tm_get_stats(const tm_ctx_t *tm);

/* ---- Merged map (config/map_config.h) ------------------------------------ */

/* Redraw the merged occupancy grid from every stored keyframe at its current
 * placement. ~20 M cell updates for 3 x 400 keyframes at 5 cm: do it every
 * few seconds or at the end, not every keyframe. false if out of memory. */
bool tm_map_render(tm_ctx_t *tm);

/* Log-odds in tenths, row-major [north][east], cell (0, 0) at
 * MAP_ORIGIN_N_M, MAP_ORIGIN_E_M. NULL before the first render. */
const int8_t *tm_map(const tm_ctx_t *tm, int *cells_n, int *cells_e);

/* 1 wall, 0 free, -1 unknown, using MAP_OCCUPIED_P / MAP_FREE_P */
int tm_map_cell_state(int8_t log_odds_tenths);

#endif /* TEAMMERGE_H */
