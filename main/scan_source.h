#pragma once
/* One ToF scan: SCAN_NUM_FRAMES ring snapshots over SCAN_TIME_MS (400 ms),
 * each tagged with the drone's motion since the first frame (jump-free PX4
 * odometry, drone_state_t.slam_x/y + heading). Blocks for SCAN_TIME_MS. */

#include <stdint.h>

#include "scan.h"

typedef struct {
    uint64_t t_us;          /* ESP time of the sample */
    float x, y, heading;    /* jump-free PX4 odometry (slam_x/y), heading rad cw from north */
    float vn, ve;           /* EKF2 velocity NED, m/s */
    float yawspeed;         /* body yaw rate, rad/s */
    float z, roll, pitch;
} scan_source_sample_t;

typedef struct {
    scan_source_sample_t first;                      /* state when the scan started */
    scan_source_sample_t samples[SCAN_NUM_FRAMES];   /* state at each frame */
    int kept, stale, spin, rows;                     /* column counts (see slam_bridge logs) */
} scan_source_info_t;

/* info may be NULL. */
void scan_source_acquire(scan_t *scan, scan_source_info_t *info);
