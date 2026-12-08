#pragma once
/* Post-flight localisation log upload, drone -> laptop over UDP (little-endian,
 * packed). Mirrored by laptop/localisation/loc_receive.py; bump
 * LOC_UPLOAD_VERSION on any change. One upload = SUMMARY, one RECORD per scan,
 * END; repeated CONFIG_LOC_UPLOAD_REPEATS times. */

#include <stdint.h>

#include "scan.h"

#define LOC_UPLOAD_VERSION 1
#define LOC_PKT_SUMMARY    0x30
#define LOC_PKT_RECORD     0x31
#define LOC_PKT_END        0x32

typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;
    uint8_t  version;
    uint8_t  drone_id;
    uint8_t  reserved;
    uint32_t run_id;        /* ESP ms when the run (arming) started */
    uint16_t index;         /* packet index within this upload */
    uint16_t total;         /* packets in this upload */
} loc_upload_header_t;      /* 12 bytes */

typedef struct __attribute__((packed)) {
    loc_upload_header_t hdr;
    char     method[8];         /* "ndt", "icp", "mcl", "amcl" */
    char     map_file[32];
    uint32_t record_count;
    uint32_t dropped;           /* records lost because the log was full */
    uint8_t  sensor_count, columns, tof_hz, reserved;
    float    sensor_yaw_rad[SCAN_NUM_DIRS];
    float    sensor_offset_m;
    float    start_pose[3];     /* configured start-box pose in the map (NED) */
    float    init_pose[3];      /* map pose found by the ground init search */
    float    init_score;
    uint8_t  init_ok, reserved2[3];
    float    gate_max_jump_m, gate_max_jump_rad;
    uint32_t gate_lost_after_ms;
    uint32_t accepted, rejected, sent;
    /* RAM: internal vs PSRAM, bytes */
    uint32_t internal_total, internal_free_start, internal_free_min;
    uint32_t psram_total, psram_free_start, psram_free_min;
    uint32_t map_bytes;         /* map blob copy (PSRAM) */
    uint32_t log_bytes;         /* record buffer (PSRAM) */
    uint32_t static_bytes;      /* matcher static buffers (internal .bss) */
    uint32_t task_stack_size, task_stack_free_min;
} loc_upload_summary_t;

/* flags */
#define LOC_REC_ACCEPT   0x01   /* matcher + gate accepted */
#define LOC_REC_SENT     0x02   /* sent to PX4 as VISION_POSITION_ESTIMATE */
#define LOC_REC_SENDING  0x04   /* gate in sending state after this scan */
#define LOC_REC_ARMED    0x08
#define LOC_REC_INIT     0x10   /* in-air init search ran on this scan */
#define LOC_REC_INIT_STACK 0x20 /* scan stacked for the in-air init */
#define LOC_REC_RESEED   0x40   /* MCL/AMCL re-seeded around the guess after this scan */

typedef struct __attribute__((packed)) {
    float   dx, dy, dyaw;
    int16_t dists[SCAN_NUM_DIRS][SCAN_NUM_COLS];
} loc_upload_frame_t;           /* 140 bytes, as slam_upload_frame_t */

typedef struct __attribute__((packed)) {
    uint64_t t_us;          /* ESP time of the scan's reference (last frame) */
    uint32_t px4_boot_ms;   /* PX4 time_boot_ms of the last LOCAL_POSITION_NED */
    float    ekf[3];        /* EKF2 x, y (NED) and heading at the reference time */
    float    odom[3];       /* velocity-integrated odometry */
    float    guess[3];      /* map pose predicted from odometry */
    float    pose[3];       /* method's map pose */
    float    cov[6];        /* xx, xy, xyaw, yy, yyaw, yawyaw */
    float    score;
    uint16_t n, matched, iterations;
    uint8_t  status;        /* loc_status_t */
    uint8_t  flags;         /* LOC_REC_* */
    uint32_t match_us;      /* time per scan: matcher only */
    uint32_t latency_us;    /* reference time -> EV sent (0 if not sent) */
    uint8_t  phase, corner; /* experiment mission phase / corner (EXP_*) */
    uint16_t seq;           /* scan counter since boot */
    float    first[3];      /* jump-free odometry pose at the first frame (scan_extract_points origin) */
    loc_upload_frame_t frames[SCAN_NUM_FRAMES];
} loc_record_t;

typedef struct __attribute__((packed)) {
    loc_upload_header_t hdr;
    uint32_t seq;           /* record index within the run */
    loc_record_t rec;
} loc_upload_record_t;

typedef struct __attribute__((packed)) {
    loc_upload_header_t hdr;
    uint32_t record_count;
} loc_upload_end_t;

_Static_assert(sizeof(loc_upload_header_t) == 12, "loc header layout");
_Static_assert(sizeof(loc_upload_frame_t) == 140, "loc frame layout");
_Static_assert(sizeof(loc_record_t) == 820, "loc record layout");
_Static_assert(sizeof(loc_upload_summary_t) == 200, "loc summary layout (loc_protocol.SUMMARY)");
_Static_assert(sizeof(loc_upload_record_t) <= 1472, "record fits one datagram");
