#pragma once

/* Drone -> laptop reports of the onboard map merge, UDP CONFIG_TEAMMERGE_REPORT_PORT
 * (little-endian, packed). Mirrored by laptop/team_receive.py: bump
 * TEAM_WIRE_VERSION on any change. The drones do not need the laptop. */

#include <stdint.h>

#include "scan.h"
#include "tm_link.h"

#define TEAM_WIRE_VERSION 2
#define TEAM_PKT_STATUS   0x30   /* once a second */
#define TEAM_PKT_EVENT    0x31   /* each keyframe, in the order it was merged */
#define TEAM_PKT_MAP      0x32   /* merged map, in pieces */
#define TEAM_MAP_PIECE    1024

enum { TEAM_EVENT_KEYFRAME = 1, TEAM_EVENT_RESET = 2 };
enum { TEAM_TEST_OFF, TEAM_TEST_WAITING, TEAM_TEST_RUNNING, TEAM_TEST_PASS, TEAM_TEST_FAIL };

typedef struct __attribute__((packed)) {
    uint8_t type, version, drone_id, slot;
    uint32_t run;
} team_header_t;

typedef struct __attribute__((packed)) {
    team_header_t hdr;
    uint32_t uptime_ms;
    uint16_t keyframes[TM_MAX_DRONES];
    uint8_t alive_mask, espnow_version, channel, selftest;
    uint32_t merge_avg_us, merge_max_us;   /* per keyframe, this run */
    uint32_t match_tried, match_used;
    uint32_t own_dropped, rx_dropped;      /* queues full */
    uint32_t tx, tx_failed, resent, rx, rx_gap, slot_conflict, peer_restarts;
    uint32_t internal_free, internal_min, psram_free, stack_free;
    uint16_t px4_gap_ms, tof_gap_ms;       /* oldest data seen in the last second */
    uint8_t tof_fresh_mask, armed, start_hold_s, reserved;
    uint32_t map_ms;                       /* last map redraw */
    uint32_t selftest_avg_us, selftest_max_us;
    uint16_t selftest_err_mm, selftest_err_mdeg;
    float corr[TM_MAX_DRONES][3];          /* newest correction per teammate */
    float sigma_m[TM_MAX_DRONES];
    float start[3];                        /* configured start box: N, E (m), heading (rad) */
    /* Wall heading (team_head.h); all 0 when it is not built in */
    uint8_t head_state, head_refs, head_sends, reserved2;
    float head_heading, head_px4;          /* rad; head_heading is valid in state ON */
    float head_corr_deg, head_ref_deg[2];
    uint32_t head_matched, head_seen;
} team_status_t;

typedef struct __attribute__((packed)) {
    team_header_t hdr;
    uint16_t seq, total;                   /* order of merging in this run */
    uint8_t kind, drone;
    uint16_t k;
    uint32_t merge_us;
    float placed[3];                       /* right after it was merged */
    float pose[3];                         /* as sent by its owner */
    float t_s;
    tm_link_frame_t frames[SCAN_NUM_FRAMES];
} team_event_t;

typedef struct __attribute__((packed)) {
    team_header_t hdr;
    uint32_t seq, offset, total;
    uint16_t cells_n, cells_e;
    float res, origin_n, origin_e;
    int8_t cells[TEAM_MAP_PIECE];          /* only the bytes in use are sent */
} team_map_t;

_Static_assert(sizeof(team_status_t) == 206, "status layout");
_Static_assert(sizeof(team_event_t) == 748, "event layout");
