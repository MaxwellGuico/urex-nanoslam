/*
 * Keyframe exchange between the drones' merges, over any broadcast link that
 * may lose packets (ESP-NOW on the drone: main/team_task.c).
 *
 *   - Each keyframe is broadcast once when it is recorded (one 750 B packet).
 *   - Every packet says which run the sender is on and how many keyframes it
 *     holds from each teammate. A sender that sees a live teammate lagging
 *     sends again from the first one missing. Receivers confirm at the next
 *     tick, so nothing is repeated without need.
 *   - A receiver takes a teammate's keyframes strictly in order, so the merge
 *     always has an unbroken chain. Anything else is dropped and sent again.
 *   - A new run id (reboot, or a new arming) makes the receivers forget that
 *     drone's old keyframes and start from 0.
 *
 * Pure C, no clock or radio calls. Not thread-safe: use it from one task.
 */
#ifndef TM_LINK_H
#define TM_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "teammerge.h"

#define TM_LINK_MAGIC        0x4D54u /* "TM" */
#define TM_LINK_VERSION      1
#define TM_LINK_HEARTBEAT_MS 500
#define TM_LINK_ALIVE_MS     3000    /* a teammate is live if heard this recently */
#define TM_LINK_RESEND_MS    250     /* pause between bursts of repeats */
#define TM_LINK_RESEND_BURST 3

enum { TM_LINK_STATUS = 1, TM_LINK_KEYFRAME = 2 };

typedef struct __attribute__((packed)) {
    uint32_t run;              /* that drone's run, 0 = never heard */
    uint16_t have;             /* keyframes 0 .. have-1 received */
} tm_link_ack_t;

typedef struct __attribute__((packed)) {
    uint16_t magic;
    uint8_t version, type;
    uint8_t group;             /* other teams' drones are ignored */
    uint8_t from;              /* sender's slot, 0 .. TM_MAX_DRONES-1 */
    uint16_t count;            /* keyframes the sender has recorded */
    uint32_t run;              /* sender's run, never 0 */
    tm_link_ack_t ack[TM_MAX_DRONES];
} tm_link_header_t;

typedef struct __attribute__((packed)) {
    float dx, dy, dyaw;
    int16_t dists[SCAN_NUM_DIRS][SCAN_NUM_COLS];
} tm_link_frame_t;

typedef struct __attribute__((packed)) {
    tm_link_header_t hdr;
    uint16_t index, reserved;
    float pose[3];             /* shared start frame: north, east, yaw */
    float t_s;                 /* sender's clock */
    tm_link_frame_t frames[SCAN_NUM_FRAMES];
} tm_link_keyframe_t;

_Static_assert(sizeof(tm_link_header_t) == 30, "link header layout");
_Static_assert(sizeof(tm_link_keyframe_t) == 750, "link keyframe layout");
#define TM_LINK_MAX_PACKET sizeof(tm_link_keyframe_t)

typedef struct {
    void *ctx;
    /* Broadcast one packet; false = could not queue it, try later */
    bool (*send)(void *ctx, const void *data, size_t len);
    /* Copy one of my own keyframes for sending */
    bool (*get_own)(void *ctx, int index, tm_pose_t *pose, scan_t *scan, float *t_s);
    /* A teammate started a new run: forget its keyframes */
    void (*on_reset)(void *ctx, uint8_t drone);
    /* Next keyframe of a teammate, in order. false = not stored, send again */
    bool (*on_keyframe)(void *ctx, uint8_t drone, int index, const tm_pose_t *pose,
                        const scan_t *scan, float t_s);
} tm_link_ops_t;

typedef struct {
    uint32_t run;              /* 0 until first heard */
    uint16_t have;             /* stored from it, in order */
    uint16_t its_count;        /* it says it has recorded this many */
    uint16_t has_of_mine;      /* it says it holds this many of my current run */
    uint32_t last_heard_ms;
} tm_link_peer_t;

typedef struct {
    uint32_t tx, tx_failed, resent;
    uint32_t rx, rx_bad;       /* not ours: wrong size, magic, version, group */
    uint32_t rx_duplicate, rx_gap; /* keyframes out of order */
    uint32_t slot_conflict;    /* another drone uses my slot number */
    uint32_t peer_restarts;
} tm_link_stats_t;

typedef struct {
    tm_link_ops_t ops;
    uint8_t self, group;
    uint32_t run;
    uint16_t count;            /* my keyframes */
    uint16_t sent;             /* my keyframes broadcast at least once */
    uint32_t last_tx_ms, last_resend_ms;
    bool ack_due;              /* tell the teammates what I now hold */
    tm_link_peer_t peer[TM_MAX_DRONES];
    tm_link_stats_t stats;
    tm_link_keyframe_t pkt;
    scan_t scan;
} tm_link_t;

/* run: any non-zero number that differs from this drone's earlier runs */
void tm_link_init(tm_link_t *l, uint8_t self, uint8_t group, uint32_t run, const tm_link_ops_t *ops);
/* I started over: my keyframes begin at 0 again */
void tm_link_new_run(tm_link_t *l, uint32_t run);
/* I now have this many keyframes (0 .. count-1) */
void tm_link_set_count(tm_link_t *l, uint16_t count);
/* A packet arrived */
void tm_link_receive(tm_link_t *l, const void *data, size_t len, uint32_t now_ms);
/* Call every ~20-100 ms: sends what is due */
void tm_link_tick(tm_link_t *l, uint32_t now_ms);
bool tm_link_peer_alive(const tm_link_t *l, uint8_t drone, uint32_t now_ms);

#endif /* TM_LINK_H */
