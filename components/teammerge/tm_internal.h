/* Private to components/teammerge: the context layout shared by teammerge.c
 * and tm_map.c. */

#ifndef TM_INTERNAL_H
#define TM_INTERNAL_H

#include "teammerge.h"

typedef struct {
    tm_pose_t pose;            /* in the owner's frame */
    float t_s;
    int16_t n_valid;           /* valid ToF columns */
    uint8_t n_matches;
    float c_arrival[3];        /* correction known when it arrived (filter) */
    int16_t tried_own;         /* last ICP partner, -1 = none, and the */
    float tried_c[3];          /* correction it started from */
    scan_t scan;
} tm_kf_t;

typedef struct {
    uint16_t k;                /* teammate keyframe */
    uint16_t own;              /* my keyframe it was matched against */
    int16_t next;              /* next match on the same k, -1 = none */
    float z[3];                /* teammate keyframe pose in my keyframe's frame */
} tm_match_t;

typedef struct {
    float c[3];                /* correction: placed = c (+) pose */
    float P[9];                /* its covariance */
    float xf[3], Pf[9], Pp[9]; /* forward pass: filtered and predicted */
} tm_node_t;

typedef struct {
    tm_node_t *node;           /* [TM_MAX_KEYFRAMES] */
    int16_t *first_match;      /* [TM_MAX_KEYFRAMES] head of each k's list */
    tm_match_t *match;         /* [TM_MAX_MATCHES] */
    int n_match;
} tm_chain_t;

/* Scratch space, allocated with the context (PSRAM on the drone: internal RAM
 * has only ~20 KB to spare in flight). ICP copies its input into its own
 * internal-RAM arrays, so this does not slow matching down. */
typedef struct {
    _Alignas(8) uint8_t q[POINTS_SIZEOF(POINTS_IN_SCAN)];
    _Alignas(8) uint8_t p[POINTS_SIZEOF(POINTS_IN_SCAN)];
    scan_t rot, one;
} tm_work_t;

struct tm_ctx {
    uint8_t self;
    tm_options_t opt;
    tm_kf_t *kf[TM_MAX_DRONES];
    int n_kf[TM_MAX_DRONES];
    tm_chain_t chain[TM_MAX_DRONES]; /* unused for self */
    int8_t *map;
    int map_n, map_e;
    tm_work_t *work;
    int refine_drone, refine_k; /* where tm_refine() continues */
    tm_stats_t stats;
};

/* The correction for keyframe k of a drone (zero for own keyframes) */
void tm_get_c(const tm_ctx_t *tm, int drone, int k, float c[3]);

/* scan with each frame's (dx, dy) rotated by yaw: teammate frame deltas are
 * in the teammate's frame */
void tm_rotate_frames(const scan_t *in, float yaw, scan_t *out);

#endif /* TM_INTERNAL_H */
