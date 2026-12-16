#pragma once
/* When to run the wall-direction heading (components/localisation/head_logic.h)
 * on a drone that a pilot flies or a person carries, where there is no mission
 * to say "this is the first hover". Hardware-free, so it runs in host tests and
 * replays; the task glue is main/team_head.c.
 *
 *   WAIT      not yet lifted and held still, or started over
 *   REFS      lifted and still: collecting the wall directions (5 s)
 *   ON        correcting; heading can be sent to PX4
 *   NO_WALL   references exist, but no wall matched for 2 s: nothing is sent
 *   LOW       below 0.3 m, where a "wall" can be the floor: nothing used or sent
 *   CONFLICT  more than 20 deg from PX4's heading: one of the two is wrong, so
 *             nothing is sent until the next arming or power-on
 *
 * Arming, disarming, a PX4 restart or a gap in its attitude data starts over:
 * the gyro heading is not valid across them. A gap under a second does not
 * matter while the drone is not turning: the walls make up for it. */
#include "head_logic.h"

#define TM_HEAD_LIFT_M       0.40f
#define TM_HEAD_LOW_M        0.30f
#define TM_HEAD_STILL_MPS    0.20f
#define TM_HEAD_STILL_DPS    5.0f
#define TM_HEAD_REFS_S       5.0
#define TM_HEAD_CONFLICT_DEG 20.0f
#define TM_HEAD_MAX_GAP_MS   1000
#define TM_HEAD_GAP_DPS      10.0f

typedef enum {
    TM_HEAD_OFF, TM_HEAD_WAIT, TM_HEAD_REFS, TM_HEAD_ON, TM_HEAD_NO_WALL, TM_HEAD_LOW, TM_HEAD_CONFLICT
} tm_head_state_t;

/* PX4's latest estimate */
typedef struct {
    uint32_t att_ms;     /* PX4 time of the attitude */
    float yawspeed;      /* rad/s */
    float heading;       /* rad */
    float height_m;      /* above the take-off spot */
    float speed_mps;     /* horizontal */
    bool armed;
    bool fresh;          /* position and attitude are recent */
} tm_head_input_t;

typedef struct {
    head_logic_t hl;
    tm_head_state_t state;
    bool started, armed, low;
    uint32_t att_ms;
    float px4_heading, yawspeed;
    double still_since;
} tm_head_t;

void tm_head_init(tm_head_t *h);
/* Every loop, before tm_head_frame(). t_s: ESP seconds. */
void tm_head_update(tm_head_t *h, double t_s, const tm_head_input_t *in);
/* One 8x8 ToF frame. Returns true if it held a wall segment that was used. */
bool tm_head_frame(tm_head_t *h, double t_s, const int16_t dist_mm[64], const uint8_t status[64],
                   float sensor_yaw_deg);
/* Heading to send to PX4 now (rad, (-pi, pi]), or false if there is none. */
bool tm_head_yaw(tm_head_t *h, double t_s, float *yaw_rad);
