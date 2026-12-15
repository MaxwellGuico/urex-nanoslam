#pragma once
/* Sequencing of the wall-direction heading on the drone (main/head_task.c), kept
 * hardware-free so it runs in the host tests:
 *   arming      -> filter reset, psi = EKF2 heading, gyro integration starts
 *   first hover -> (mission DWELL, corner 0) psi re-anchored to EKF2's heading;
 *                  wall directions from 0.5 s in become the references
 *   leaving it  -> references fixed, every later wall segment corrects heading
 *   legs over   -> (mission leaves DWELL/LEG: landing, done, abort, pilot) nothing
 *                  more is used or sent; near the floor a segment can be the floor
 *   disarming   -> nothing is sent
 * Bench mode (hl_bench, CONFIG_HEAD_BENCH): disarmed, no mission: references from
 * HL_BENCH_SEED_S s after the first call, then RUN, so EKF2's acceptance can be
 * checked with the drone in hand. Arming ends bench mode (normal reset).
 * psi integrates PX4's yaw rate (ATTITUDE yawspeed) over PX4 time; it never reads
 * EKF2's heading after the hover, which our own yaw would otherwise feed back into. */
#include "wall_heading.h"

#define HL_PHASE_DWELL 5        /* experiment_task.h EXP_DWELL */
#define HL_PHASE_LEG   6        /* experiment_task.h EXP_LEG */
#define HL_BENCH_SEED_S 3.0
#define HL_SEED_DELAY_S 0.5
#define HL_MAX_ATT_GAP_MS 200
/* Frames while yawing faster than this are skipped: a 66 ms frame at 30 deg/s
 * (yaw-to-travel corner turns) smears a wall ~2 deg, a third of the 6 deg gate.
 * Hover yaw rate noise is well below it. */
#define HL_MAX_FRAME_YAW_RATE_DPS 10.0

typedef enum { HL_IDLE, HL_ARMED, HL_SEED, HL_RUN, HL_DONE } hl_stage_t;

typedef struct {
    wh_t wh;
    hl_stage_t stage;
    bool armed;
    double psi_deg;
    uint32_t att_ms;
    float yawspeed;          /* latest PX4 yaw rate, rad/s */
    double seed_t0;
    bool bench;
} head_logic_t;

void hl_init(head_logic_t *h);
/* Every new PX4 attitude: att_boot_ms (PX4 time), yaw rate (rad/s), EKF2 heading (rad). */
void hl_attitude(head_logic_t *h, uint32_t att_boot_ms, float yawspeed_rad_s, float ekf_heading_rad, bool armed);
/* Mission state (experiment_status()) at time t_s (ESP seconds). */
void hl_mission(head_logic_t *h, double t_s, uint8_t phase, uint8_t corner, float ekf_heading_rad);
/* One ToF sensor frame at t_s (ESP seconds). Returns true if it held a wall segment. */
bool hl_frame(head_logic_t *h, double t_s, const int16_t dist_mm[64], const uint8_t status[64],
              float sensor_yaw_deg);
/* Bench mode, call every loop in CONFIG_HEAD_BENCH builds (see above). */
void hl_bench(head_logic_t *h, double t_s, float ekf_heading_rad);
/* Heading to send to PX4 now (rad, (-pi, pi]), or false if nothing should be sent. */
bool hl_yaw(const head_logic_t *h, double t_s, float *yaw_rad);
