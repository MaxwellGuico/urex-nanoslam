#pragma once
/* Sequencing of the wall-direction heading on the drone (main/head_task.c), kept
 * hardware-free so it runs in the host tests:
 *   arming      -> filter reset, psi = EKF2 heading, gyro integration starts
 *   first hover -> (mission DWELL, corner 0) psi re-anchored to EKF2's heading;
 *                  wall directions from 0.5 s in become the references
 *   leaving it  -> references fixed, every later wall segment corrects heading
 *   disarming   -> nothing is sent
 * psi integrates PX4's yaw rate (ATTITUDE yawspeed) over PX4 time; it never reads
 * EKF2's heading after the hover, which our own yaw would otherwise feed back into. */
#include "wall_heading.h"

#define HL_PHASE_DWELL 5        /* experiment_task.h EXP_DWELL */
#define HL_SEED_DELAY_S 0.5
#define HL_MAX_ATT_GAP_MS 200

typedef enum { HL_IDLE, HL_ARMED, HL_SEED, HL_RUN } hl_stage_t;

typedef struct {
    wh_t wh;
    hl_stage_t stage;
    bool armed;
    double psi_deg;
    uint32_t att_ms;
    double seed_t0;
} head_logic_t;

void hl_init(head_logic_t *h);
/* Every new PX4 attitude: att_boot_ms (PX4 time), yaw rate (rad/s), EKF2 heading (rad). */
void hl_attitude(head_logic_t *h, uint32_t att_boot_ms, float yawspeed_rad_s, float ekf_heading_rad, bool armed);
/* Mission state (experiment_status()) at time t_s (ESP seconds). */
void hl_mission(head_logic_t *h, double t_s, uint8_t phase, uint8_t corner, float ekf_heading_rad);
/* One ToF sensor frame at t_s (ESP seconds). Returns true if it held a wall segment. */
bool hl_frame(head_logic_t *h, double t_s, const int16_t dist_mm[64], const uint8_t status[64],
              float sensor_yaw_deg);
/* Heading to send to PX4 now (rad, (-pi, pi]), or false if nothing should be sent. */
bool hl_yaw(const head_logic_t *h, double t_s, float *yaw_rad);
