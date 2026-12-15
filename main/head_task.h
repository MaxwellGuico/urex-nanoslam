#pragma once
/* Wall-direction heading on the drone (CONFIG_HEAD_ENABLED): every ToF frame's
 * wall direction corrects the heading, which goes to PX4 as yaw-only external
 * vision (CONFIG_HEAD_SEND). Logic: components/localisation/head_logic.h. */
#include <stdbool.h>
#include <stdint.h>

#define HEAD_TASK_CORE      0
#define HEAD_TASK_PRIORITY  2
#define HEAD_TASK_STACK     4096

typedef struct {
    uint64_t esp_us;
    float psi_deg, corr_deg, rate_dps;
    uint8_t nref;
    float ref_deg[2];
    uint32_t matched, seen;
    bool sending;
    uint8_t stage;          /* hl_stage_t */
} head_state_t;

/* Call once after tof_task_init (reads the calibrated sensor angles). */
void head_task_init(void);
void head_task(void *arg);
head_state_t head_get_state(void);
