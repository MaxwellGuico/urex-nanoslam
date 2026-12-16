#pragma once

/* Wall-direction heading for team builds (CONFIG_TEAMMERGE_HEADING): closes the
 * heading loop on a drone flown by RC or carried, next to the map merge. Uses
 * Max's filter (components/localisation) unchanged; main/head_task.c is the same
 * thing for autonomous missions, and only one of the two can be built in.
 * Sends PX4 a heading only (EKF2_EV_CTRL = 8), never a setpoint or a position. */

#include <stdint.h>

#include "sdkconfig.h"

typedef struct {
    uint8_t state;          /* tm_head_state_t, 0 = not built in */
    uint8_t refs;           /* wall directions found: 2 in a room */
    uint8_t sends;          /* 0: logging only */
    float heading, px4_heading; /* rad; heading is valid in state ON */
    float corr_deg;         /* correction to the gyro heading so far */
    float ref_deg[2];
    uint32_t matched, seen; /* wall segments */
} team_head_state_t;

#if CONFIG_TEAMMERGE_HEADING
void team_head_init(void);  /* after tof_task_init(). Starts the task. */
team_head_state_t team_head_get(void);
#else
static inline void team_head_init(void) {}
static inline team_head_state_t team_head_get(void) { return (team_head_state_t){0}; }
#endif
