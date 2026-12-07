#pragma once
/* Onboard localisation task: matches ToF scans against the embedded map and
 * sends VISION_POSITION_ESTIMATE to PX4 (see loc_task.c). */

#define LOC_TASK_CORE      0
#define LOC_TASK_PRIORITY  1
#define LOC_TASK_STACK     8192

/* Call once after tof_task_init (reads the sensor angle table). */
void loc_task_init(void);
void loc_task(void *arg);
