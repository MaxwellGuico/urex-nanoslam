#pragma once
/* Onboard localisation task: matches ToF scans against the embedded map and
 * sends VISION_POSITION_ESTIMATE to PX4 (see loc_task.c). */

#define LOC_TASK_CORE      0
#define LOC_TASK_PRIORITY  1
#define LOC_TASK_STACK     8192

/* Call once after tof_task_init (reads the sensor angle table). */
void loc_task_init(void);
void loc_task(void *arg);

/* Re-send the last flight's log (CMD_LOC_UPLOAD from loc_receive.py), e.g. when
 * the receiver was not running at landing. Done on the ground only; the log is
 * kept in PSRAM until the next arming or reboot. No-op without CONFIG_LOC_ENABLED. */
void loc_request_upload(void);

#include <stdbool.h>
/* True once EKF2 is in the map frame: for LOC_MAP_FRAME_HOLD_MS its position and
 * heading have matched the streamed map pose (EV fused). Then *x, *y, *yaw get
 * the start box's pose in the map frame (CONFIG_LOC_START_*), which is where the
 * mission must lay out its waypoints. False without CONFIG_LOC_ENABLED, with EV
 * off (EKF2 never joins the map frame), or before the in-air init. */
bool loc_map_frame_start(float *x, float *y, float *yaw);
