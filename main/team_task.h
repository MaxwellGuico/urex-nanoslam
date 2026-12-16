#pragma once

/* Onboard map merge with the other drones (components/teammerge).
 *
 * slam_bridge hands over each recorded keyframe (raw PX4 odometry pose + ToF
 * scan). One task then broadcasts it over ESP-NOW, takes in the teammates'
 * keyframes, merges, redraws the merged map and reports to the laptop.
 *
 * It only reads sensors and poses. It never sends setpoints, and its result is
 * not fed to navigation or to the drone's own position estimate.
 *
 * Core 1, priority 1: below navigation and mission. Its buffers, queues and
 * stack are in PSRAM because internal RAM has only ~20 KB left in flight. */

#include <stdbool.h>
#include <stdint.h>

#include "scan.h"

#define TEAM_TASK_CORE     1
#define TEAM_TASK_PRIORITY 1
#define TEAM_TASK_STACK    16384

/* After slam_bridge_init() and wifi_task_init(). Starts the task. */
void team_init(void);

/* A new recording starts here: the next keyframe is the start box. */
void team_new_run(void);
/* x, y, heading: jump-free PX4 odometry (drone_state_t.slam_x/y, heading). */
void team_submit_keyframe(float x, float y, float yaw, uint32_t t_ms, const scan_t *scan);
/* Seconds until disarmed recording starts, shown on the laptop. */
void team_set_start_hold(uint8_t seconds);
