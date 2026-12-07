/*
 * ToF scan acquisition shared by NanoSLAM (slam_bridge.c) and localisation
 * (loc_task.c). Moved unchanged from slam_bridge.c, where it was adapted from
 * scan_acquire() in Duncan Lau's ESP32-S3 NanoSLAM port (ETH-PBL/NanoSLAM,
 * GPL-3.0); it now also reports the PX4 state sampled with each frame.
 */
#include "scan_source.h"

#include <math.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "mavlink_task.h"
#include "tof_task.h"

static const char *TAG = "scan";

void scan_source_acquire(scan_t *scan, scan_source_info_t *info) {
    drone_state_t st0 = mavlink_get_state();
    float x0 = st0.slam_x, y0 = st0.slam_y, yaw0 = st0.heading;

    /* Per-scan drop counts, in columns (8 per sensor frame) */
    int n_stale = 0, n_spin = 0, n_rows = 0;

    TickType_t prev_wake = xTaskGetTickCount();
    if (info) {
        info->first = (scan_source_sample_t){ .t_us = (uint64_t)esp_timer_get_time(), .x = st0.slam_x,
                                              .y = st0.slam_y, .heading = st0.heading, .vn = st0.vx,
                                              .ve = st0.vy, .yawspeed = st0.yawspeed, .z = st0.z, .roll = st0.roll, .pitch = st0.pitch };
    }
    for (int i = 0; i < SCAN_NUM_FRAMES; i++) {
        drone_state_t st = mavlink_get_state();
        if (info) {
            info->samples[i] = (scan_source_sample_t){ .t_us = (uint64_t)esp_timer_get_time(), .x = st.slam_x,
                                                       .y = st.slam_y, .heading = st.heading, .vn = st.vx,
                                                       .ve = st.vy, .yawspeed = st.yawspeed, .z = st.z, .roll = st.roll, .pitch = st.pitch };
        }
        scan->frames[i].dx = st.slam_x - x0;
        scan->frames[i].dy = st.slam_y - y0;
        scan->frames[i].dyaw = st.heading - yaw0;

        tof_scan_t raw = tof_get_scan();
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        for (int dir = 0; dir < SCAN_NUM_DIRS; dir++) {
            const tof_frame_t *frame = &raw.frame[dir];
            if (!raw.sensor_ok[dir] || !frame->valid) {
                scan_invalidate_dists(scan->frames[i].dists[dir]);
                continue;
            }
            /* The frame was measured before this pose sample; an old frame
             * would land in the wrong place. */
            uint32_t age_ms = now_ms - frame->timestamp_ms;
            if (age_ms > SCAN_MAX_FRAME_AGE_MS) {
                scan_invalidate_dists(scan->frames[i].dists[dir]);
                n_stale += TOF_NATIVE_SIDE;
                continue;
            }
            if (fabsf(st.yawspeed) * (float)age_ms / 1000.0f > SCAN_MAX_YAW_ERR_RAD) {
                scan_invalidate_dists(scan->frames[i].dists[dir]);
                n_spin += TOF_NATIVE_SIDE;
                continue;
            }
            n_rows += scan_reduce_frame(frame->distance_mm, frame->target_status,
                                        TOF_NATIVE_SIDE, scan->frames[i].dists[dir]);
        }
        vTaskDelayUntil(&prev_wake, pdMS_TO_TICKS(SCAN_TIME_MS / SCAN_NUM_FRAMES));
    }

    if (info) {
        info->kept = scan_count_valid(scan);
        info->stale = n_stale;
        info->spin = n_spin;
        info->rows = n_rows;
    }
    ESP_LOGI(TAG, "Scan for pose %u: kept %d / stale %d / spin %d / rows %d",
             (unsigned)scan->pose, scan_count_valid(scan), n_stale, n_spin, n_rows);
}
