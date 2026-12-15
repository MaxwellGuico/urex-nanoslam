/*
 * Wall-direction heading (CONFIG_HEAD_ENABLED). Design:
 * docs/superpowers/specs/2026-12-15-wall-heading-design.md.
 *
 * The ToF task hands every frame to this task (tof_set_frame_hook). Each loop:
 * new PX4 attitude -> gyro heading (head_logic), mission phase -> first hover /
 * references, queued frames -> wall segments -> correction. Every 40 ms, if the
 * filter has a current heading and CONFIG_HEAD_SEND is on, it goes to PX4 as
 * VISION_POSITION_ESTIMATE (EKF2_EV_CTRL = 8 fuses only the yaw; x, y, z, roll,
 * pitch are PX4's own, x/y with a huge variance).
 */
#include "head_task.h"
#include "sdkconfig.h"

#if CONFIG_HEAD_ENABLED

#include <math.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "common/mavlink.h"
#include "ev_sender.h"
#include "experiment_task.h"
#include "head_logic.h"
#include "mavlink_task.h"
#include "tof_task.h"

static const char *TAG = "head";

#if CONFIG_HEAD_SEND
#define HEAD_SEND 1
#else
#define HEAD_SEND 0              /* logging-only build: CONFIG_HEAD_SEND is undefined */
#endif

#define HEAD_FRAME_QUEUE   32
#define HEAD_SEND_US       40000          /* 25 Hz: EKF2 needs EV samples < 200 ms apart */
#define HEAD_DEG2RAD       0.017453292519943295f

static QueueHandle_t s_frames;
static SemaphoreHandle_t s_mutex;
static head_logic_t s_hl;
static head_state_t s_state;
static uint32_t s_dropped;

static void frame_hook(const tof_record_t *r) {
    if (xQueueSend(s_frames, r, 0) != pdTRUE) s_dropped++;
}

void head_task_init(void) {
    s_frames = xQueueCreate(HEAD_FRAME_QUEUE, sizeof(tof_record_t));
    configASSERT(s_frames != NULL);
    s_mutex = xSemaphoreCreateMutex();
    configASSERT(s_mutex != NULL);
    hl_init(&s_hl);
    tof_set_frame_hook(frame_hook);
    ESP_LOGI(TAG, "wall-direction heading on: %s, yaw std %.2f deg, frame queue %d x %u bytes, "
             "internal heap free %u",
             HEAD_SEND ? "sending to PX4 (EKF2_EV_CTRL must be 8)" : "LOGGING ONLY (nothing sent)",
             CONFIG_HEAD_YAW_STD_CDEG / 100.0, HEAD_FRAME_QUEUE, (unsigned)sizeof(tof_record_t),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
#if CONFIG_HEAD_BENCH
    ESP_LOGW(TAG, "BENCH MODE: references 3 s after boot, then heading sent while disarmed. Not a flight build.");
#endif
}

head_state_t head_get_state(void) {
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    head_state_t out = s_state;
    xSemaphoreGive(s_mutex);
    return out;
}

#if HEAD_SEND
static void send_yaw(const drone_state_t *d, float yaw, uint64_t now_us) {
    const float std = CONFIG_HEAD_YAW_STD_CDEG / 100.0f * HEAD_DEG2RAD;
    float cov[3][3] = { { 1e3f, 0, 0 }, { 0, 1e3f, 0 }, { 0, 0, std * std } };
    mavlink_message_t msg;
    ev_pack(&msg, OBC_SYSID, OBC_COMPID, now_us, (loc_pose_t){ d->x, d->y, yaw }, cov, d->z, d->roll, d->pitch);
    mavlink_send_message(&msg);
}
#endif

void head_task(void *arg) {
    (void)arg;
    uint32_t last_att = 0;
    uint64_t last_send = 0;
    uint8_t last_stage = 0;
    for (;;) {
        tof_record_t r;
        bool have = xQueueReceive(s_frames, &r, pdMS_TO_TICKS(10)) == pdTRUE;
        uint64_t now_us = (uint64_t)esp_timer_get_time();
        double now = now_us * 1e-6;
        drone_state_t d = mavlink_get_state();
        if (d.att_boot_ms != last_att) {
            hl_attitude(&s_hl, d.att_boot_ms, d.yawspeed, d.heading, d.armed);
            last_att = d.att_boot_ms;
        }
        experiment_status_t es = experiment_status();
#if CONFIG_HEAD_BENCH
        hl_bench(&s_hl, now, d.heading);
#endif
        hl_mission(&s_hl, now, es.phase, es.corner, d.heading);
        while (have) {
            if (r.sensor < TOF_SENSOR_COUNT)
                hl_frame(&s_hl, r.read_end_us * 1e-6, r.distance_mm, r.target_status, tof_sensor_angle_deg(r.sensor));
            have = xQueueReceive(s_frames, &r, 0) == pdTRUE;
        }
        bool sending = false;
        if (now_us - last_send >= HEAD_SEND_US) {
            last_send = now_us;
            float yaw;
            sending = hl_yaw(&s_hl, now, &yaw);
#if HEAD_SEND
            if (sending) send_yaw(&d, yaw, now_us);
#endif
            xSemaphoreTake(s_mutex, portMAX_DELAY);
            s_state = (head_state_t){ .esp_us = now_us, .psi_deg = (float)s_hl.psi_deg,
                                      .corr_deg = s_hl.wh.corr_deg, .rate_dps = s_hl.wh.rate_dps,
                                      .nref = (uint8_t)s_hl.wh.nref,
                                      .ref_deg = { s_hl.wh.ref_deg[0], s_hl.wh.ref_deg[1] },
                                      .matched = s_hl.wh.matched, .seen = s_hl.wh.seen,
                                      .sending = sending, .stage = (uint8_t)s_hl.stage };
            xSemaphoreGive(s_mutex);
        }
        if (s_hl.stage != last_stage) {
            if (s_hl.stage == HL_RUN)
                ESP_LOGI(TAG, "references: %d (%.1f, %.1f deg); correcting", s_hl.wh.nref,
                         (double)s_hl.wh.ref_deg[0], (double)s_hl.wh.ref_deg[1]);
            else
                ESP_LOGI(TAG, "stage %d (frames dropped so far %u)", s_hl.stage, (unsigned)s_dropped);
            last_stage = (uint8_t)s_hl.stage;
        }
    }
}

#else
void head_task_init(void) {}
void head_task(void *arg) { (void)arg; }
head_state_t head_get_state(void) { head_state_t s = { 0 }; return s; }
#endif
