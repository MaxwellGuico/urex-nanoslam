/* See team_head.h. */

#include "team_head.h"

#if CONFIG_TEAMMERGE_HEADING

#include <math.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "common/mavlink.h"
#include "ev_sender.h"
#include "mavlink_task.h"
#include "tm_head.h"
#include "tof_task.h"

static const char *TAG = "team_head";

#if CONFIG_TEAMMERGE_HEADING_SEND
#define SENDS 1
#else
#define SENDS 0
#endif
#define FRAME_QUEUE  32
#define SEND_US      40000 /* 25 Hz: EKF2 needs samples less than 200 ms apart */
#define YAW_STD_RAD  (0.5f / 57.29578f)
#define MAX_AGE_MS   250
#define PSRAM        (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)

static QueueHandle_t s_frames;
static tm_head_t s_head;
static team_head_state_t s_state;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/* ToF task: copy and leave. A full queue only costs a few wall segments. */
static void on_frame(const tof_record_t *r) { xQueueSend(s_frames, r, 0); }

team_head_state_t team_head_get(void) {
    taskENTER_CRITICAL(&s_lock);
    const team_head_state_t s = s_state;
    taskEXIT_CRITICAL(&s_lock);
    return s;
}

static void send_heading(const drone_state_t *d, float yaw, uint64_t now_us) {
    /* Position is PX4's own with a huge variance, and EKF2_EV_CTRL = 8 ignores it */
    const float cov[3][3] = {{1e3f, 0, 0}, {0, 1e3f, 0}, {0, 0, YAW_STD_RAD * YAW_STD_RAD}};
    mavlink_message_t msg;
    ev_pack(&msg, OBC_SYSID, OBC_COMPID, now_us, (loc_pose_t){d->x, d->y, yaw}, cov, d->z, d->roll, d->pitch);
    mavlink_send_message(&msg);
}

static void team_head_task(void *arg) {
    (void)arg;
    static const char *const NAMES[] = {"off", "waiting: lift above 0.4 m and hold still", "finding the walls", "correcting",
                                        "no wall in view", "too low", "STOPPED: disagrees with PX4"};
    static tof_record_t r;
    uint64_t last_send = 0;
    tm_head_state_t shown = TM_HEAD_OFF;
    for (;;) {
        bool have = xQueueReceive(s_frames, &r, pdMS_TO_TICKS(10)) == pdTRUE;
        const drone_state_t d = mavlink_get_state();
        /* After the state: a stamp taken between the two would look 49 days old */
        const uint64_t now_us = (uint64_t)esp_timer_get_time();
        const double now = now_us * 1e-6;
        const uint32_t ms = (uint32_t)(now_us / 1000);
        const tm_head_input_t in = {
            .att_ms = d.att_boot_ms, .yawspeed = d.yawspeed, .heading = d.heading,
            .height_m = d.enu_z, .speed_mps = hypotf(d.vx, d.vy), .armed = d.armed,
            .fresh = d.last_pos_ms != 0 && d.last_att_ms != 0 && ms - d.last_pos_ms <= MAX_AGE_MS &&
                     ms - d.last_att_ms <= MAX_AGE_MS};
        tm_head_update(&s_head, now, &in);
        for (; have; have = xQueueReceive(s_frames, &r, 0) == pdTRUE)
            if (r.sensor < TOF_SENSOR_COUNT)
                tm_head_frame(&s_head, r.read_end_us * 1e-6, r.distance_mm, r.target_status,
                              tof_sensor_angle_deg(r.sensor));
        if (now_us - last_send < SEND_US) continue;
        last_send = now_us;
        float yaw = 0.0f;
        const bool ok = tm_head_yaw(&s_head, now, &yaw);
        if (ok && SENDS) send_heading(&d, yaw, now_us);

        const wh_t *w = &s_head.hl.wh;
        const team_head_state_t s = {
            .state = (uint8_t)s_head.state, .refs = (uint8_t)w->nref, .sends = SENDS,
            .heading = yaw, .px4_heading = d.heading, .corr_deg = w->corr_deg,
            .ref_deg = {w->nref > 0 ? w->ref_deg[0] : 0.0f, w->nref > 1 ? w->ref_deg[1] : 0.0f},
            .matched = w->matched, .seen = w->seen};
        taskENTER_CRITICAL(&s_lock);
        s_state = s;
        taskEXIT_CRITICAL(&s_lock);
        if (s_head.state != shown) {
            shown = s_head.state;
            ESP_LOGI(TAG, "%s (%d wall directions: %.1f, %.1f deg)", NAMES[shown], w->nref, s.ref_deg[0], s.ref_deg[1]);
        }
    }
}

void team_head_init(void) {
    tm_head_init(&s_head);
    s_frames = xQueueCreateWithCaps(FRAME_QUEUE, sizeof(tof_record_t), PSRAM);
    if (s_frames == NULL || xTaskCreatePinnedToCoreWithCaps(team_head_task, "team_head", 6144, NULL, 2, NULL, 0,
                                                            PSRAM) != pdPASS) {
        ESP_LOGE(TAG, "Wall heading did not start");
        return;
    }
    tof_set_frame_hook(on_frame);
    ESP_LOGI(TAG, "Wall heading on: %s", SENDS ? "sending to PX4 (needs EKF2_EV_CTRL = 8)" : "LOGGING ONLY");
}

#endif /* CONFIG_TEAMMERGE_HEADING */
