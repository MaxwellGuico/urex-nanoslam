/* See team_task.h. */

#include "team_task.h"
#include "sdkconfig.h"

#if CONFIG_TEAMMERGE_ENABLED

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "icp_line.h"
#include "map_config.h"
#include "mavlink_task.h"
#include "team_head.h"
#include "team_wire.h"
#include "teammerge.h"
#include "tm_link.h"
#include "tof_task.h"
#include "wifi_task.h"

static const char *TAG = "team";

#define SELF          CONFIG_TEAMMERGE_SLOT
#define PI_F          3.14159265358979323846f
#define RX_QUEUE      16
#define OWN_QUEUE     8
#define MAX_EVENTS    (TM_MAX_DRONES * TM_MAX_KEYFRAMES + 32)
#define MAP_PERIOD_MS 10000
#define TEST_DELAY_MS 10000 /* let the sensors and PX4 link start first */
#define PSRAM         (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)

typedef struct { uint16_t len; uint8_t data[TM_LINK_MAX_PACKET]; } rx_item_t;
typedef struct { bool new_run; float x, y, yaw; uint32_t t_ms; scan_t scan; } own_item_t;
typedef struct { uint8_t kind, drone; uint16_t k; uint32_t merge_us; float placed[3]; uint8_t epoch; } event_t;

/* Everything large, in PSRAM */
typedef struct {
    tm_ctx_t *tm;
    tm_link_t link;
    event_t events[MAX_EVENTS];
    int n_events, resend_event;
    uint8_t epoch[TM_MAX_DRONES];
    rx_item_t rx;
    own_item_t own;
    scan_t scan;
    team_event_t event_pkt;
    team_map_t map_pkt;
} team_t;

static team_t *s_t;
static QueueHandle_t s_rx_queue, s_own_queue;
static StaticQueue_t s_rx_ctrl, s_own_ctrl;
static volatile uint32_t s_rx_dropped, s_own_dropped;
static volatile uint8_t s_hold_s;
static uint32_t s_espnow_version;
static int s_sock = -1;

/* Start box, and shared frame = T (+) raw odometry, fixed by the first keyframe */
static const float START[3] = {CONFIG_TEAMMERGE_START_N_CM / 100.0f, CONFIG_TEAMMERGE_START_E_CM / 100.0f,
                               CONFIG_TEAMMERGE_START_HEADING_DEG * PI_F / 180.0f};
static bool s_have_origin;
static float s_T[3];
static uint32_t s_t0_ms;

static uint64_t s_merge_total_us;
static uint32_t s_merge_n, s_merge_max_us, s_map_ms;
static uint32_t s_px4_gap_ms, s_tof_gap_ms;
static uint8_t s_tof_fresh = 0xff;
static uint8_t s_test_state = TEAM_TEST_OFF;
static uint32_t s_test_avg_us, s_test_max_us, s_test_err_mm, s_test_err_mdeg;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

/* ---- hand-over from the recorder (slam task) --------------------------------- */

void team_set_start_hold(uint8_t seconds) { s_hold_s = seconds; }

static void queue_own(const own_item_t *item) {
    if (s_own_queue == NULL || xQueueSend(s_own_queue, item, 0) != pdTRUE) s_own_dropped++;
}

/* Both are called from the slam task only */
static own_item_t *own_item(void) {
    static own_item_t *item; /* PSRAM */
    if (item == NULL) item = heap_caps_calloc(1, sizeof(*item), PSRAM);
    return item;
}

void team_new_run(void) {
    own_item_t *item = own_item();
    if (item == NULL) return;
    item->new_run = true;
    queue_own(item);
}

void team_submit_keyframe(float x, float y, float yaw, uint32_t t_ms, const scan_t *scan) {
    own_item_t *item = own_item();
    if (item == NULL) return;
    item->new_run = false;
    item->x = x;
    item->y = y;
    item->yaw = yaw;
    item->t_ms = t_ms;
    item->scan = *scan;
    queue_own(item);
}

/* ---- ESP-NOW ------------------------------------------------------------------ */

static const uint8_t BROADCAST[ESP_NOW_ETH_ALEN] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

/* Wi-Fi task: copy and leave */
static void on_receive(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    (void)info;
    static rx_item_t *item; /* PSRAM; this callback is never re-entered */
    if (item == NULL) item = heap_caps_calloc(1, sizeof(*item), PSRAM);
    if (item == NULL || len <= 0 || len > (int)TM_LINK_MAX_PACKET) return;
    item->len = (uint16_t)len;
    memcpy(item->data, data, (size_t)len);
    if (xQueueSend(s_rx_queue, item, 0) != pdTRUE) s_rx_dropped++; /* the sender will repeat it */
}

static bool radio_start(void) {
    esp_err_t err = esp_now_init();
    if (err == ESP_OK) err = esp_now_register_recv_cb(on_receive);
    if (err == ESP_OK) {
        esp_now_peer_info_t peer = {.channel = 0, .ifidx = WIFI_IF_STA, .encrypt = false};
        memcpy(peer.peer_addr, BROADCAST, sizeof(BROADCAST));
        err = esp_now_add_peer(&peer);
    }
    if (err == ESP_OK) err = esp_now_get_version(&s_espnow_version);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ESP-NOW did not start: %s", esp_err_to_name(err));
        return false;
    }
    if (s_espnow_version < 2) {
        ESP_LOGE(TAG, "ESP-NOW v%lu cannot carry a %u B keyframe: build with ESP-IDF 5.4 or newer",
                 (unsigned long)s_espnow_version, (unsigned)TM_LINK_MAX_PACKET);
        return false;
    }
    return true;
}

static bool link_send(void *ctx, const void *data, size_t len) {
    (void)ctx;
    return esp_now_send(BROADCAST, data, len) == ESP_OK;
}

/* ---- merge -------------------------------------------------------------------- */

static void log_event(uint8_t kind, uint8_t drone, int k, uint32_t us, const tm_pose_t *placed);
static void send_event(int i);

/* Adds one keyframe and times it */
static bool add_keyframe(uint8_t drone, const tm_pose_t *pose, const scan_t *scan, float t_s) {
    const int64_t t0 = esp_timer_get_time();
    const int k = tm_add_keyframe(s_t->tm, drone, pose, scan, t_s);
    if (k < 0) return false;
    tm_pose_t w;
    tm_placed_pose(s_t->tm, drone, k, &w);
    /* A fixed number of calls, so the laptop can repeat exactly this */
    for (int i = 0; i < TM_REFINE_PER_KEYFRAME; i++) tm_refine(s_t->tm);
    const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
    s_merge_total_us += us;
    s_merge_n++;
    if (us > s_merge_max_us) s_merge_max_us = us;
    log_event(TEAM_EVENT_KEYFRAME, drone, k, us, &w);
    ESP_LOGI(TAG, "keyframe %c%d at N%.2f E%.2f merged in %.1f ms", 'A' + drone, k, w.x, w.y, us / 1000.0f);
    return true;
}

static bool link_get_own(void *ctx, int i, tm_pose_t *pose, scan_t *scan, float *t_s) {
    (void)ctx;
    return tm_get_keyframe(s_t->tm, SELF, i, pose, scan, t_s);
}

static void link_on_reset(void *ctx, uint8_t drone) {
    (void)ctx;
    ESP_LOGI(TAG, "drone %c started a run", 'A' + drone);
    tm_reset_drone(s_t->tm, drone);
    s_t->epoch[drone]++;
    log_event(TEAM_EVENT_RESET, drone, 0, 0, NULL);
}

static bool link_on_keyframe(void *ctx, uint8_t drone, int index, const tm_pose_t *pose,
                             const scan_t *scan, float t_s) {
    (void)ctx; (void)index;
    return add_keyframe(drone, pose, scan, t_s);
}

static void handle_own(const own_item_t *it) {
    if (it->new_run) {
        tm_reset_drone(s_t->tm, SELF);
        tm_link_new_run(&s_t->link, esp_random());
        s_t->epoch[SELF]++;
        s_have_origin = false;
        s_merge_total_us = 0;
        s_merge_n = s_merge_max_us = 0;
        /* The report starts over with what is still held from the teammates */
        s_t->n_events = s_t->resend_event = 0;
        for (uint8_t d = 0; d < TM_MAX_DRONES; d++)
            for (int k = 0; d != SELF && k < tm_keyframe_count(s_t->tm, d); k++) {
                tm_pose_t w;
                tm_placed_pose(s_t->tm, d, k, &w);
                log_event(TEAM_EVENT_KEYFRAME, d, k, 0, &w);
            }
        ESP_LOGI(TAG, "new run %08lx", (unsigned long)s_t->link.run);
        return;
    }
    if (!s_have_origin) {
        /* This keyframe is the start box: T = START (+) inverse(raw) */
        const float yaw = START[2] - it->yaw, c = cosf(yaw), s = sinf(yaw);
        s_T[0] = START[0] - (c * it->x - s * it->y);
        s_T[1] = START[1] - (s * it->x + c * it->y);
        s_T[2] = yaw;
        s_t0_ms = it->t_ms;
        s_have_origin = true;
    }
    const float c = cosf(s_T[2]), s = sinf(s_T[2]);
    const tm_pose_t pose = {s_T[0] + c * it->x - s * it->y, s_T[1] + s * it->x + c * it->y,
                            remainderf(s_T[2] + it->yaw, 2.0f * PI_F)};
    s_t->scan = it->scan;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        s_t->scan.frames[f].dx = c * it->scan.frames[f].dx - s * it->scan.frames[f].dy;
        s_t->scan.frames[f].dy = s * it->scan.frames[f].dx + c * it->scan.frames[f].dy;
    }
    if (add_keyframe(SELF, &pose, &s_t->scan, (float)(it->t_ms - s_t0_ms) / 1000.0f))
        tm_link_set_count(&s_t->link, (uint16_t)tm_keyframe_count(s_t->tm, SELF));
}

/* ---- reports to the laptop ------------------------------------------------------ */

static void fill_header(team_header_t *h, uint8_t type) {
    *h = (team_header_t){type, TEAM_WIRE_VERSION, CONFIG_DRONE_ID, SELF, s_t->link.run};
}

static bool laptop_ready(void) {
    return s_sock >= 0 && wifi_is_connected() && !wifi_streaming_paused();
}

static void log_event(uint8_t kind, uint8_t drone, int k, uint32_t us, const tm_pose_t *placed) {
    if (s_t->n_events >= MAX_EVENTS) return;
    event_t *e = &s_t->events[s_t->n_events];
    *e = (event_t){.kind = kind, .drone = drone, .k = (uint16_t)k, .merge_us = us, .epoch = s_t->epoch[drone]};
    if (placed) {
        e->placed[0] = placed->x;
        e->placed[1] = placed->y;
        e->placed[2] = placed->yaw;
    }
    send_event(s_t->n_events++);
}

static void send_event(int i) {
    const event_t *e = &s_t->events[i];
    team_event_t *p = &s_t->event_pkt;
    if (!laptop_ready()) return;
    memset(p, 0, sizeof(*p));
    if (e->kind == TEAM_EVENT_KEYFRAME) {
        tm_pose_t pose;
        float t_s;
        /* A drone that restarted since has overwritten this keyframe */
        if (e->epoch != s_t->epoch[e->drone] ||
            !tm_get_keyframe(s_t->tm, e->drone, e->k, &pose, &s_t->scan, &t_s)) return;
        p->pose[0] = pose.x;
        p->pose[1] = pose.y;
        p->pose[2] = pose.yaw;
        p->t_s = t_s;
        for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
            p->frames[f].dx = s_t->scan.frames[f].dx;
            p->frames[f].dy = s_t->scan.frames[f].dy;
            p->frames[f].dyaw = s_t->scan.frames[f].dyaw;
            memcpy(p->frames[f].dists, s_t->scan.frames[f].dists, sizeof(p->frames[f].dists));
        }
    }
    fill_header(&p->hdr, TEAM_PKT_EVENT);
    p->seq = (uint16_t)i;
    p->total = (uint16_t)s_t->n_events;
    p->kind = e->kind;
    p->drone = e->drone;
    p->k = e->k;
    p->merge_us = e->merge_us;
    memcpy(p->placed, e->placed, sizeof(p->placed));
    send(s_sock, p, sizeof(*p), MSG_DONTWAIT);
}

static void send_map(void) {
    static uint32_t seq;
    int n, e;
    const int8_t *cells = tm_map(s_t->tm, &n, &e);
    const uint32_t total = (uint32_t)(n * e);
    if (cells == NULL || !laptop_ready() || total > 16384) return; /* fine grids: the laptop redraws them */
    team_map_t *p = &s_t->map_pkt;
    seq++;
    for (uint32_t off = 0; off < total; off += TEAM_MAP_PIECE) {
        const uint32_t len = total - off < TEAM_MAP_PIECE ? total - off : TEAM_MAP_PIECE;
        fill_header(&p->hdr, TEAM_PKT_MAP);
        p->seq = seq;
        p->offset = off;
        p->total = total;
        p->cells_n = (uint16_t)n;
        p->cells_e = (uint16_t)e;
        p->res = MAP_RES_M;
        p->origin_n = MAP_ORIGIN_N_M;
        p->origin_e = MAP_ORIGIN_E_M;
        memcpy(p->cells, cells + off, len);
        send(s_sock, p, offsetof(team_map_t, cells) + len, MSG_DONTWAIT);
    }
}

static void send_status(void) {
    const uint32_t now = now_ms();
    const tm_stats_t *m = tm_get_stats(s_t->tm);
    const tm_link_stats_t *l = &s_t->link.stats;
    team_status_t p = {0};
    fill_header(&p.hdr, TEAM_PKT_STATUS);
    p.uptime_ms = now;
    for (uint8_t d = 0; d < TM_MAX_DRONES; d++) {
        const int n = tm_keyframe_count(s_t->tm, d);
        p.keyframes[d] = (uint16_t)n;
        if (tm_link_peer_alive(&s_t->link, d, now)) p.alive_mask |= (uint8_t)(1u << d);
        tm_pose_t c;
        float sigma[3];
        if (tm_correction(s_t->tm, d, n - 1, &c, sigma)) {
            p.corr[d][0] = c.x;
            p.corr[d][1] = c.y;
            p.corr[d][2] = c.yaw;
            p.sigma_m[d] = fmaxf(sigma[0], sigma[1]);
        }
    }
    uint8_t channel = 0;
    wifi_second_chan_t second;
    esp_wifi_get_channel(&channel, &second);
    p.espnow_version = (uint8_t)s_espnow_version;
    p.channel = channel;
    p.selftest = s_test_state;
    p.merge_avg_us = s_merge_n ? (uint32_t)(s_merge_total_us / s_merge_n) : 0;
    p.merge_max_us = s_merge_max_us;
    p.match_tried = m->match_tried;
    p.match_used = m->match_used;
    p.own_dropped = s_own_dropped;
    p.rx_dropped = s_rx_dropped;
    p.tx = l->tx;
    p.tx_failed = l->tx_failed;
    p.resent = l->resent;
    p.rx = l->rx;
    p.rx_gap = l->rx_gap;
    p.slot_conflict = l->slot_conflict;
    p.peer_restarts = l->peer_restarts;
    p.internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    p.internal_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    p.psram_free = heap_caps_get_free_size(PSRAM);
    p.stack_free = uxTaskGetStackHighWaterMark(NULL);
    p.px4_gap_ms = (uint16_t)(s_px4_gap_ms > UINT16_MAX ? UINT16_MAX : s_px4_gap_ms);
    p.tof_gap_ms = (uint16_t)(s_tof_gap_ms > UINT16_MAX ? UINT16_MAX : s_tof_gap_ms);
    p.tof_fresh_mask = s_tof_fresh;
    p.armed = mavlink_get_state().armed;
    p.start_hold_s = s_hold_s;
    p.map_ms = s_map_ms;
    p.selftest_avg_us = s_test_avg_us;
    p.selftest_max_us = s_test_max_us;
    p.selftest_err_mm = (uint16_t)(s_test_err_mm > UINT16_MAX ? UINT16_MAX : s_test_err_mm);
    p.selftest_err_mdeg = (uint16_t)(s_test_err_mdeg > UINT16_MAX ? UINT16_MAX : s_test_err_mdeg);
    memcpy(p.start, START, sizeof(p.start));
    const team_head_state_t head = team_head_get();
    p.head_state = head.state;
    p.head_refs = head.refs;
    p.head_sends = head.sends;
    p.head_heading = head.heading;
    p.head_px4 = head.px4_heading;
    p.head_corr_deg = head.corr_deg;
    memcpy(p.head_ref_deg, head.ref_deg, sizeof(p.head_ref_deg));
    p.head_matched = head.matched;
    p.head_seen = head.seen;
    if (laptop_ready()) send(s_sock, &p, sizeof(p), MSG_DONTWAIT);

    static uint32_t n;
    if (n++ % 5 == 0) {
        ESP_LOGI(TAG, "slot %c: keyframes A%u B%u C%u, live mask %u, ch %u, merge avg %.1f max %.1f ms, "
                      "matches %lu/%lu, repeats %lu, RAM min %lu, worst gap PX4 %u ms ToF %u ms",
                 'A' + SELF, p.keyframes[0], p.keyframes[1], p.keyframes[2], p.alive_mask, p.channel,
                 p.merge_avg_us / 1000.0f, p.merge_max_us / 1000.0f, (unsigned long)p.match_used,
                 (unsigned long)p.match_tried, (unsigned long)p.resent, (unsigned long)p.internal_min,
                 p.px4_gap_ms, p.tof_gap_ms);
        if (p.slot_conflict) ESP_LOGE(TAG, "ANOTHER DRONE ALSO USES SLOT %c: rebuild one of them", 'A' + SELF);
    }
    s_px4_gap_ms = s_tof_gap_ms = 0;
    s_tof_fresh = 0xff;
}

/* Is the merge starving the sensors or the PX4 link? */
static void watch_inputs(void) {
    const drone_state_t st = mavlink_get_state();
    const uint32_t now = now_ms();
    const uint32_t pos = st.last_pos_ms ? now - st.last_pos_ms : UINT16_MAX;
    const uint32_t att = st.last_att_ms ? now - st.last_att_ms : UINT16_MAX;
    /* the stamp can be newer than `now` */
    if ((int32_t)pos > (int32_t)s_px4_gap_ms) s_px4_gap_ms = pos;
    if ((int32_t)att > (int32_t)s_px4_gap_ms) s_px4_gap_ms = att;
    const tof_health_t h = tof_get_health(250);
    s_tof_fresh &= h.fresh_mask;
    for (int i = 0; i < TOF_SENSOR_COUNT; i++) {
        const uint32_t age = h.age_ms[i] > UINT16_MAX ? UINT16_MAX : h.age_ms[i];
        if (age > s_tof_gap_ms) s_tof_gap_ms = age;
    }
}

/* ---- self-test: recorded flights, compared with the laptop's result ---------------- */

#if CONFIG_TEAMMERGE_SELFTEST
extern const uint8_t selftest_start[] asm("_binary_team_selftest_bin_start");
extern const uint8_t selftest_end[] asm("_binary_team_selftest_bin_end");

/* Written by sim/make_selftest.py */
typedef struct __attribute__((packed)) {
    uint32_t magic; /* "TMST" */
    uint16_t events, expected;
    float offset_m, yaw[SCAN_NUM_DIRS];
} test_header_t;
typedef struct __attribute__((packed)) {
    uint16_t drone, reserved;
    float t_s, pose[3];
    tm_link_frame_t frames[SCAN_NUM_FRAMES];
} test_event_t;

static void run_selftest(void) {
    test_header_t h;
    memcpy(&h, selftest_start, sizeof(h));
    const size_t want = sizeof(h) + h.events * sizeof(test_event_t) + h.expected * 3 * sizeof(float);
    bool ok = h.magic == 0x54534D54u && want <= (size_t)(selftest_end - selftest_start);
    /* The scan geometry is shared with live NanoSLAM, so it is not changed */
    ok = ok && fabsf(h.offset_m - CONFIG_NANOSLAM_SENSOR_OFFSET_MM / 1000.0f) < 1e-4f;
    for (int k = 0; ok && k < SCAN_NUM_DIRS; k++)
        ok = fabsf(remainderf(h.yaw[k] - tof_sensor_angle_deg((uint8_t)k) * PI_F / 180.0f, 2.0f * PI_F)) < 1e-3f;
    tm_ctx_t *tm = ok ? tm_create(0, NULL) : NULL;
    if (tm == NULL) {
        ESP_LOGE(TAG, "SELF-TEST FAIL: %s", ok ? "out of memory" : "recorded data does not fit this build's sensors");
        s_test_state = TEAM_TEST_FAIL;
        return;
    }
    s_test_state = TEAM_TEST_RUNNING;
    ESP_LOGI(TAG, "SELF-TEST: merging %u recorded keyframes", h.events);
    uint64_t total = 0;
    const uint8_t *p = selftest_start + sizeof(h);
    for (int i = 0; i < h.events; i++, p += sizeof(test_event_t)) {
        test_event_t e;
        memcpy(&e, p, sizeof(e));
        for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
            s_t->scan.frames[f].dx = e.frames[f].dx;
            s_t->scan.frames[f].dy = e.frames[f].dy;
            s_t->scan.frames[f].dyaw = e.frames[f].dyaw;
            memcpy(s_t->scan.frames[f].dists, e.frames[f].dists, sizeof(e.frames[f].dists));
        }
        const tm_pose_t pose = {e.pose[0], e.pose[1], e.pose[2]};
        const int64_t t0 = esp_timer_get_time();
        tm_add_keyframe(tm, (uint8_t)e.drone, &pose, &s_t->scan, e.t_s);
        for (int r = 0; r < TM_REFINE_PER_KEYFRAME; r++) tm_refine(tm);
        const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
        total += us;
        if (us > s_test_max_us) s_test_max_us = us;
        watch_inputs();
        if (i % 10 == 9) send_status();
        vTaskDelay(1);
    }
    s_test_avg_us = h.events ? (uint32_t)(total / h.events) : 0;
    float err_m = 0, err_rad = 0;
    for (int k = 0; k < h.expected; k++, p += 3 * sizeof(float)) {
        float x[3];
        tm_pose_t w;
        memcpy(x, p, sizeof(x));
        if (!tm_placed_pose(tm, 1, k, &w)) { err_m = INFINITY; break; }
        err_m = fmaxf(err_m, hypotf(w.x - x[0], w.y - x[1]));
        err_rad = fmaxf(err_rad, fabsf(remainderf(w.yaw - x[2], 2.0f * PI_F)));
    }
    const tm_stats_t *st = tm_get_stats(tm);
    s_test_err_mm = err_m < 60.0f ? (uint32_t)lrintf(err_m * 1000.0f) : UINT16_MAX;
    s_test_err_mdeg = (uint32_t)lrintf(err_rad * 180000.0f / PI_F);
    ok = err_m <= 0.02f && s_test_err_mdeg <= 500 && s_test_max_us < 1500000;
    s_test_state = ok ? TEAM_TEST_PASS : TEAM_TEST_FAIL;
    ESP_LOGI(TAG, "SELF-TEST %s: %u keyframes, %.1f ms average, %.1f ms worst (ICP %.0f ms, solver %.0f ms in total), "
                  "matches %lu/%lu, differs from the laptop by at most %lu mm and %.2f deg",
             ok ? "PASS" : "FAIL", h.events, s_test_avg_us / 1000.0f, s_test_max_us / 1000.0f,
             st->icp_us / 1000.0, st->solve_us / 1000.0, (unsigned long)st->match_used,
             (unsigned long)st->match_tried, (unsigned long)s_test_err_mm, s_test_err_mdeg / 1000.0f);
    tm_destroy(tm);
}
#endif

/* ---- task ------------------------------------------------------------------------ */

static void team_task(void *arg) {
    (void)arg;
    uint32_t last_status = 0, last_map = now_ms(), last_repair = 0;
    int map_events = 0;
    for (;;) {
        /* Wait for a teammate's packet, at most 20 ms, then take all there are */
        TickType_t wait = pdMS_TO_TICKS(20);
        for (int i = 0; i < RX_QUEUE && xQueueReceive(s_rx_queue, &s_t->rx, wait) == pdTRUE; i++) {
            tm_link_receive(&s_t->link, s_t->rx.data, s_t->rx.len, now_ms());
            wait = 0;
        }
        while (xQueueReceive(s_own_queue, &s_t->own, 0) == pdTRUE) handle_own(&s_t->own);
        tm_link_tick(&s_t->link, now_ms());
        watch_inputs();

        const uint32_t now = now_ms();
#if CONFIG_TEAMMERGE_SELFTEST
        if (s_test_state == TEAM_TEST_WAITING && now > TEST_DELAY_MS) run_selftest();
#endif
        if (s_t->n_events != map_events && now - last_map >= MAP_PERIOD_MS) {
            const int64_t t0 = esp_timer_get_time();
            if (tm_map_render(s_t->tm)) {
                s_map_ms = (uint32_t)((esp_timer_get_time() - t0) / 1000);
                send_map();
            }
            map_events = s_t->n_events;
            last_map = now;
        }
        if (now - last_status >= 1000) {
            last_status = now;
            send_status();
        }
        /* UDP loses packets: keep cycling through the events already sent */
        if (now - last_repair >= 100 && s_t->n_events > 0) {
            last_repair = now;
            if (s_t->resend_event >= s_t->n_events) s_t->resend_event = 0;
            send_event(s_t->resend_event++);
        }
    }
}

void team_init(void) {
    team_head_init(); /* independent of the merge */
    icp_line_lock_init();
    s_t = heap_caps_calloc(1, sizeof(*s_t), PSRAM);
    uint8_t *rx = heap_caps_malloc(RX_QUEUE * sizeof(rx_item_t), PSRAM);
    uint8_t *own = heap_caps_malloc(OWN_QUEUE * sizeof(own_item_t), PSRAM);
    if (s_t != NULL) s_t->tm = tm_create(SELF, NULL);
    if (s_t == NULL || rx == NULL || own == NULL || s_t->tm == NULL) {
        ESP_LOGE(TAG, "No PSRAM for the map merge: it stays off");
        return;
    }
    s_rx_queue = xQueueCreateStatic(RX_QUEUE, sizeof(rx_item_t), rx, &s_rx_ctrl);
    const tm_link_ops_t ops = {NULL, link_send, link_get_own, link_on_reset, link_on_keyframe};
    tm_link_init(&s_t->link, SELF, CONFIG_TEAMMERGE_GROUP, esp_random(), &ops);

    /* Modem sleep would miss most of the teammates' packets */
    esp_wifi_set_ps(WIFI_PS_NONE);
    const bool radio = radio_start();

    s_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (s_sock >= 0) {
        struct sockaddr_in dest = {.sin_family = AF_INET, .sin_port = htons(CONFIG_TEAMMERGE_REPORT_PORT)};
        inet_aton(CONFIG_HOST_IPV4_ADDR, &dest.sin_addr);
        connect(s_sock, (struct sockaddr *)&dest, sizeof(dest));
    }
#if CONFIG_TEAMMERGE_SELFTEST
    s_test_state = TEAM_TEST_WAITING;
#endif
    s_own_queue = xQueueCreateStatic(OWN_QUEUE, sizeof(own_item_t), own, &s_own_ctrl);
    const BaseType_t ok = xTaskCreatePinnedToCoreWithCaps(team_task, "team", TEAM_TASK_STACK, NULL,
                                                          TEAM_TASK_PRIORITY, NULL, TEAM_TASK_CORE, PSRAM);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Map merge task did not start");
        return;
    }
    ESP_LOGI(TAG, "Map merge on: drone %d is slot %c, start box N%.2f E%.2f heading %d deg, radio %s",
             CONFIG_DRONE_ID, 'A' + SELF, START[0], START[1], CONFIG_TEAMMERGE_START_HEADING_DEG,
             radio ? "ready" : "OFF");
}

#endif /* CONFIG_TEAMMERGE_ENABLED */
