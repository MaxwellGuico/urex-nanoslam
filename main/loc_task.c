/*
 * Onboard localisation task (CONFIG_LOC_ENABLED).
 *
 * Every ToF scan (400 ms) is matched against the map embedded from maps/ with
 * the configured method (components/localisation). The guess comes from
 * odometry (EKF2 velocity integrated, EKF2 heading) through the map<-odom
 * alignment kept by loc_gate. Matches that pass the gate go to PX4 as
 * VISION_POSITION_ESTIMATE; EKF2 fuses them only if EKF2_EV_CTRL is set, so
 * the same build flies the EV-off check flight and the fused flights.
 *
 * The first fix is taken in the air (loc_init.h): the map was built at hover
 * altitude, so on the ground the ring sees too little of it. In the mission's
 * first hover, once it has been stable LOC_INIT_SETTLED_MS, LOC_INIT_SCANS
 * scans are stacked and matched around the start-box pose moved by odometry
 * since arming. Nothing is sent to PX4 before that; with EV on, EKF2 takes
 * the map frame mid-hover (one position reset). Every scan from arming to
 * disarming is logged in PSRAM and uploaded to the laptop after landing
 * (loc_upload.h).
 */
#include "loc_task.h"
#include "sdkconfig.h"

#if CONFIG_LOC_ENABLED

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "common/mavlink.h"
#include "ev_sender.h"
#include "experiment_task.h"
#include "loc_gate.h"
#include "loc_init.h"
#include "loc_odom.h"
#include "loc_upload.h"
#include "localise.h"
#include "map_loader.h"
#include "mavlink_task.h"
#include "scan.h"
#include "scan_source.h"
#include "tof_task.h"
#include "wifi_task.h"

static const char *TAG = "loc";

#define LOC_PI 3.14159265358979f
#define LOC_POSE_MAX_AGE_MS 200
#define LOC_UPLOAD_GAP_MS   15     /* as the SLAM upload: pace UDP bursts */

extern const uint8_t loc_map_start[] asm("_binary_loc_map_bin_start");
extern const uint8_t loc_map_end[] asm("_binary_loc_map_bin_end");

#if CONFIG_LOC_METHOD_NDT
#define LOC_METHOD LOC_METHOD_NDT
#define LOC_MAP_KIND LOC_MAP_NDT
#elif CONFIG_LOC_METHOD_ICP
#define LOC_METHOD LOC_METHOD_ICP
#define LOC_MAP_KIND LOC_MAP_ICP
#elif CONFIG_LOC_AMCL
#define LOC_METHOD LOC_METHOD_AMCL
#define LOC_MAP_KIND LOC_MAP_FIELD
#else
#define LOC_METHOD LOC_METHOD_MCL
#define LOC_MAP_KIND LOC_MAP_FIELD
#endif

static bool s_ready;
static uint8_t *s_map_copy;
static size_t s_map_bytes;
static loc_map_t s_map;
static float s_sensor_yaw[SCAN_NUM_DIRS];

static loc_record_t *s_log;
static uint32_t s_log_count, s_log_dropped;
static uint32_t s_run_id;

static loc_gate_t s_gate;
static loc_gate_cfg_t s_gate_cfg;
static loc_odom_t s_odom;
static bool s_init_ok;
static loc_pose_t s_init_pose;
static float s_init_score;
static uint16_t s_seq;
static volatile bool s_upload_requested;

static struct {
    uint32_t internal_total, internal_free_start, internal_free_min;
    uint32_t psram_total, psram_free_start, psram_free_min;
    uint32_t stack_free_min;
} s_ram;

static loc_pose_t start_pose(void) {
    return (loc_pose_t){ CONFIG_LOC_START_X_MM / 1000.0f, CONFIG_LOC_START_Y_MM / 1000.0f,
                         CONFIG_LOC_START_YAW_CDEG / 100.0f * LOC_PI / 180.0f };
}

static void ram_reset(void) {
    s_ram.internal_total = (uint32_t)heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.internal_free_start = s_ram.internal_free_min =
        (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.psram_total = (uint32_t)heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    s_ram.psram_free_start = s_ram.psram_free_min = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    s_ram.stack_free_min = UINT32_MAX;
}

static void ram_sample(void) {
    uint32_t in = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint32_t ps = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    uint32_t st = (uint32_t)uxTaskGetStackHighWaterMark(NULL) * sizeof(StackType_t);
    if (in < s_ram.internal_free_min) s_ram.internal_free_min = in;
    if (ps < s_ram.psram_free_min) s_ram.psram_free_min = ps;
    if (st < s_ram.stack_free_min) s_ram.stack_free_min = st;
}

/* --- scan -> body points ------------------------------------------------------ */

/* Scan points in the body frame at the last frame (the scan's reference time). */
static int body_points(const scan_t *scan, const scan_source_info_t *info, loc_pt_t *out) {
    static uint8_t buf[POINTS_SIZEOF(POINTS_IN_SCAN)];
    icp_points_t *pts = (icp_points_t *)buf;
    const scan_source_sample_t *f = &info->first;
    scan_extract_points(scan, f->x, f->y, f->heading, pts);
    const scan_frame_t *last = &scan->frames[SCAN_NUM_FRAMES - 1];
    loc_pose_t ref = { f->x + last->dx, f->y + last->dy, f->heading + last->dyaw };
    loc_pose_t inv = loc_inverse(ref);
    int n = 0;
    for (size_t k = 0; k < pts->num && n < LOC_MAX_POINTS; k++) {
        loc_pose_t p = loc_compose(inv, (loc_pose_t){ pts->items[k].x, pts->items[k].y, 0 });
        out[n++] = (loc_pt_t){ p.x, p.y };
    }
    return n;
}

/* --- log + upload --------------------------------------------------------------- */

static void log_record(const loc_record_t *rec) {
    if (!s_log) return;
    if (s_log_count >= CONFIG_LOC_LOG_MAX_RECORDS) { s_log_dropped++; return; }
    s_log[s_log_count++] = *rec;
}

static void fill_header(loc_upload_header_t *h, uint8_t type, uint16_t index, uint16_t total) {
    *h = (loc_upload_header_t){ .pkt_type = type, .version = LOC_UPLOAD_VERSION,
                                .drone_id = CONFIG_DRONE_ID, .run_id = s_run_id,
                                .index = index, .total = total };
}

static void send_packet(int sock, const void *data, size_t len) {
    for (int attempt = 0; attempt < 5; attempt++) {
        if (send(sock, data, len, 0) >= 0) break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    vTaskDelay(pdMS_TO_TICKS(LOC_UPLOAD_GAP_MS));
}

static void upload_log(void) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) { ESP_LOGW(TAG, "upload: no socket"); return; }
    struct sockaddr_in dest = { .sin_family = AF_INET, .sin_port = htons(CONFIG_LOC_UPLOAD_PORT) };
    inet_aton(CONFIG_HOST_IPV4_ADDR, &dest.sin_addr);
    connect(sock, (struct sockaddr *)&dest, sizeof dest);
    wifi_set_streaming_paused(true);

    static loc_upload_summary_t sum;
    static loc_upload_record_t pkt;
    const uint16_t total = (uint16_t)(s_log_count + 2);
    memset(&sum, 0, sizeof sum);
    fill_header(&sum.hdr, LOC_PKT_SUMMARY, 0, total);
    strncpy(sum.method, loc_method_name(LOC_METHOD), sizeof sum.method - 1);
    strncpy(sum.map_file, CONFIG_LOC_MAP_FILE, sizeof sum.map_file - 1);
    sum.record_count = s_log_count;
    sum.dropped = s_log_dropped;
    sum.sensor_count = SCAN_NUM_DIRS;
    sum.columns = (uint8_t)scan_get_columns();
    sum.tof_hz = TOF_RANGING_FREQ_HZ;
    memcpy(sum.sensor_yaw_rad, s_sensor_yaw, sizeof sum.sensor_yaw_rad);
    sum.sensor_offset_m = CONFIG_NANOSLAM_SENSOR_OFFSET_MM / 1000.0f;
    loc_pose_t sp = start_pose();
    sum.start_pose[0] = sp.x; sum.start_pose[1] = sp.y; sum.start_pose[2] = sp.yaw;
    sum.init_pose[0] = s_init_pose.x; sum.init_pose[1] = s_init_pose.y; sum.init_pose[2] = s_init_pose.yaw;
    sum.init_score = s_init_score;
    sum.init_ok = s_init_ok;
    sum.gate_max_jump_m = s_gate_cfg.max_jump_m;
    sum.gate_max_jump_rad = s_gate_cfg.max_jump_rad;
    sum.gate_lost_after_ms = (uint32_t)(s_gate_cfg.lost_after_us / 1000);
    sum.accepted = s_gate.accepted; sum.rejected = s_gate.rejected; sum.sent = s_gate.sent;
    sum.internal_total = s_ram.internal_total;
    sum.internal_free_start = s_ram.internal_free_start;
    sum.internal_free_min = s_ram.internal_free_min;
    sum.psram_total = s_ram.psram_total;
    sum.psram_free_start = s_ram.psram_free_start;
    sum.psram_free_min = s_ram.psram_free_min;
    sum.map_bytes = (uint32_t)s_map_bytes;
    sum.log_bytes = (uint32_t)(CONFIG_LOC_LOG_MAX_RECORDS * sizeof(loc_record_t));
    sum.static_bytes = (uint32_t)loc_static_bytes();
    sum.task_stack_size = LOC_TASK_STACK;
    sum.task_stack_free_min = s_ram.stack_free_min;

    loc_upload_end_t end;
    fill_header(&end.hdr, LOC_PKT_END, (uint16_t)(total - 1), total);
    end.record_count = s_log_count;

    for (int rep = 0; rep < CONFIG_LOC_UPLOAD_REPEATS; rep++) {
        send_packet(sock, &sum, sizeof sum);
        for (uint32_t k = 0; k < s_log_count; k++) {
            fill_header(&pkt.hdr, LOC_PKT_RECORD, (uint16_t)(k + 1), total);
            pkt.seq = k;
            pkt.rec = s_log[k];
            send_packet(sock, &pkt, sizeof pkt);
        }
        send_packet(sock, &end, sizeof end);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    close(sock);
    wifi_set_streaming_paused(false);
    ESP_LOGI(TAG, "run %lu uploaded to %s:%d (%lu scans, %lu dropped, x%d)", (unsigned long)s_run_id,
             CONFIG_HOST_IPV4_ADDR, CONFIG_LOC_UPLOAD_PORT, (unsigned long)s_log_count,
             (unsigned long)s_log_dropped, CONFIG_LOC_UPLOAD_REPEATS);
}

/* --- public ----------------------------------------------------------------------- */

void loc_task_init(void) {
    for (int k = 0; k < SCAN_NUM_DIRS; k++)
        s_sensor_yaw[k] = tof_sensor_angle_deg((uint8_t)k) * LOC_PI / 180.0f;
    scan_set_geometry(s_sensor_yaw, CONFIG_NANOSLAM_SENSOR_OFFSET_MM / 1000.0f);
    scan_set_columns(TOF_NATIVE_SIDE);

    /* Copy the embedded blob to the heap (PSRAM): aligned for float access. */
    s_map_bytes = (size_t)(loc_map_end - loc_map_start);
    s_map_copy = heap_caps_malloc(s_map_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_map_copy) s_map_copy = heap_caps_malloc(s_map_bytes, MALLOC_CAP_8BIT);
    s_log = heap_caps_malloc(CONFIG_LOC_LOG_MAX_RECORDS * sizeof(loc_record_t), MALLOC_CAP_SPIRAM);
    if (!s_map_copy || !s_log) {
        ESP_LOGE(TAG, "out of memory (map %u B, log %u B): localisation disabled",
                 (unsigned)s_map_bytes, (unsigned)(CONFIG_LOC_LOG_MAX_RECORDS * sizeof(loc_record_t)));
        return;
    }
    memcpy(s_map_copy, loc_map_start, s_map_bytes);
    loc_err_t err = loc_map_load(s_map_copy, s_map_bytes, LOC_MAP_KIND, &s_map);
    if (err == LOC_OK) err = loc_init(LOC_METHOD, &s_map);
    if (err != LOC_OK) {
        ESP_LOGE(TAG, "map %s rejected (%s): localisation disabled, nothing is sent to PX4",
                 CONFIG_LOC_MAP_FILE, loc_err_name(err));
        return;
    }
    s_gate_cfg = loc_gate_default();
    loc_odom_init(&s_odom);
    s_ready = true;
    ESP_LOGI(TAG, "%s ready: map %s (%u B, %ux%u @ %.2f m), start (%.2f, %.2f, %.1f deg)",
             loc_method_name(LOC_METHOD), CONFIG_LOC_MAP_FILE, (unsigned)s_map_bytes, s_map.w, s_map.h,
             (double)s_map.res, CONFIG_LOC_START_X_MM / 1000.0, CONFIG_LOC_START_Y_MM / 1000.0,
             CONFIG_LOC_START_YAW_CDEG / 100.0);
}

/* --- vision pose stream (EKF2 fusion) -------------------------------------------
 *
 * EKF2 (PX4 v1.15 ev_control.cpp) starts vision fusion only if consecutive
 * samples are < EV_MAX_INTERVAL = 200 ms apart, and stops after 400 ms
 * without one. A match arrives at most every scan (~400 ms), so on its own it
 * never starts fusion (mcl run 2, 2026-12-08: cs_ev_pos stayed 0). This task
 * streams the latest accepted fix at EV_STREAM_HZ, carried forward by EKF2
 * velocity and yaw rate integrated at 50 Hz. Velocity, not EKF2 position:
 * once EKF2 fuses a pose its position moves toward it, and carrying the fix
 * with that position would re-send EKF2's own correction (a constant offset
 * it would keep chasing). Between fixes (rejected scans, places the walls are
 * out of range) the stream carries the last fix on odometry for up to
 * EV_STREAM_MAX_AGE_US with growing variance, so fusion does not stop and
 * restart with a position reset every gap (mcl run 3: 9 restarts, EV fused
 * 39 % of the flight). It stops after that, on disarm, or if the gate is
 * reset. */
#define EV_STREAM_TICK_MS     20                  /* integrate at 50 Hz */
#define EV_STREAM_SEND_EVERY  2                   /* send at 25 Hz */
#define EV_STREAM_HIST        160                 /* 3.2 s of motion history */
#define EV_STREAM_MAX_AGE_US  10000000ULL
#define EV_STREAM_GROW_M_S    0.05f     /* std grows 5 cm per second since the fix */
/* Each fix is re-sent ~EV_STREAM_REPEAT times (25 Hz vs a fix every ~0.4 s).
 * EKF2 takes every message as an independent measurement, so without this it
 * trusted each fix ~10x too much and copied MCL's scan-to-scan noise: in mcl
 * run 4 (2026-12-08) EKF2 wandered 24 x 44 cm in a hover and the corner never
 * settled. Variance is floored at EV_STREAM_MIN_STD and multiplied by the
 * repeat count, so one scan weighs as one measurement. */
#define EV_STREAM_REPEAT      10.0f
#define EV_STREAM_MIN_STD_M   0.10f
#define EV_STREAM_MIN_STD_RAD 0.035f    /* 2 deg */
#define EV_STREAM_PRIORITY    3

typedef struct { uint64_t t_us; loc_pose_t o; } ev_hist_t;

static portMUX_TYPE s_ev_mux = portMUX_INITIALIZER_UNLOCKED;
static struct {
    uint32_t seq;
    bool active;
    loc_pose_t fix;
    float cov[3][3];
    uint64_t t_us;          /* scan time of the fix (ESP clock) */
} s_ev_fix;
static uint32_t s_ev_stream_sent;
#define LOC_MAP_FRAME_HOLD_MS  1000
#define LOC_MAP_FRAME_POS_M    0.30f
#define LOC_MAP_FRAME_YAW_RAD  0.0873f   /* 5 deg */
static volatile int64_t s_map_frame_since_us;   /* 0 = EKF2 not (yet) matching the map pose */

bool loc_map_frame_start(float *x, float *y, float *yaw) {
    int64_t since = s_map_frame_since_us;
    if (since == 0 || esp_timer_get_time() - since < LOC_MAP_FRAME_HOLD_MS * 1000LL) return false;
    loc_pose_t p = start_pose();
    *x = p.x; *y = p.y; *yaw = p.yaw;
    return true;
}

static void ev_publish_fix(const loc_result_t *r, uint64_t t_us) {
    portENTER_CRITICAL(&s_ev_mux);
    s_ev_fix.seq++;
    s_ev_fix.active = true;
    s_ev_fix.fix = r->pose;
    memcpy(s_ev_fix.cov, r->cov, sizeof s_ev_fix.cov);
    s_ev_fix.t_us = t_us;
    portEXIT_CRITICAL(&s_ev_mux);
}

static void ev_stop(void) {
    portENTER_CRITICAL(&s_ev_mux);
    s_ev_fix.active = false;
    portEXIT_CRITICAL(&s_ev_mux);
}

/* Motion history entry nearest to t_us (newest first search). */
static const ev_hist_t *ev_hist_at(const ev_hist_t *h, int count, int head, uint64_t t_us) {
    const ev_hist_t *best = NULL;
    uint64_t best_d = UINT64_MAX;
    for (int k = 0; k < count; k++) {
        const ev_hist_t *e = &h[(head - 1 - k + EV_STREAM_HIST) % EV_STREAM_HIST];
        uint64_t d = e->t_us > t_us ? e->t_us - t_us : t_us - e->t_us;
        if (d < best_d) { best_d = d; best = e; }
        if (e->t_us < t_us) break;   /* older from here on */
    }
    return best_d <= 100000 ? best : NULL;
}

static void ev_stream_task(void *arg) {
    (void)arg;
    static ev_hist_t hist[EV_STREAM_HIST];
    int head = 0, count = 0, tick = 0;
    loc_pose_t o = {0};             /* EKF2 velocity + yaw rate integrated, EKF2 NED axes */
    uint64_t last_us = 0;
    uint32_t anchored_seq = 0;
    loc_pose_t map_T_o = {0};
    bool anchored = false;
    TickType_t wake = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(EV_STREAM_TICK_MS));
        drone_state_t st = mavlink_get_state();
        uint64_t now = (uint64_t)esp_timer_get_time();
        if (!st.last_pos_ms || !isfinite(st.vx) || !isfinite(st.heading)) continue;
        if (last_us == 0) { o.yaw = st.heading; last_us = now; }
        float dt = (float)(now - last_us) * 1e-6f;
        last_us = now;
        if (dt > 0.0f && dt < 0.2f) {
            o.x += st.vx * dt;
            o.y += st.vy * dt;
            o.yaw = loc_wrap(o.yaw + st.yawspeed * dt);
        }
        hist[head] = (ev_hist_t){ now, o };
        head = (head + 1) % EV_STREAM_HIST;
        if (count < EV_STREAM_HIST) count++;

        portENTER_CRITICAL(&s_ev_mux);
        bool active = s_ev_fix.active;
        uint32_t seq = s_ev_fix.seq;
        loc_pose_t fix = s_ev_fix.fix;
        uint64_t fix_t = s_ev_fix.t_us;
        float cov[3][3];
        memcpy(cov, s_ev_fix.cov, sizeof cov);
        portEXIT_CRITICAL(&s_ev_mux);

        if (!active || now - fix_t > EV_STREAM_MAX_AGE_US) { anchored = false; s_map_frame_since_us = 0; continue; }
        if (seq != anchored_seq) {
            const ev_hist_t *e = ev_hist_at(hist, count, head, fix_t);
            if (!e) { anchored = false; continue; }
            map_T_o = loc_compose(fix, loc_inverse(e->o));
            anchored_seq = seq;
            anchored = true;
        }
        if (!anchored || ++tick % EV_STREAM_SEND_EVERY) continue;
        loc_pose_t pose = loc_compose(map_T_o, o);
        float age_s = (float)(now - fix_t) * 1e-6f, grow = EV_STREAM_GROW_M_S * age_s;
        const float vmin = EV_STREAM_MIN_STD_M * EV_STREAM_MIN_STD_M, amin = EV_STREAM_MIN_STD_RAD * EV_STREAM_MIN_STD_RAD;
        cov[0][0] = EV_STREAM_REPEAT * fmaxf(cov[0][0], vmin) + grow * grow;
        cov[1][1] = EV_STREAM_REPEAT * fmaxf(cov[1][1], vmin) + grow * grow;
        cov[0][1] *= EV_STREAM_REPEAT;
        cov[2][2] = EV_STREAM_REPEAT * fmaxf(cov[2][2], amin) + (0.01f * age_s) * (0.01f * age_s);
        /* EKF2 in the map frame (EV fused): its pose agrees with ours */
        bool agrees = hypotf(st.x - pose.x, st.y - pose.y) < LOC_MAP_FRAME_POS_M &&
                      fabsf(loc_wrap(st.heading - pose.yaw)) < LOC_MAP_FRAME_YAW_RAD;
        if (!agrees) s_map_frame_since_us = 0;
        else if (s_map_frame_since_us == 0) s_map_frame_since_us = (int64_t)now;
        mavlink_message_t msg;
        ev_pack(&msg, OBC_SYSID, OBC_COMPID, now, pose, cov, st.z, st.roll, st.pitch);
        mavlink_send_message(&msg);
        s_ev_stream_sent++;
    }
}

void loc_request_upload(void) { s_upload_requested = true; }

void loc_task(void *arg) {
    (void)arg;
    if (!s_ready) vTaskDelete(NULL);
    xTaskCreatePinnedToCore(ev_stream_task, "ev_stream", 4096, NULL, EV_STREAM_PRIORITY, NULL, LOC_TASK_CORE);
    ram_reset();
    static scan_t scan;
    static scan_source_info_t info;
    static loc_pt_t body[LOC_MAX_POINTS];
    static loc_record_t rec;
    static loc_init_stack_t stack;
    bool was_armed = false, have_ref = false, need_arm_odom = false;
    loc_pose_t prev_ref_odom = {0}, odom_at_arm = {0};

    for (;;) {
        drone_state_t st = mavlink_get_state();
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        bool just_armed = st.armed && !was_armed;
        if (just_armed) {
            s_log_count = s_log_dropped = 0;
            s_run_id = now_ms;
            s_init_ok = false;
            s_init_score = 0.0f;
            loc_init_stack_reset(&stack);
            need_arm_odom = true;
            ram_reset();
            ESP_LOGI(TAG, "armed: logging run %lu; init in the first settled hover", (unsigned long)s_run_id);
        } else if (!st.armed && was_armed) {
            upload_log();
        }
        was_armed = st.armed;
        if (s_upload_requested && !st.armed && !was_armed) {
            s_upload_requested = false;
            if (s_log_count) {
                ESP_LOGI(TAG, "log re-send requested");
                upload_log();
            } else {
                ESP_LOGW(TAG, "log re-send requested, but no flight logged since boot");
            }
        }
        /* Arming, disarm (upload) and re-send above only need the arm state:
         * they must not wait for fresh pose/ToF data, which can stop after
         * landing (mcl run 5: no upload, no re-send). */
        bool fresh = st.last_pos_ms && st.last_att_ms && now_ms - st.last_pos_ms <= LOC_POSE_MAX_AGE_MS &&
                     now_ms - st.last_att_ms <= LOC_POSE_MAX_AGE_MS && isfinite(st.vx) && isfinite(st.heading);
        if (!fresh || !tof_all_sensors_fresh(200)) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }

        scan_source_acquire(&scan, &info);
        for (int i = 0; i < SCAN_NUM_FRAMES; i++)
            loc_odom_update(&s_odom, info.samples[i].x, info.samples[i].y, info.samples[i].heading,
                            info.samples[i].yawspeed, info.samples[i].t_us);
        const scan_source_sample_t *last = &info.samples[SCAN_NUM_FRAMES - 1];
        loc_pose_t odom = s_odom.pose;
        /* Independent odometry for the gate's check (loc_gate.h); none until PX4 streams flow */
        flow_odom_t fo = mavlink_get_flow_odom();
        loc_indep_t indep = { fo.pose, fo.path_m };
        const loc_indep_t *indep_p = fo.samples > 0 ? &indep : NULL;
        if (need_arm_odom) { odom_at_arm = odom; need_arm_odom = false; }   /* first scan after arming */
        int n = body_points(&scan, &info, body);
        loc_pose_t delta = have_ref ? loc_odom_delta(prev_ref_odom, odom) : (loc_pose_t){0};
        prev_ref_odom = odom;
        have_ref = true;

        memset(&rec, 0, sizeof rec);
        loc_result_t r;
        memset(&r, 0, sizeof r);
        r.n = (uint16_t)n;
        int64_t t0 = esp_timer_get_time();
        bool send = false;
        experiment_status_t ex0 = experiment_status();
        if (!st.armed) {
            r.status = LOC_ST_WAIT_INIT;           /* on the ground: nothing to match against */
        } else if (!s_init_ok) {
            r.status = LOC_ST_WAIT_INIT;
            bool settled_hover = ex0.phase == EXP_DWELL && ex0.corner == 0 &&
                                 ex0.settled_ms >= LOC_INIT_SETTLED_MS;
            if (settled_hover) {
                loc_init_stack_add(&stack, body, n, odom);
                rec.flags |= LOC_REC_INIT_STACK;
                if (loc_init_stack_full(&stack)) {
                    loc_pose_t prior = loc_compose(start_pose(), loc_odom_delta(odom_at_arm, stack.last_odom));
                    loc_init_result_t ir;
                    loc_init_search(&stack, prior, (uint32_t)esp_timer_get_time() | 1u, &ir);
                    rec.flags |= LOC_REC_INIT;
                    ESP_LOGI(TAG, "init %s: prior (%.3f, %.3f, %.1f deg) -> map (%.3f, %.3f, %.1f deg) score %.2f, "
                             "%u/%u candidates, %d points", ir.ok ? "ok" : "FAILED", (double)prior.x, (double)prior.y,
                             (double)(prior.yaw * 180.0f / LOC_PI), (double)ir.pose.x, (double)ir.pose.y,
                             (double)(ir.pose.yaw * 180.0f / LOC_PI), (double)ir.score, ir.accepted, ir.candidates,
                             stack.n);
                    if (ir.ok) {
                        s_init_ok = true;
                        s_init_pose = ir.pose;
                        s_init_score = ir.score;
                        loc_gate_init(&s_gate, loc_compose(ir.pose, loc_inverse(stack.last_odom)), last->t_us, true);
                        r.pose = ir.pose;
                        r.score = ir.score;
                        r.status = LOC_ST_OK;
                        r.accept = true;
                    }
                    loc_init_stack_reset(&stack);   /* failed: try again on the next scans of this hover */
                }
            }
        } else {
            loc_pose_t guess = loc_gate_guess(&s_gate, odom);
            rec.guess[0] = guess.x; rec.guess[1] = guess.y; rec.guess[2] = guess.yaw;
            loc_localise(body, n, guess, delta, &r);
            uint32_t refused_before = s_gate.inconsistent;
            send = loc_gate_update(&s_gate, &s_gate_cfg, odom, indep_p, &r, last->t_us);
            if (s_gate.inconsistent != refused_before)
                ESP_LOGW(TAG, "fix refused by the flow check: correction %.2f m / %+.1f deg after %.1f m of flow "
                         "(%lu refused)", (double)hypotf(s_gate.last_corr.x, s_gate.last_corr.y),
                         (double)(s_gate.last_corr.yaw * 180.0f / LOC_PI),
                         (double)(indep.path_m - s_gate.ind_path0), (unsigned long)s_gate.inconsistent);
            if (!indep_p) {
                static bool said;
                if (!said) { ESP_LOGW(TAG, "no OPTICAL_FLOW_RAD from PX4: fixes are not checked against flow"); said = true; }
            }
            if ((LOC_METHOD == LOC_METHOD_MCL || LOC_METHOD == LOC_METHOD_AMCL) && loc_gate_should_reseed(&s_gate)) {
                loc_reset(guess, LOC_GATE_RESEED_XY_M, LOC_GATE_RESEED_YAW_RAD, (uint32_t)esp_timer_get_time() | 1u);
                rec.flags |= LOC_REC_RESEED;
            }
        }
        r.us = (uint32_t)(esp_timer_get_time() - t0);

        if (send) {
            /* to PX4 through the 20+ Hz stream (ev_stream_task) */
            ev_publish_fix(&r, last->t_us);
            rec.latency_us = (uint32_t)((uint64_t)esp_timer_get_time() - last->t_us);
            rec.flags |= LOC_REC_SENT;
        } else if (!st.armed) {
            ev_stop();   /* in flight the stream ages out on its own (EV_STREAM_MAX_AGE_US) */
        }
        ram_sample();

        drone_state_t now = mavlink_get_state();
        experiment_status_t ex = experiment_status();
        rec.t_us = last->t_us;
        rec.px4_boot_ms = now.pos_boot_ms;
        rec.ekf[0] = now.x; rec.ekf[1] = now.y; rec.ekf[2] = last->heading;
        rec.odom[0] = odom.x; rec.odom[1] = odom.y; rec.odom[2] = odom.yaw;
        rec.pose[0] = r.pose.x; rec.pose[1] = r.pose.y; rec.pose[2] = r.pose.yaw;
        rec.cov[0] = r.cov[0][0]; rec.cov[1] = r.cov[0][1]; rec.cov[2] = r.cov[0][2];
        rec.cov[3] = r.cov[1][1]; rec.cov[4] = r.cov[1][2]; rec.cov[5] = r.cov[2][2];
        rec.score = r.score;
        rec.n = r.n; rec.matched = r.matched; rec.iterations = r.iterations;
        rec.status = (uint8_t)r.status;
        rec.flags |= (r.accept ? LOC_REC_ACCEPT : 0) | (s_gate.sending ? LOC_REC_SENDING : 0) |
                     (st.armed ? LOC_REC_ARMED : 0);
        rec.match_us = r.us;
        rec.phase = ex.phase; rec.corner = ex.corner;
        rec.seq = s_seq++;
        rec.first[0] = info.first.x; rec.first[1] = info.first.y; rec.first[2] = info.first.heading;
        for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
            rec.frames[f].dx = scan.frames[f].dx;
            rec.frames[f].dy = scan.frames[f].dy;
            rec.frames[f].dyaw = scan.frames[f].dyaw;
            memcpy(rec.frames[f].dists, scan.frames[f].dists, sizeof rec.frames[f].dists);
        }
        if (st.armed) log_record(&rec);

        ESP_LOGI(TAG, "#%u %s n=%d score=%.2f (%.2f,%.2f,%.1f) %s%s %lu us, ev stream %lu",
                 (unsigned)rec.seq, loc_status_name(r.status), n, (double)r.score, (double)r.pose.x,
                 (double)r.pose.y, (double)(r.pose.yaw * 180.0f / LOC_PI), r.accept ? "accept" : "reject",
                 send ? " sent" : "", (unsigned long)r.us, (unsigned long)s_ev_stream_sent);
    }
}

#else

void loc_request_upload(void) {}
bool loc_map_frame_start(float *x, float *y, float *yaw) { (void)x; (void)y; (void)yaw; return false; }

#endif /* CONFIG_LOC_ENABLED */
