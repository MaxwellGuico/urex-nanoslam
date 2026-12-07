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
 * On the ground (disarmed) the task first searches around the configured
 * start-box pose until a scan matches; poses are then sent before takeoff so
 * EKF2's frame lines up with the map. Every scan from arming to disarming is
 * logged in PSRAM and uploaded to the laptop after landing (loc_upload.h).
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

/* --- ground init: search around the start-box pose ---------------------------- */

/* Returns true and the best accepted map pose for this scan. */
static bool init_search(const loc_pt_t *body, int n, loc_pose_t prior, loc_pose_t *best, float *best_score) {
    loc_result_t r;
    bool found = false;
    *best_score = -1.0f;
    if (LOC_METHOD == LOC_METHOD_MCL || LOC_METHOD == LOC_METHOD_AMCL) {
        loc_reset(prior, 0.15f, 6.0f * LOC_PI / 180.0f, (uint32_t)esp_timer_get_time() | 1u);
        const loc_pose_t zero = {0};
        for (int k = 0; k < 10; k++) loc_localise(body, n, prior, zero, &r);
        if (r.accept) { *best = r.pose; *best_score = r.score; found = true; }
        return found;
    }
    const loc_pose_t zero = {0};
    for (int dyaw = -4; dyaw <= 4; dyaw++) {           /* +-10 deg, 2.5 deg steps */
        for (int dx = -1; dx <= 1; dx++) {             /* +-0.2 m, 0.2 m steps */
            for (int dy = -1; dy <= 1; dy++) {
                loc_pose_t g = { prior.x + 0.2f * dx, prior.y + 0.2f * dy,
                                 loc_wrap(prior.yaw + dyaw * 2.5f * LOC_PI / 180.0f) };
                loc_localise(body, n, g, zero, &r);
                if (r.accept && r.score > *best_score) { *best = r.pose; *best_score = r.score; found = true; }
            }
        }
    }
    return found;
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

void loc_task(void *arg) {
    (void)arg;
    if (!s_ready) vTaskDelete(NULL);
    ram_reset();
    static scan_t scan;
    static scan_source_info_t info;
    static loc_pt_t body[LOC_MAX_POINTS];
    static loc_record_t rec;
    bool was_armed = false, have_ref = false;
    loc_pose_t prev_ref_odom = {0};

    for (;;) {
        drone_state_t st = mavlink_get_state();
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000);
        bool fresh = st.last_pos_ms && st.last_att_ms && now_ms - st.last_pos_ms <= LOC_POSE_MAX_AGE_MS &&
                     now_ms - st.last_att_ms <= LOC_POSE_MAX_AGE_MS && isfinite(st.vx) && isfinite(st.heading);
        if (!fresh || !tof_all_sensors_fresh(200)) { vTaskDelay(pdMS_TO_TICKS(100)); continue; }

        if (st.armed && !was_armed) {
            s_log_count = s_log_dropped = 0;
            s_run_id = now_ms;
            ram_reset();
            ESP_LOGI(TAG, "armed: logging run %lu (init %s)", (unsigned long)s_run_id, s_init_ok ? "ok" : "NOT ok");
        } else if (!st.armed && was_armed) {
            upload_log();
        }
        was_armed = st.armed;

        scan_source_acquire(&scan, &info);
        for (int i = 0; i < SCAN_NUM_FRAMES; i++)
            loc_odom_update(&s_odom, info.samples[i].vn, info.samples[i].ve, info.samples[i].heading,
                            info.samples[i].yawspeed, info.samples[i].t_us);
        const scan_source_sample_t *last = &info.samples[SCAN_NUM_FRAMES - 1];
        loc_pose_t odom = s_odom.pose;
        int n = body_points(&scan, &info, body);
        loc_pose_t delta = have_ref ? loc_odom_delta(prev_ref_odom, odom) : (loc_pose_t){0};
        prev_ref_odom = odom;
        have_ref = true;

        memset(&rec, 0, sizeof rec);
        loc_result_t r;
        int64_t t0 = esp_timer_get_time();
        bool send = false;
        if (!s_init_ok && !st.armed) {
            /* Ground init: search around the start box; until it succeeds nothing is sent. */
            loc_pose_t prior = start_pose(), best = prior;
            float score = 0.0f;
            if (init_search(body, n, prior, &best, &score)) {
                s_init_ok = true;
                s_init_pose = best;
                s_init_score = score;
                loc_gate_init(&s_gate, loc_compose(best, loc_inverse(odom)), last->t_us, true);
                ESP_LOGI(TAG, "init ok: map (%.3f, %.3f, %.1f deg) score %.2f, %d points",
                         (double)best.x, (double)best.y, (double)(best.yaw * 180.0f / LOC_PI), (double)score, n);
            } else {
                loc_gate_init(&s_gate, loc_compose(prior, loc_inverse(odom)), last->t_us, false);
                ESP_LOGW(TAG, "init: no match around the start box yet (%d points)", n);
            }
            memset(&r, 0, sizeof r);
            r.pose = s_init_ok ? best : prior;
            r.status = s_init_ok ? LOC_ST_OK : LOC_ST_LOW_OVERLAP;
            r.score = s_init_ok ? score : 0.0f;
            r.n = (uint16_t)n;
            r.accept = s_init_ok;
            rec.flags |= LOC_REC_INIT;
        } else {
            if (!s_init_ok && st.armed && s_gate.accepted == 0 && s_gate.rejected == 0)
                loc_gate_init(&s_gate, loc_compose(start_pose(), loc_inverse(odom)), last->t_us, false);
            loc_pose_t guess = loc_gate_guess(&s_gate, odom);
            rec.guess[0] = guess.x; rec.guess[1] = guess.y; rec.guess[2] = guess.yaw;
            loc_localise(body, n, guess, delta, &r);
            send = loc_gate_update(&s_gate, &s_gate_cfg, odom, &r, last->t_us);
        }
        r.us = (uint32_t)(esp_timer_get_time() - t0);

        if (send) {
            mavlink_message_t msg;
            ev_pack(&msg, OBC_SYSID, OBC_COMPID, last->t_us, r.pose, r.cov, last->z, last->roll, last->pitch);
            mavlink_send_message(&msg);
            rec.latency_us = (uint32_t)((uint64_t)esp_timer_get_time() - last->t_us);
            rec.flags |= LOC_REC_SENT;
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

        ESP_LOGI(TAG, "#%u %s n=%d score=%.2f (%.2f,%.2f,%.1f) %s%s %lu us",
                 (unsigned)rec.seq, loc_status_name(r.status), n, (double)r.score, (double)r.pose.x,
                 (double)r.pose.y, (double)(r.pose.yaw * 180.0f / LOC_PI), r.accept ? "accept" : "reject",
                 send ? " sent" : "", (unsigned long)r.us);
    }
}

#endif /* CONFIG_LOC_ENABLED */
