/* Runs the drone's real main/team_task.c on a laptop: one process per drone,
 * ESP-NOW replaced by UDP on this machine with packet loss, the recorder by
 * one of the flights in main/team_selftest.bin. See run.sh. */

#include <arpa/inet.h>
#include <math.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include "esp_stubs.h"
#include "mavlink_task.h"
#include "scan.h"
#include "team_task.h"
#include "tm_link.h"
#include "tof_task.h"
#include "wifi_task.h"

#define RADIO_PORT 5910
static double s_loss;
static int s_self = CONFIG_TEAMMERGE_SLOT, s_radio;
static esp_now_recv_cb_t s_cb;

int64_t esp_timer_get_time(void) {
    static int64_t t0;
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    int64_t t = ts.tv_sec * 1000000LL + ts.tv_nsec / 1000;
    if (!t0) t0 = t - 1000;
    return t - t0;
}
uint32_t esp_random(void) { return arc4random(); }
void vTaskDelay(TickType_t t) { usleep(t * 1000); }

struct queue { pthread_mutex_t m; uint8_t *buf; size_t size; int len, n, head; };
QueueHandle_t xQueueCreateStatic(int len, size_t size, uint8_t *storage, StaticQueue_t *c) {
    (void)c;
    QueueHandle_t q = calloc(1, sizeof(*q));
    pthread_mutex_init(&q->m, NULL);
    q->buf = storage; q->size = size; q->len = len;
    return q;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t w) {
    (void)w;
    pthread_mutex_lock(&q->m);
    const bool ok = q->n < q->len;
    if (ok) memcpy(q->buf + (size_t)((q->head + q->n++) % q->len) * q->size, item, q->size);
    pthread_mutex_unlock(&q->m);
    return ok;
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait) {
    for (;;) {
        pthread_mutex_lock(&q->m);
        const bool ok = q->n > 0;
        if (ok) { memcpy(item, q->buf + (size_t)q->head * q->size, q->size); q->head = (q->head + 1) % q->len; q->n--; }
        pthread_mutex_unlock(&q->m);
        if (ok || wait == 0) return ok;
        usleep(1000);
        wait--;
    }
}
typedef struct { void (*fn)(void *); void *arg; } start_t;
static void *thread(void *p) { start_t s = *(start_t *)p; s.fn(s.arg); return NULL; }
BaseType_t xTaskCreatePinnedToCoreWithCaps(void (*fn)(void *), const char *n, uint32_t st, void *arg, int pr,
                                           TaskHandle_t *h, int core, int caps) {
    (void)n; (void)st; (void)pr; (void)h; (void)core; (void)caps;
    static start_t s;
    s = (start_t){fn, arg};
    pthread_t t;
    return pthread_create(&t, NULL, thread, &s) == 0;
}

static struct sockaddr_in addr(int slot) {
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons((uint16_t)(RADIO_PORT + slot))};
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
}
static void *listen_radio(void *arg) {
    (void)arg;
    uint8_t b[2048];
    for (;;) {
        ssize_t n = recv(s_radio, b, sizeof(b), 0);
        if (n > 0 && s_cb) s_cb(NULL, b, (int)n);
    }
    return NULL;
}
esp_err_t esp_now_init(void) {
    s_radio = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in a = addr(s_self);
    if (bind(s_radio, (struct sockaddr *)&a, sizeof(a))) return ESP_FAIL;
    pthread_t t;
    return pthread_create(&t, NULL, listen_radio, NULL);
}
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb) { s_cb = cb; return ESP_OK; }
esp_err_t esp_now_get_version(uint32_t *v) { *v = 2; return ESP_OK; }
esp_err_t esp_now_send(const uint8_t *to, const void *d, size_t len) {
    (void)to;
    for (int i = 0; i < 3; i++) {
        if (i == s_self || arc4random() / 4294967296.0 < s_loss) continue;
        struct sockaddr_in a = addr(i);
        sendto(s_radio, d, len, 0, (struct sockaddr *)&a, sizeof(a));
    }
    return ESP_OK;
}
esp_err_t esp_wifi_get_channel(uint8_t *ch, wifi_second_chan_t *s) { *ch = 6; *s = 0; return ESP_OK; }

/* The rest of the firmware, as team_task.c sees it */
drone_state_t mavlink_get_state(void) {
    drone_state_t s = {0};
    s.last_pos_ms = s.last_att_ms = (uint32_t)(esp_timer_get_time() / 1000);
    return s;
}
tof_health_t tof_get_health(uint32_t m) { (void)m; tof_health_t h = {.online_mask = 0xff, .fresh_mask = 0xff}; return h; }
float tof_sensor_angle_deg(uint8_t k) { return (float)(((1 - (int)k) * 45 + 360) % 360); }
bool wifi_is_connected(void) { return true; }
bool wifi_streaming_paused(void) { return false; }

__asm__(".section __DATA,__const\n.globl _binary_team_selftest_bin_start\n.globl _binary_team_selftest_bin_end\n"
        "_binary_team_selftest_bin_start:\n.incbin \"" SELFTEST_BIN "\"\n_binary_team_selftest_bin_end:\n.byte 0\n.text\n");
extern const uint8_t blob[] __asm__("_binary_team_selftest_bin_start");

/* usage: drone LOSS PERIOD_MS [restart-after-keyframes] */
int main(int argc, char **argv) {
    s_loss = argc > 1 ? atof(argv[1]) : 0;
    const int period = argc > 2 ? atoi(argv[2]) : 300, restart = argc > 3 ? atoi(argv[3]) : 0;
    setvbuf(stdout, NULL, _IOLBF, 0);
    float yaw[8];
    for (int k = 0; k < 8; k++) yaw[k] = tof_sensor_angle_deg((uint8_t)k) * 3.14159265f / 180.0f;
    scan_set_geometry(yaw, 0.037f);
    scan_set_columns(8);
    team_init();
    sleep(14);
    uint16_t events;
    memcpy(&events, blob + 4, 2);
    for (int pass = restart ? 0 : 1; pass < 2; pass++) {
        team_new_run();
        int sent = 0;
        for (int i = 0; i < events && (pass == 1 || sent < restart); i++) {
            const uint8_t *p = blob + 44 + i * 720;
            uint16_t d;
            float v[4];
            memcpy(&d, p, 2);
            memcpy(v, p + 4, sizeof(v));
            if (d != s_self) continue;
            scan_t sc = {0};
            for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
                memcpy(&sc.frames[f].dx, p + 20 + f * 140, 12);
                memcpy(sc.frames[f].dists, p + 20 + f * 140 + 12, 128);
            }
            /* raw odometry: any frame will do, team_task must undo it */
            const float a = 0.7f + s_self, c = cosf(a), s = sinf(a);
            for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
                const float x = sc.frames[f].dx, y = sc.frames[f].dy;
                sc.frames[f].dx = c * x - s * y;
                sc.frames[f].dy = s * x + c * y;
            }
            team_submit_keyframe(3 + c * v[1] - s * v[2], -4 + s * v[1] + c * v[2], v[3] + a,
                                 5000 + (uint32_t)(v[0] * 1000), &sc);
            sent++;
            usleep((useconds_t)period * 1000);
        }
    }
    sleep(25);
    return 0;
}
