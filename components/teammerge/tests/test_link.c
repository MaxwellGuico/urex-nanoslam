/* Host test of the keyframe exchange: three drones on a broadcast channel that
 * loses packets, goes silent, and has a drone reboot in the middle. Every
 * drone must end up with every teammate's keyframes, in order and unchanged. */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "tm_link.h"

#define N 3
#define QLEN 64

typedef struct { uint8_t data[TM_LINK_MAX_PACKET]; size_t len; } packet_t;
typedef struct {
    int id;
    tm_link_t link;
    tm_ctx_t *tm;
    packet_t q[QLEN];
    int nq;
    uint32_t epoch;            /* changes the content of keyframes between runs */
} drone_t;

static drone_t D[N];
static double s_loss;
static bool s_cut[N];
static unsigned s_rng = 1;
static double rnd(void) { s_rng = s_rng * 1103515245u + 12345u; return ((s_rng >> 8) & 0xffff) / 65536.0; }

/* Keyframe content is a function of (drone, epoch, index), so it can be checked */
static void make(int d, uint32_t epoch, int k, tm_pose_t *p, scan_t *s, float *t) {
    memset(s, 0, sizeof(*s));
    p->x = d + 0.01f * k; p->y = epoch + 0.5f; p->yaw = 0.001f * k;
    *t = 1.5f * k;
    s->pose = (uint16_t)k;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        s->frames[f].dx = 0.01f * f;
        for (int i = 0; i < SCAN_NUM_DIRS; i++)
            for (int c = 0; c < SCAN_NUM_COLS; c++)
                s->frames[f].dists[i][c] = (int16_t)(400 + (d * 7 + epoch * 11 + k * 13 + f * 17 + i * 19 + c * 23) % 2000);
    }
}

static bool ch_send(void *ctx, const void *data, size_t len) {
    drone_t *me = ctx;
    for (int i = 0; i < N; i++) {
        if (i == me->id || s_cut[i] || s_cut[me->id] || rnd() < s_loss || D[i].nq >= QLEN) continue;
        memcpy(D[i].q[D[i].nq].data, data, len);
        D[i].q[D[i].nq++].len = len;
    }
    return rnd() > 0.02; /* the radio queue is sometimes full */
}
static bool get_own(void *ctx, int i, tm_pose_t *p, scan_t *s, float *t) {
    drone_t *me = ctx;
    return tm_get_keyframe(me->tm, (uint8_t)me->id, i, p, s, t);
}
static void on_reset(void *ctx, uint8_t d) { tm_reset_drone(((drone_t *)ctx)->tm, d); }
static bool on_kf(void *ctx, uint8_t d, int i, const tm_pose_t *p, const scan_t *s, float t) {
    drone_t *me = ctx;
    assert(i == tm_keyframe_count(me->tm, d));
    return tm_add_keyframe(me->tm, d, p, s, t) == i;
}

static void boot(int i, uint32_t run) {
    tm_options_t o = tm_default_options();
    o.match = false; /* content is not a real scan */
    if (D[i].tm) tm_destroy(D[i].tm);
    D[i].id = i;
    D[i].nq = 0;
    D[i].tm = tm_create((uint8_t)i, &o);
    assert(D[i].tm);
    const tm_link_ops_t ops = {&D[i], ch_send, get_own, on_reset, on_kf};
    tm_link_init(&D[i].link, (uint8_t)i, 5, run, &ops);
}

static void record(int i) {
    tm_pose_t p; scan_t s; float t;
    int k = tm_keyframe_count(D[i].tm, (uint8_t)i);
    make(i, D[i].epoch, k, &p, &s, &t);
    assert(tm_add_keyframe(D[i].tm, (uint8_t)i, &p, &s, t) == k);
    tm_link_set_count(&D[i].link, (uint16_t)(k + 1));
}

/* Runs from *now for ms milliseconds, a keyframe per drone every 1.5 s if rec */
static void run(uint32_t *now, uint32_t ms, bool rec) {
    for (uint32_t end = *now + ms; *now < end; *now += 20) {
        for (int i = 0; i < N; i++) {
            for (int q = 0; q < D[i].nq; q++) tm_link_receive(&D[i].link, D[i].q[q].data, D[i].q[q].len, *now);
            D[i].nq = 0;
            if (rec && (*now + 500 * i) % 1500 == 0) record(i);
            tm_link_tick(&D[i].link, *now);
        }
    }
}

static void check(const char *what) {
    tm_pose_t p, q; scan_t s, r; float t, u;
    for (int i = 0; i < N; i++)
        for (int d = 0; d < N; d++) {
            int n = tm_keyframe_count(D[d].tm, (uint8_t)d);
            if (tm_keyframe_count(D[i].tm, (uint8_t)d) != n)
                printf("%s: drone %d holds %d of drone %d's %d\n", what, i, tm_keyframe_count(D[i].tm, (uint8_t)d), d, n);
            assert(tm_keyframe_count(D[i].tm, (uint8_t)d) == n);
            for (int k = 0; k < n; k++) {
                make(d, D[d].epoch, k, &p, &s, &t);
                assert(tm_get_keyframe(D[i].tm, (uint8_t)d, k, &q, &r, &u));
                assert(fabsf(p.x - q.x) < 1e-6f && p.y == q.y && t == u);
                for (int f = 0; f < SCAN_NUM_FRAMES; f++)
                    assert(memcmp(s.frames[f].dists, r.frames[f].dists, sizeof(s.frames[f].dists)) == 0);
            }
        }
    printf("%-34s ok: %d/%d/%d keyframes everywhere; drone 0 sent %u packets, %u repeats, %u duplicates heard\n", what,
           tm_keyframe_count(D[0].tm, 0), tm_keyframe_count(D[1].tm, 1), tm_keyframe_count(D[2].tm, 2),
           D[0].link.stats.tx, D[0].link.stats.resent, D[0].link.stats.rx_duplicate);
}

int main(void) {
    uint32_t now = 1500;
    for (int i = 0; i < N; i++) boot(i, 100 + (uint32_t)i);

    run(&now, 30000, true);
    run(&now, 2000, false);
    check("clean channel");
    assert(D[0].link.stats.resent <= 2); /* only the simulated full radio queue */

    s_loss = 0.4;
    run(&now, 60000, true);
    s_loss = 0.1;
    run(&now, 8000, false);
    check("40% loss for 60 s");

    s_cut[1] = true;
    run(&now, 45000, true);
    assert(!tm_link_peer_alive(&D[0].link, 1, now));
    s_cut[1] = false;
    uint32_t t0 = now;
    run(&now, 10000, true);
    run(&now, 2000, false);
    check("drone 1 out of range for 45 s");
    (void)t0;

    /* Drone 2 reboots: its map is gone and it must get everything again */
    D[2].epoch = 1;
    boot(2, 999);
    s_loss = 0.2;
    run(&now, 30000, true);
    s_loss = 0.05;
    run(&now, 10000, false);
    check("drone 2 rebooted, 20% loss");
    assert(D[0].link.stats.peer_restarts == 1 && D[1].link.stats.peer_restarts == 1);

    /* Drone 0 lands and arms again: new run, keeps what it has of the others */
    tm_reset_drone(D[0].tm, 0);
    D[0].epoch = 2;
    tm_link_new_run(&D[0].link, 4242);
    run(&now, 15000, true);
    run(&now, 4000, false);
    check("drone 0 started a new run");

    /* Garbage, another team, and a wrongly numbered drone are ignored */
    const tm_link_stats_t b = D[0].link.stats;
    tm_link_header_t h = {TM_LINK_MAGIC, TM_LINK_VERSION, TM_LINK_STATUS, 6, 1, 0, 7, {{0, 0}}};
    tm_link_receive(&D[0].link, &h, sizeof(h), now);
    tm_link_receive(&D[0].link, &h, 5, now);
    h.group = 5; h.from = 0;
    tm_link_receive(&D[0].link, &h, sizeof(h), now);
    tm_link_keyframe_t bad;
    memset(&bad, 0, sizeof(bad));
    bad.hdr = h; bad.hdr.from = 1; bad.hdr.type = TM_LINK_KEYFRAME; bad.hdr.run = D[0].link.peer[1].run;
    bad.index = D[0].link.peer[1].have; bad.pose[0] = NAN;
    tm_link_receive(&D[0].link, &bad, sizeof(bad), now);
    assert(D[0].link.stats.rx_bad == b.rx_bad + 3 && D[0].link.stats.slot_conflict == b.slot_conflict + 1);

    for (int i = 0; i < N; i++) tm_destroy(D[i].tm);
    printf("link tests passed\n");
    return 0;
}
