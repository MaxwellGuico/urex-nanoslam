/* Keyframe exchange between drones. See include/tm_link.h. */

#include "tm_link.h"

#include <math.h>
#include <string.h>

void tm_link_init(tm_link_t *l, uint8_t self, uint8_t group, uint32_t run, const tm_link_ops_t *ops) {
    memset(l, 0, sizeof(*l));
    l->ops = *ops;
    l->self = self;
    l->group = group;
    l->run = run ? run : 1;
}

void tm_link_new_run(tm_link_t *l, uint32_t run) {
    if (run == 0) run = 1;
    if (run == l->run) run = run + 1 ? run + 1 : 1;
    l->run = run;
    l->count = l->sent = 0;
    for (int d = 0; d < TM_MAX_DRONES; d++) l->peer[d].has_of_mine = 0;
}

void tm_link_set_count(tm_link_t *l, uint16_t count) { l->count = count; }

bool tm_link_peer_alive(const tm_link_t *l, uint8_t drone, uint32_t now_ms) {
    if (drone >= TM_MAX_DRONES || drone == l->self || l->peer[drone].run == 0) return false;
    return now_ms - l->peer[drone].last_heard_ms <= TM_LINK_ALIVE_MS;
}

/* ---- receiving -------------------------------------------------------------- */

static bool sane(const tm_link_keyframe_t *k) {
    float v[4];
    memcpy(v, k->pose, 3 * sizeof(float));
    memcpy(&v[3], &k->t_s, sizeof(float));
    for (int i = 0; i < 4; i++) if (!isfinite(v[i])) return false;
    if (fabsf(v[0]) > 1000.0f || fabsf(v[1]) > 1000.0f || fabsf(v[2]) > 100.0f) return false;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        float m[3];
        memcpy(m, &k->frames[f], sizeof(m));
        for (int i = 0; i < 3; i++) if (!isfinite(m[i]) || fabsf(m[i]) > 100.0f) return false;
    }
    return true;
}

void tm_link_receive(tm_link_t *l, const void *data, size_t len, uint32_t now_ms) {
    tm_link_header_t h;
    if (len < sizeof(h)) { l->stats.rx_bad++; return; }
    memcpy(&h, data, sizeof(h));
    if (h.magic != TM_LINK_MAGIC || h.version != TM_LINK_VERSION || h.group != l->group ||
        h.from >= TM_MAX_DRONES || h.run == 0 ||
        !((h.type == TM_LINK_STATUS && len == sizeof(h)) ||
          (h.type == TM_LINK_KEYFRAME && len == sizeof(tm_link_keyframe_t)))) {
        l->stats.rx_bad++;
        return;
    }
    if (h.from == l->self) { l->stats.slot_conflict++; return; }
    l->stats.rx++;

    tm_link_peer_t *p = &l->peer[h.from];
    if (p->run != h.run) {
        if (p->run != 0) l->stats.peer_restarts++;
        p->run = h.run;
        p->have = 0;
        l->ops.on_reset(l->ops.ctx, h.from);
        l->ack_due = true;
    }
    p->last_heard_ms = now_ms;
    p->its_count = h.count;
    p->has_of_mine = h.ack[l->self].run == l->run ? h.ack[l->self].have : 0;

    if (h.type != TM_LINK_KEYFRAME) return;
    l->ack_due = true;
    uint16_t index;
    memcpy(&index, (const uint8_t *)data + offsetof(tm_link_keyframe_t, index), sizeof(index));
    if (index < p->have) { l->stats.rx_duplicate++; return; }
    if (index > p->have) { l->stats.rx_gap++; return; }
    memcpy(&l->pkt, data, sizeof(l->pkt));
    if (!sane(&l->pkt)) { l->stats.rx_bad++; return; }
    tm_pose_t pose = {l->pkt.pose[0], l->pkt.pose[1], l->pkt.pose[2]};
    l->scan.pose = index;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        l->scan.frames[f].dx = l->pkt.frames[f].dx;
        l->scan.frames[f].dy = l->pkt.frames[f].dy;
        l->scan.frames[f].dyaw = l->pkt.frames[f].dyaw;
        memcpy(l->scan.frames[f].dists, l->pkt.frames[f].dists, sizeof(l->scan.frames[f].dists));
    }
    if (l->ops.on_keyframe(l->ops.ctx, h.from, index, &pose, &l->scan, l->pkt.t_s)) p->have++;
}

/* ---- sending ---------------------------------------------------------------- */

static void fill_header(const tm_link_t *l, tm_link_header_t *h, uint8_t type) {
    memset(h, 0, sizeof(*h));
    h->magic = TM_LINK_MAGIC;
    h->version = TM_LINK_VERSION;
    h->type = type;
    h->group = l->group;
    h->from = l->self;
    h->count = l->count;
    h->run = l->run;
    for (int d = 0; d < TM_MAX_DRONES; d++) {
        h->ack[d].run = l->peer[d].run;
        h->ack[d].have = l->peer[d].have;
    }
}

static bool send_packet(tm_link_t *l, const void *data, size_t len, uint32_t now_ms) {
    if (!l->ops.send(l->ops.ctx, data, len)) {
        l->stats.tx_failed++;
        return false;
    }
    l->stats.tx++;
    l->ack_due = false; /* every packet carries the counts */
    l->last_tx_ms = now_ms;
    return true;
}

static bool send_keyframe(tm_link_t *l, int index, uint32_t now_ms) {
    tm_pose_t pose;
    float t_s;
    if (!l->ops.get_own(l->ops.ctx, index, &pose, &l->scan, &t_s)) return false;
    fill_header(l, &l->pkt.hdr, TM_LINK_KEYFRAME);
    l->pkt.index = (uint16_t)index;
    l->pkt.reserved = 0;
    l->pkt.pose[0] = pose.x;
    l->pkt.pose[1] = pose.y;
    l->pkt.pose[2] = pose.yaw;
    l->pkt.t_s = t_s;
    for (int f = 0; f < SCAN_NUM_FRAMES; f++) {
        l->pkt.frames[f].dx = l->scan.frames[f].dx;
        l->pkt.frames[f].dy = l->scan.frames[f].dy;
        l->pkt.frames[f].dyaw = l->scan.frames[f].dyaw;
        memcpy(l->pkt.frames[f].dists, l->scan.frames[f].dists, sizeof(l->pkt.frames[f].dists));
    }
    return send_packet(l, &l->pkt, sizeof(l->pkt), now_ms);
}

void tm_link_tick(tm_link_t *l, uint32_t now_ms) {
    /* New keyframes, once each */
    while (l->sent < l->count) {
        if (!send_keyframe(l, l->sent, now_ms)) return;
        l->sent++;
        l->last_resend_ms = now_ms; /* give the teammates time to confirm it */
    }
    /* Repeats, from the first one a live teammate is missing */
    if (now_ms - l->last_resend_ms >= TM_LINK_RESEND_MS) {
        int from = l->sent;
        for (int d = 0; d < TM_MAX_DRONES; d++) {
            if (tm_link_peer_alive(l, (uint8_t)d, now_ms) && l->peer[d].has_of_mine < from)
                from = l->peer[d].has_of_mine;
        }
        for (int i = 0; i < TM_LINK_RESEND_BURST && from + i < l->sent; i++) {
            if (!send_keyframe(l, from + i, now_ms)) break;
            l->stats.resent++;
            l->last_resend_ms = now_ms;
        }
    }
    if (l->ack_due || now_ms - l->last_tx_ms >= TM_LINK_HEARTBEAT_MS) {
        tm_link_header_t h;
        fill_header(l, &h, TM_LINK_STATUS);
        send_packet(l, &h, sizeof(h), now_ms);
    }
}
