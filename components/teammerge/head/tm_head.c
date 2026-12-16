/* See tm_head.h. */
#include "tm_head.h"

#include <math.h>
#include <string.h>

#define DEG (180.0f / 3.14159265358979f)

/* head_logic's "armed" only means "running" here */
static void start_over(tm_head_t *h, const tm_head_input_t *in) {
    hl_init(&h->hl);
    hl_attitude(&h->hl, in->att_ms, in->yawspeed, in->heading, true);
    h->state = TM_HEAD_WAIT;
    h->low = false;
}

void tm_head_init(tm_head_t *h) {
    memset(h, 0, sizeof(*h));
    hl_init(&h->hl);
    h->state = TM_HEAD_WAIT;
}

void tm_head_update(tm_head_t *h, double t_s, const tm_head_input_t *in) {
    if (in->att_ms == 0) return; /* nothing from PX4 yet */
    h->px4_heading = in->heading;
    /* Unsigned: a PX4 restart (time going back) also counts as a long gap */
    const uint32_t dt = in->att_ms - h->att_ms;
    const bool turning = fmaxf(fabsf(in->yawspeed), fabsf(h->yawspeed)) * DEG > TM_HEAD_GAP_DPS;
    const bool gap = dt > TM_HEAD_MAX_GAP_MS || (dt > HL_MAX_ATT_GAP_MS && turning);
    if (!h->started || gap || in->armed != h->armed) {
        start_over(h, in);
        h->started = true;
    } else if (in->att_ms != h->att_ms) {
        hl_attitude(&h->hl, in->att_ms, in->yawspeed, in->heading, true);
    }
    h->att_ms = in->att_ms;
    h->yawspeed = in->yawspeed;
    h->armed = in->armed;

    if (h->state == TM_HEAD_WAIT || h->state == TM_HEAD_REFS) {
        const bool still = in->fresh && in->height_m >= TM_HEAD_LIFT_M && in->speed_mps < TM_HEAD_STILL_MPS &&
                           fabsf(in->yawspeed) * DEG < TM_HEAD_STILL_DPS;
        if (!still) {
            if (h->state == TM_HEAD_REFS) start_over(h, in);
        } else if (h->state == TM_HEAD_WAIT) {
            h->state = TM_HEAD_REFS;
            h->still_since = t_s;
            hl_mission(&h->hl, t_s, HL_PHASE_DWELL, 0, in->heading);
        } else if (t_s - h->still_since >= TM_HEAD_REFS_S) {
            hl_mission(&h->hl, t_s, HL_PHASE_LEG, 1, in->heading);
            if (h->hl.wh.nref > 0) h->state = TM_HEAD_ON;
            else start_over(h, in); /* no straight wall in view: try again */
        }
        return;
    }
    h->low = !in->fresh || in->height_m < (h->low ? TM_HEAD_LIFT_M : TM_HEAD_LOW_M);
}

bool tm_head_frame(tm_head_t *h, double t_s, const int16_t dist_mm[64], const uint8_t status[64],
                   float sensor_yaw_deg) {
    if (h->state == TM_HEAD_WAIT || h->state == TM_HEAD_CONFLICT || h->low) return false;
    return hl_frame(&h->hl, t_s, dist_mm, status, sensor_yaw_deg);
}

bool tm_head_yaw(tm_head_t *h, double t_s, float *yaw_rad) {
    if (h->state < TM_HEAD_ON || h->state == TM_HEAD_CONFLICT) return false;
    h->state = h->low ? TM_HEAD_LOW : TM_HEAD_NO_WALL;
    if (h->low || !hl_yaw(&h->hl, t_s, yaw_rad)) return false;
    if (fabsf(remainderf(*yaw_rad - h->px4_heading, 2.0f * 3.14159265358979f)) * DEG > TM_HEAD_CONFLICT_DEG) {
        h->state = TM_HEAD_CONFLICT;
        return false;
    }
    h->state = TM_HEAD_ON;
    return true;
}
