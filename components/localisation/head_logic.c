#include "head_logic.h"

#include <math.h>
#include <string.h>

#define HL_PI 3.14159265358979

static void reset(head_logic_t *h) {
    wh_cfg_t c = wh_default_cfg();
    wh_init(&h->wh, &c);
    h->stage = HL_IDLE;
    h->psi_deg = 0.0;
    h->seed_t0 = 0.0;
    h->bench = false;
}

void hl_init(head_logic_t *h) {
    memset(h, 0, sizeof *h);
    reset(h);
}

void hl_attitude(head_logic_t *h, uint32_t att_boot_ms, float yawspeed_rad_s, float ekf_heading_rad, bool armed) {
    if (armed && !h->armed) {                 /* new flight: nothing from the last one */
        reset(h);
        h->stage = HL_ARMED;
        h->psi_deg = ekf_heading_rad * 180.0 / HL_PI;
        h->att_ms = att_boot_ms;
    } else if (!armed && !h->bench) {
        h->stage = HL_IDLE;
    } else {
        uint32_t dt_ms = att_boot_ms - h->att_ms;
        if (dt_ms > 0 && dt_ms <= HL_MAX_ATT_GAP_MS) h->psi_deg += (double)yawspeed_rad_s * dt_ms * 1e-3 * 180.0 / HL_PI;
        if (dt_ms > 0) h->att_ms = att_boot_ms;
    }
    h->yawspeed = yawspeed_rad_s;
    h->armed = armed;
}

void hl_mission(head_logic_t *h, double t_s, uint8_t phase, uint8_t corner, float ekf_heading_rad) {
    if (h->bench) return;
    bool first_hover = phase == HL_PHASE_DWELL && corner == 0;
    if (h->stage == HL_RUN && phase != HL_PHASE_DWELL && phase != HL_PHASE_LEG) {
        h->stage = HL_DONE;      /* landing etc.: as the validated replay, which ends at LAND */
        return;
    }
    if (h->stage == HL_ARMED && first_hover) {
        h->stage = HL_SEED;
        h->seed_t0 = t_s;
        h->psi_deg = ekf_heading_rad * 180.0 / HL_PI;   /* nothing sent yet: EKF2 heading = gyro */
    } else if (h->stage == HL_SEED && !first_hover) {
        wh_seed_finish(&h->wh);
        wh_advance(&h->wh, t_s);
        h->stage = HL_RUN;
    }
}

void hl_bench(head_logic_t *h, double t_s, float ekf_heading_rad) {
    if (h->armed) return;
    if (!h->bench && h->stage == HL_IDLE) {
        reset(h);
        h->bench = true;
        h->stage = HL_SEED;
        h->seed_t0 = t_s;
        h->psi_deg = ekf_heading_rad * 180.0 / HL_PI;
    } else if (h->bench && h->stage == HL_SEED && t_s >= h->seed_t0 + HL_BENCH_SEED_S) {
        wh_seed_finish(&h->wh);
        wh_advance(&h->wh, t_s);
        h->stage = HL_RUN;
    }
}

bool hl_frame(head_logic_t *h, double t_s, const int16_t dist_mm[64], const uint8_t status[64],
              float sensor_yaw_deg) {
    if (h->stage != HL_SEED && h->stage != HL_RUN) return false;
    if (fabs(h->yawspeed) * 180.0 / HL_PI > HL_MAX_FRAME_YAW_RATE_DPS) return false;
    wh_segment_t s;
    if (!wh_segment(dist_mm, status, sensor_yaw_deg, &s)) return false;
    float dir = (float)fmod(s.dir_deg + h->psi_deg, 360.0);
    if (h->stage == HL_SEED) {
        if (t_s >= h->seed_t0 + HL_SEED_DELAY_S) wh_seed_add(&h->wh, dir);
    } else {
        wh_observe(&h->wh, t_s, dir, NULL);
    }
    return true;
}

bool hl_yaw(const head_logic_t *h, double t_s, float *yaw_rad) {
    if (h->stage != HL_RUN || !wh_should_send(&h->wh, t_s)) return false;
    double y = (h->psi_deg + h->wh.corr_deg) * HL_PI / 180.0;
    y = fmod(y + HL_PI, 2.0 * HL_PI);
    if (y < 0) y += 2.0 * HL_PI;
    *yaw_rad = (float)(y - HL_PI);
    return true;
}
