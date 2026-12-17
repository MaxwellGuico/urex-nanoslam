#include "px4_params.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *const NAMES[PX4P_COUNT] = {"EKF2_EV_CTRL", "EKF2_EVA_NOISE", "SENS_FLOW_SCALE"};

const char *px4_param_name(int index)
{
    return index >= 0 && index < PX4P_COUNT ? NAMES[index] : "?";
}

int px4_params_update(px4_params_t *p, const char id[16], float raw, uint8_t type, uint32_t now_ms)
{
    char name[17];
    memcpy(name, id, 16);
    name[16] = '\0';
    for (int i = 0; i < PX4P_COUNT; ++i) {
        if (strcmp(name, NAMES[i]) != 0) continue;
        float value = raw;
        if (type == 6) {            /* MAV_PARAM_TYPE_INT32: PX4 sends the int's bytes */
            int32_t v;
            memcpy(&v, &raw, sizeof v);
            value = (float)v;
        }
        p->value[i] = value;
        p->rx_ms[i] = now_ms;
        p->have[i] = true;
        return i;
    }
    return -1;
}

bool px4_params_fresh_since(const px4_params_t *p, uint32_t since_ms)
{
    for (int i = 0; i < PX4P_COUNT; ++i)
        if (!p->have[i] || (int32_t)(p->rx_ms[i] - since_ms) < 0) return false;
    return true;
}

int px4_params_check(const px4_params_t *p, px4_params_expect_t want, char *why, size_t n)
{
    if (n) why[0] = '\0';
    for (int i = 0; i < PX4P_COUNT; ++i) {
        if (!p->have[i]) {
            snprintf(why, n, "%s not received from PX4", NAMES[i]);
            return 1;
        }
    }
    if ((int)lroundf(p->value[PX4P_EV_CTRL]) != want.ev_ctrl) {
        snprintf(why, n, "EKF2_EV_CTRL is %d, expected %d", (int)lroundf(p->value[PX4P_EV_CTRL]), want.ev_ctrl);
        return 1;
    }
    if (isfinite(want.eva_noise) && fabsf(p->value[PX4P_EVA_NOISE] - want.eva_noise) > PX4P_FLOAT_TOL) {
        snprintf(why, n, "EKF2_EVA_NOISE is %.3f rad, expected %.3f rad",
                 (double)p->value[PX4P_EVA_NOISE], (double)want.eva_noise);
        return 1;
    }
    if (isfinite(want.flow_scale) && fabsf(p->value[PX4P_FLOW_SCALE] - want.flow_scale) > PX4P_FLOAT_TOL) {
        snprintf(why, n, "SENS_FLOW_SCALE is %.3f, expected %.3f",
                 (double)p->value[PX4P_FLOW_SCALE], (double)want.flow_scale);
        return 1;
    }
    return 0;
}
