#include "flow_odom.h"

#include <math.h>
#include <string.h>

void flow_odom_init(flow_odom_t *f) { memset(f, 0, sizeof *f); }

void flow_odom_yaw_rate(flow_odom_t *f, float yawspeed, uint32_t time_boot_ms) {
    if (f->have_yaw) {
        float dt = (float)(time_boot_ms - f->last_yaw_ms) * 1e-3f;
        if (dt > 0.0f && dt <= 0.5f && isfinite(yawspeed)) f->pose.yaw = loc_wrap(f->pose.yaw + yawspeed * dt);
    }
    f->last_yaw_ms = time_boot_ms;
    f->have_yaw = true;
}

bool flow_odom_flow(flow_odom_t *f, uint32_t integration_us, float ix, float iy, float ixgyro, float iygyro,
                    float distance_m, uint8_t quality) {
    if (integration_us == 0 || integration_us > FLOW_ODOM_MAX_DT_US || quality == 0 ||
        !isfinite(ix) || !isfinite(iy) || !isfinite(ixgyro) || !isfinite(iygyro) || !isfinite(distance_m)) {
        f->dropped++;
        return false;
    }
    float dt = (float)integration_us * 1e-6f;
    if (distance_m < 0.0f) { f->dropped++; return false; }   /* PX4: distance unknown */
    if (distance_m < FLOW_ODOM_MIN_DIST_M) {   /* on the ground (or no range): no motion */
        f->samples++;
        return true;
    }
    if (distance_m > FLOW_ODOM_MAX_DIST_M) { f->dropped++; return false; }
    float rx = (ix - ixgyro) / dt, ry = (iy - iygyro) / dt;
    if (fabsf(rx) > FLOW_ODOM_MAX_RATE || fabsf(ry) > FLOW_ODOM_MAX_RATE) { f->dropped++; return false; }
    float vx = ry * distance_m, vy = -rx * distance_m;          /* body forward, right */
    float c = cosf(f->pose.yaw), s = sinf(f->pose.yaw);
    float dn = (c * vx - s * vy) * dt, de = (s * vx + c * vy) * dt;
    f->pose.x += dn;
    f->pose.y += de;
    f->path_m += hypotf(dn, de);
    f->samples++;
    return true;
}
