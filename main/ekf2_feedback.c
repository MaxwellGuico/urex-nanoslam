#include "ekf2_feedback.h"

#include <math.h>

bool ekf2_fb_correction(float map_x, float map_y, float px4_x, float px4_y,
                        float base_x, float base_y, float min_m, float max_m,
                        float *dx, float *dy)
{
    float cx = map_x + base_x - px4_x;
    float cy = map_y + base_y - px4_y;
    float size = hypotf(cx, cy);
    if (!isfinite(size) || size < min_m || size <= 0.0f) return false;
    if (max_m > 0.0f && size > max_m) {
        cx *= max_m / size;
        cy *= max_m / size;
    }
    *dx = cx;
    *dy = cy;
    return true;
}

bool ekf2_fb_step_matches(float rx, float ry, float dx, float dy)
{
    float size = hypotf(dx, dy);
    if (!(size > 0.0f) || !isfinite(rx) || !isfinite(ry)) return false;
    float tol = fmaxf(0.02f, 0.35f * size);
    return hypotf(rx - dx, ry - dy) <= tol;
}

void ekf2_fb_measurement(float px4_x, float px4_y, float vx, float vy, float age_s,
                         float remaining_x, float remaining_y, float *mx, float *my)
{
    if (!(age_s > 0.0f)) age_s = 0.0f;
    if (age_s > 0.1f) age_s = 0.1f;
    *mx = px4_x + vx * age_s + remaining_x;
    *my = px4_y + vy * age_s + remaining_y;
}
