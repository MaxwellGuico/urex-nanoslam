#include "experiment_plan.h"
#include <math.h>
static unsigned s_laps = EXPERIMENT_SQUARE_LAPS;
void experiment_set_square_laps(unsigned laps)
{
    s_laps = (laps == 0) ? EXPERIMENT_SQUARE_LAPS
           : (laps > EXPERIMENT_SQUARE_LAPS_MAX ? EXPERIMENT_SQUARE_LAPS_MAX : laps);
}
unsigned experiment_square_laps(void) { return s_laps; }
experiment_xy_t experiment_corner(unsigned corner, float length, float width)
{
    switch(corner) {
    case 1: return (experiment_xy_t){length,0};
    case 2: return (experiment_xy_t){length,width};
    case 3: return (experiment_xy_t){0,width};
    default: return (experiment_xy_t){0,0};
    }
}
unsigned experiment_waypoint_count(uint8_t mode)
{
    switch (mode) {
    case 2: return 5;   /* home, 3 corners, home */
    case 3: return 6;   /* home, 4 corners, home */
    case 4: return 2 + 4 * s_laps;   /* home, 4 corners x laps, home */
    case 5: return 1 + 4 * s_laps;   /* home, then per lap 3 corners and home */
    case 6: return 2;   /* home, target (land there) */
    default: return 1;  /* takeoff-land: home only */
    }
}
experiment_xy_t experiment_waypoint(uint8_t mode, unsigned index, float length, float width)
{
    if (mode == 3) {
        const float half = 0.5f * width;
        switch (index) {
        case 1: return (experiment_xy_t){0, -half};       /* SW */
        case 2: return (experiment_xy_t){length, -half};  /* NW */
        case 3: return (experiment_xy_t){length, half};   /* NE */
        case 4: return (experiment_xy_t){0, half};        /* SE */
        default: return (experiment_xy_t){0, 0};          /* takeoff */
        }
    }
    if (mode == 2) return experiment_corner(index, length, width);
    if (mode == 6) return index == 1 ? (experiment_xy_t){length, width} : (experiment_xy_t){0, 0};
    if (mode == 4) {   /* mode 3's square, flown s_laps times */
        if (index == 0 || index > 4u * s_laps) return (experiment_xy_t){0, 0};
        return experiment_waypoint(3, 1 + (index - 1) % 4, length, width);
    }
    if (mode == 5) {   /* takeoff at the back-left corner: forward, right, back, home */
        if (index == 0 || index > 4u * s_laps) return (experiment_xy_t){0, 0};
        unsigned c = (index - 1) % 4;
        return c < 3 ? experiment_corner(c + 1, length, width) : (experiment_xy_t){0, 0};
    }
    return (experiment_xy_t){0, 0};
}
experiment_xy_t experiment_rotate(experiment_xy_t body, float heading)
{
    const float c=cosf(heading), s=sinf(heading);
    return (experiment_xy_t){body.x*c-body.y*s, body.x*s+body.y*c};
}
bool experiment_leg_yaw(uint8_t mode, unsigned index, float length, float width, float *yaw)
{
    if (index == 0) return false;
    experiment_xy_t a=experiment_waypoint(mode,index-1,length,width);
    experiment_xy_t b=experiment_waypoint(mode,index,length,width);
    float dx=b.x-a.x, dy=b.y-a.y;
    if (hypotf(dx,dy) < 1e-3f) return false;
    *yaw=atan2f(dy,dx);
    return true;
}
bool experiment_settled(float distance, float speed, float tolerance)
{ return distance <= tolerance && speed <= 0.08f; }
experiment_xy_t experiment_step(experiment_xy_t current, experiment_xy_t goal,
                                float speed, float dt)
{
    float dx=goal.x-current.x, dy=goal.y-current.y, distance=hypotf(dx,dy);
    float step=fmaxf(0,speed*dt);
    if (distance<=step || distance<1e-6f) return goal;
    return (experiment_xy_t){current.x+dx*step/distance,current.y+dy*step/distance};
}
