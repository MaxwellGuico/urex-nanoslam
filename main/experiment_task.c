#include "experiment_task.h"
#include "experiment_plan.h"
#include "loc_task.h"
#include "mavlink_task.h"
#include "tof_task.h"
#include "wifi_task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include <math.h>
#include <string.h>
static QueueHandle_t s_requests;
static SemaphoreHandle_t s_mutex;
static experiment_status_t s_status;
static bool s_controls;
static const char *TAG="experiment";
#define HOME_SHIFT_WINDOW_MS 1000
/* Climb rate of the takeoff setpoint. 0.2 m/s kept Drone 8 below 10 cm (ground
 * effect) for ~2 s, where it slid ~20 cm before the position controller caught
 * up (mcl runs 5-6, 2026-12-08). A direct climb clears ground effect quickly. */
#define EXPERIMENT_TAKEOFF_CLIMB_M_S 0.5f
/* Touchdown motor cut (CONFIG_EXPERIMENT_TOUCHDOWN_DISARM) */
#define TOUCHDOWN_HEIGHT_M     0.03f
#define TOUCHDOWN_VZ_M_S       0.05f
#define TOUCHDOWN_HOLD_MS      300
#define TOUCHDOWN_MIN_LAND_MS  1500
#define TOUCHDOWN_RESEND_MS    500
/* Yaw to travel (CONFIG_EXPERIMENT_YAW_TO_TRAVEL, Kconfig help). Off: yaw stays
 * at the takeoff heading, as before. */
#ifndef CONFIG_EXPERIMENT_YAW_TO_TRAVEL
#define CONFIG_EXPERIMENT_YAW_TO_TRAVEL 0
#endif
#ifndef CONFIG_EXPERIMENT_YAW_RATE_DPS
#define CONFIG_EXPERIMENT_YAW_RATE_DPS 30
#endif
#define DEG2RAD           0.017453292f
#define YAW_ALIGNED_RAD   (2.0f*DEG2RAD)    /* heading within this of the leg: go */
#define YAW_STILL_RAD_S   (3.0f*DEG2RAD)    /* and yaw rate below this */
/* Move yaw (rad) toward target by at most step, the short way round. */
static float yaw_ramp(float yaw, float target, float step)
{
    float e=remainderf(target-yaw,2.0f*3.14159265f);
    return fabsf(e)<=step ? target : yaw+copysignf(step,e);
}
/* Yaw setpoint: rel (rad, clockwise from the takeoff nose) on top of home's heading. */
static float yaw_sp(float heading, float rel) { return remainderf(heading+rel,2.0f*3.14159265f); }
/* Setpoint has reached target and the aircraft is facing it, not turning. */
static bool facing(drone_state_t d, float heading, float rel, float target)
{
    return fabsf(remainderf(rel-target,2.0f*3.14159265f))<1e-4f &&
           fabsf(remainderf(d.heading-(heading+target),2.0f*3.14159265f))<YAW_ALIGNED_RAD &&
           fabsf(d.yawspeed)<YAW_STILL_RAD_S;
}
static void phase(uint8_t value, uint8_t corner)
{
    xSemaphoreTake(s_mutex,portMAX_DELAY);
    s_status.phase=value; s_status.corner=corner; s_status.settled_ms=0;
    xSemaphoreGive(s_mutex);
    ESP_LOGI(TAG,"mission=%lu phase=%u corner=%u",(unsigned long)s_status.id,value,corner);
}
void experiment_init(void)
{
    s_mutex=xSemaphoreCreateMutex();
    s_requests=xQueueCreate(1,sizeof(experiment_request_t));
    configASSERT(s_mutex && s_requests);
}
static void set_settled_ms(uint32_t ms)
{
    xSemaphoreTake(s_mutex,portMAX_DELAY); s_status.settled_ms=ms; xSemaphoreGive(s_mutex);
}
static void controls(bool enabled)
{
    xSemaphoreTake(s_mutex,portMAX_DELAY); s_controls=enabled; xSemaphoreGive(s_mutex);
}
bool experiment_controls_enabled(void)
{
    xSemaphoreTake(s_mutex,portMAX_DELAY); bool out=s_controls; xSemaphoreGive(s_mutex); return out;
}
experiment_status_t experiment_status(void)
{
    xSemaphoreTake(s_mutex,portMAX_DELAY); experiment_status_t out=s_status; xSemaphoreGive(s_mutex); return out;
}
bool experiment_submit(const experiment_request_t *r)
{
#if CONFIG_EXPERIMENT_MISSION_ENABLED && !CONFIG_BENCH_MODE
    const bool go_to = r->mode==EXPERIMENT_GOTO_MODE;
    if (!r->id || (r->mode<1 || r->mode>6) ||
        !isfinite(r->width)|| !isfinite(r->length)|| !isfinite(r->altitude)|| !isfinite(r->speed)||
        (go_to ? (fabsf(r->width)>10 || fabsf(r->length)>10 || hypotf(r->width,r->length)<0.2f)
               : (r->width<0.2f || r->width>10 || r->length<0.2f || r->length>10)) ||
        r->altitude<0.3f || r->altitude>2 || r->speed<0.05f || r->speed>0.5f ||
        r->laps>EXPERIMENT_SQUARE_LAPS_MAX) return false;
    experiment_status_t status=experiment_status();
    if (r->id==status.id) return true; // UDP retries cannot restart the same mission.
    if (experiment_controls_enabled() || mavlink_get_state().armed) return false;
    return xQueueSend(s_requests,r,0)==pdTRUE;
#else
    (void)r; return false;
#endif
}
/* t was stamped within limit_ms of now. Other tasks stamp messages with their
 * own clock reads, so t can be a little newer than now: a signed difference
 * counts that as fresh (unsigned now-t wrapped to ~49 days and landed the
 * drone mid-leg on 2026-11-13). */
static bool recent(uint32_t now, uint32_t t, uint32_t limit_ms)
{
    return t != 0 && (int32_t)(now - t) < (int32_t)limit_ms;
}
static const char *health_fault(drone_state_t d, uint32_t now)
{
    if (!(isfinite(d.x) && isfinite(d.y) && isfinite(d.z) && isfinite(d.heading) &&
          isfinite(d.vx) && isfinite(d.vy) && isfinite(d.vz))) return "non-finite PX4 state";
    if (!recent(now, d.last_pos_ms, 250)) return "PX4 position stale";
    if (!recent(now, d.last_att_ms, 250)) return "PX4 attitude stale";
    if (!recent(now, d.last_hb_ms, 1500)) return "PX4 heartbeat lost";
    if (!mavlink_clock_status().locked) return "clock sync lost";
#if !CONFIG_EXPERIMENT_WITHOUT_TOF
    if (!tof_all_sensors_fresh(TOF_NAV_MAX_FRAME_AGE_MS)) return "ToF sensor stale";
#endif
    return NULL;
}
static bool healthy(drone_state_t d, uint32_t now) { return health_fault(d, now) == NULL; }
/* Re-read the PX4 parameters the test needs and compare (px4_params.h).
 * Values from before the request do not count: QGC may have changed them. */
static bool params_ok(const experiment_request_t *r)
{
    if (!r->check_params) return true;
    uint32_t asked=(uint32_t)(esp_timer_get_time()/1000), waited=0;
    mavlink_request_px4_params();
    px4_params_t p=mavlink_get_px4_params();
    while (!px4_params_fresh_since(&p,asked) && waited<EXPERIMENT_PARAM_WAIT_MS) {
        vTaskDelay(pdMS_TO_TICKS(100)); waited+=100;
        if (waited%500==0) mavlink_request_px4_params();
        p=mavlink_get_px4_params();
    }
    if (!px4_params_fresh_since(&p,asked)) {
        ESP_LOGE(TAG,"Mission refused: PX4 did not answer the parameter re-read within %d ms",
                 EXPERIMENT_PARAM_WAIT_MS);
        return false;
    }
    char why[96];
    if (px4_params_check(&p,r->expect,why,sizeof why)) {
        ESP_LOGE(TAG,"Mission refused, PX4 parameters wrong for this test: %s",why);
        return false;
    }
    ESP_LOGI(TAG,"PX4 parameters as expected: EKF2_EV_CTRL %d, EKF2_EVA_NOISE %.3f, SENS_FLOW_SCALE %.3f",
             (int)p.value[PX4P_EV_CTRL],(double)p.value[PX4P_EVA_NOISE],(double)p.value[PX4P_FLOW_SCALE]);
    return true;
}
void experiment_task(void *arg)
{
    (void)arg;
    for (;;) {
        experiment_request_t request;
        xQueueReceive(s_requests,&request,portMAX_DELAY);
        xSemaphoreTake(s_mutex,portMAX_DELAY); s_status.id=request.id; xSemaphoreGive(s_mutex);
        experiment_set_square_laps(request.laps);
        if (EXPERIMENT_IS_LAPS(request.mode))
            ESP_LOGI(TAG,"square laps: %u x (%.1f m x %.1f m)",experiment_square_laps(),
                     (double)request.length,(double)request.width);
        /* Not the previous mission's terminal phase while the parameters are
         * re-read: the laptop would take it as this mission's outcome. */
        phase(EXP_IDLE,0);
        if (!params_ok(&request)) { phase(EXP_REJECTED,0); continue; }
        drone_state_t home=mavlink_get_state();
        /* EV on: EKF2 jumps into the map frame when the ESP's first vision pose
         * arrives (position, and heading with EKF2_EV_CTRL yaw). Shift home by
         * that first estimator reset (position and heading resets within
         * HOME_SHIFT_WINDOW_MS of each other) so the frame switch moves the
         * frame, not the drone. Later resets are corrections (EV resuming after
         * a gap): the drone must follow them, so home is frozen after the
         * window. Shifting by every reset moved the landing target 26 cm in mcl
         * run 3 (2026-12-08). */
        const drone_state_t home0=home;
        uint32_t first_shift_ms=0;
        /* Once EKF2 is in the map frame (EV fused), lay the mission out from the
         * start box's map pose instead: EKF2's heading at takeoff is not the
         * room's, and missing EKF2's heading reset rotated the 3 x 5 m loop 4 deg
         * (front-left corner 47 cm toward the wall, mcl run 5 15:28). */
        bool map_home=false;
        uint32_t now=(uint32_t)(esp_timer_get_time()/1000);
        if (home.armed || !healthy(home,now)) { phase(EXP_REJECTED,0); continue; }
        wifi_clear_land_request(); wifi_clear_start_request();
        mavlink_set_hold(); controls(true);
        uint8_t stage=EXP_PRESTREAM, corner=0;
        uint32_t began=now, last_action=0, settled=0, last_tick=now;
        float target_z=home.z-request.altitude;
        float command_z=home.z;
        experiment_xy_t command={0,0};
        /* Yaw setpoint relative to home.heading, so estimator resets that move
         * home turn it too. Stays 0 unless CONFIG_EXPERIMENT_YAW_TO_TRAVEL. */
        float yaw_rel=0;
        bool turned=false;   /* EXP_LEG: facing the leg, may move */
        bool aborted=false, was_armed=false, land_engaged=false;
        uint32_t touchdown_since=0, touchdown_sent=0;
        phase(stage,corner);
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(20));
            now=(uint32_t)(esp_timer_get_time()/1000);
            float dt=fminf((now-last_tick)/1000.f,0.1f); last_tick=now;
            drone_state_t d=mavlink_get_state();
            float mx,my,myaw;
            if (!map_home && stage!=EXP_LAND && loc_map_frame_start(&mx,&my,&myaw)) {
                map_home=true;
                if (myaw<0.0f) myaw+=2.0f*3.14159265f;
                ESP_LOGW(TAG,"EKF2 in the map frame: mission laid out from the start box, moved N%+.2f E%+.2f m, "
                         "heading %+.1f deg",(double)(mx-home.x),(double)(my-home.y),
                         (double)(remainderf(myaw-home.heading,2.0f*3.14159265f)*57.2958f));
                home.x=mx; home.y=my; home.heading=myaw;
            }
            if (!map_home) {
                float nx=home0.x+(d.slam_off_x-home0.slam_off_x), ny=home0.y+(d.slam_off_y-home0.slam_off_y);
                float dh=d.heading_off-home0.heading_off, nh=fmodf(home0.heading+dh+4.0f*3.14159265f,2.0f*3.14159265f);
                bool changed=fabsf(nx-home.x)>1e-4f || fabsf(ny-home.y)>1e-4f || fabsf(nh-home.heading)>1e-4f;
                if (changed && (!first_shift_ms || now-first_shift_ms<=HOME_SHIFT_WINDOW_MS)) {
                    if (!first_shift_ms) first_shift_ms=now;
                    home.x=nx; home.y=ny; home.heading=nh;
                    ESP_LOGW(TAG,"estimator reset (frame switch): home now N%+.2f E%+.2f m, heading %+.1f deg from mission start",
                             (double)(nx-home0.x),(double)(ny-home0.y),(double)(dh*57.2958f));
                } else if (changed) {
                    static uint32_t last_note;
                    if (now-last_note>2000) {
                        ESP_LOGI(TAG,"estimator reset after the frame switch: a correction, home kept");
                        last_note=now;
                    }
                }
            }
            if (!was_armed && d.armed && (stage==EXP_PRESTREAM || stage==EXP_OFFBOARD)) {
                controls(false); phase(EXP_PILOT_TAKEOVER,corner); break;
            }
            if (stage==EXP_ARM && d.custom_main_mode!=PX4_MAIN_MODE_OFFBOARD) {
                controls(false); phase(EXP_PILOT_TAKEOVER,corner); break;
            }
            // An explicit pilot mode change ends ownership; never switch back to offboard.
            if (was_armed && recent(now, d.last_hb_ms, 1500) &&
                d.armed && d.custom_main_mode!=PX4_MAIN_MODE_OFFBOARD && stage!=EXP_LAND) {
                controls(false); phase(EXP_PILOT_TAKEOVER,corner); break;
            }
            if (was_armed && !d.armed && stage!=EXP_LAND) {
                controls(false); phase(EXP_ABORT,corner); break;
            }
            const char *fault = stage!=EXP_LAND ? health_fault(d,now) : NULL;
            if (stage!=EXP_LAND && (wifi_land_requested() || fault)) {
                ESP_LOGW("experiment", "Landing: %s", fault ? fault : "land requested over Wi-Fi");
                aborted=true;
                if (!d.armed) { controls(false); phase(EXP_ABORT,corner); break; }
                stage=EXP_LAND; began=now; last_action=0; phase(stage,corner);
            }
            // Optional: a rectangle aborts on an obstacle, rather than silently
            // distorting the path. Off by default (CONFIG_EXPERIMENT_OBSTACLE_ABORT).
#if !CONFIG_EXPERIMENT_WITHOUT_TOF && CONFIG_EXPERIMENT_OBSTACLE_ABORT
            if ((stage==EXP_LEG || stage==EXP_DWELL) &&
                tof_get_min_range_in_sector(0,359.9f)<0.4f) {
                aborted=true; stage=EXP_LAND; began=now; last_action=0; phase(stage,corner);
            }
#endif
            if (stage==EXP_PRESTREAM && now-began>=2000) {
                stage=EXP_OFFBOARD; began=now; last_action=0; phase(stage,corner);
            }
            if (stage==EXP_OFFBOARD) {
                if (d.custom_main_mode==PX4_MAIN_MODE_OFFBOARD) {
                    stage=EXP_ARM; began=now; last_action=0; phase(stage,corner);
                } else if (now-began>8000) { controls(false); phase(EXP_ABORT,corner); break; }
                else if (!last_action || now-last_action>=500) { mavlink_set_offboard_mode(); last_action=now; }
            }
            if (stage==EXP_ARM) {
                if (d.armed) { was_armed=true; stage=EXP_TAKEOFF; began=now; phase(stage,corner); }
                else if (now-began>8000) { controls(false); phase(EXP_ABORT,corner); break; }
                else if (!last_action || now-last_action>=500) { mavlink_arm(true); last_action=now; }
            }
            if (stage==EXP_TAKEOFF) {
                command_z=fmaxf(target_z,command_z-EXPERIMENT_TAKEOFF_CLIMB_M_S*dt);
                mavlink_set_position_ned(home.x,home.y,command_z,yaw_sp(home.heading,yaw_rel));
                if (fabsf(d.z-target_z)<0.1f && fabsf(d.vz)<0.08f) {
                    if (!settled) settled=now;
                    if (now-settled>=1000) { stage=EXP_DWELL; began=now; settled=0; phase(stage,corner); }
                } else settled=0;
                if (now-began>20000) { aborted=true; stage=EXP_LAND; began=now; last_action=0; phase(stage,corner); }
            }
            if (stage==EXP_DWELL) {
                experiment_xy_t goal=experiment_rotate(
                    experiment_waypoint(request.mode,corner,request.length,request.width),home.heading);
                /* Yaw to travel: keep facing the leg just flown; at the last
                 * waypoint turn back to the takeoff heading before landing. */
                bool last=corner+1u>=experiment_waypoint_count(request.mode);
                float want=(CONFIG_EXPERIMENT_YAW_TO_TRAVEL && !last) ? yaw_rel : 0.0f;
                yaw_rel=yaw_ramp(yaw_rel,want,CONFIG_EXPERIMENT_YAW_RATE_DPS*DEG2RAD*dt);
                mavlink_set_position_ned(home.x+goal.x,home.y+goal.y,target_z,yaw_sp(home.heading,yaw_rel));
                float error=hypotf(d.x-home.x-goal.x,d.y-home.y-goal.y);
                bool stable=experiment_settled(error,hypotf(d.vx,d.vy),0.1f) &&
                            fabsf(d.z-target_z)<=0.1f && fabsf(d.vz)<=0.08f &&
                            (!CONFIG_EXPERIMENT_YAW_TO_TRAVEL || facing(d,home.heading,yaw_rel,want));
                if (!stable) settled=0;
                else if (!settled) settled=now;
                set_settled_ms(settled ? now-settled : 0);
                uint32_t hold=(EXPERIMENT_LONG_FIRST_HOVER(request.mode) && corner==0)
                              ? EXPERIMENT_LOC_FIRST_HOVER_MS
                              : (request.mode==EXPERIMENT_GOTO_MODE ? EXPERIMENT_GOTO_TARGET_HOVER_MS : 3000);
                if (settled && now-settled>=hold) {
                    settled=0;
                    if (corner+1u>=experiment_waypoint_count(request.mode)) {
                        stage=EXP_LAND; last_action=0;
                    } else { ++corner; stage=EXP_LEG; turned=false; }
                    began=now; phase(stage,corner);
                } else if (now-began>30000) { aborted=true; stage=EXP_LAND; began=now; last_action=0; phase(stage,corner); }
            }
            if (stage==EXP_LEG) {
                experiment_xy_t goal=experiment_rotate(
                    experiment_waypoint(request.mode,corner,request.length,request.width),home.heading);
                /* Yaw to travel: turn on the spot to face this leg first; move only
                 * once facing it (the check is not repeated mid-leg). */
                if (!CONFIG_EXPERIMENT_YAW_TO_TRAVEL) turned=true;
                else if (!turned) {
                    float want;
                    if (!experiment_leg_yaw(request.mode,corner,request.length,request.width,&want)) want=yaw_rel;
                    if (facing(d,home.heading,yaw_rel,want)) {
                        turned=true;
                        ESP_LOGI(TAG,"corner %u: facing the leg (%+.1f deg from the takeoff nose)",
                                 corner,(double)(want/DEG2RAD));
                    } else yaw_rel=yaw_ramp(yaw_rel,want,CONFIG_EXPERIMENT_YAW_RATE_DPS*DEG2RAD*dt);
                }
                // Bound setpoint lead if the aircraft lags; requested speed is a setpoint limit.
                if (turned && hypotf(command.x-(d.x-home.x),command.y-(d.y-home.y))<0.25f)
                    command=experiment_step(command,goal,request.speed,dt);
                mavlink_set_position_ned(home.x+command.x,home.y+command.y,target_z,yaw_sp(home.heading,yaw_rel));
                float error=hypotf(d.x-home.x-goal.x,d.y-home.y-goal.y);
                if (experiment_settled(error,hypotf(d.vx,d.vy),0.1f) &&
                    hypotf(command.x-goal.x,command.y-goal.y)<0.001f) {
                    stage=EXP_DWELL; began=now; settled=0; phase(stage,corner);
                }
                if (now-began>120000) { aborted=true; stage=EXP_LAND; began=now; last_action=0; phase(stage,corner); }
            }
            if (stage==EXP_LAND) {
                // Stop offboard setpoints once requesting PX4's autonomous land mode.
                controls(false);
                if (!d.armed) { phase(aborted?EXP_ABORT:EXP_DONE,corner); break; }
                bool px4_landing = d.custom_main_mode==PX4_MAIN_MODE_AUTO &&
                                   d.custom_sub_mode==PX4_SUB_MODE_AUTO_LAND;
                if (px4_landing) {
                    land_engaged=true;   // PX4 owns the landing; stop re-sending
#if CONFIG_EXPERIMENT_TOUCHDOWN_DISARM
                    /* Cut the motors as soon as it is down (Kconfig help). home0.z is the
                     * takeoff height: EV fusion (EKF2_EV_CTRL 9) never moves z. */
                    bool down = home0.z-d.z < TOUCHDOWN_HEIGHT_M && fabsf(d.vz) < TOUCHDOWN_VZ_M_S &&
                                now-began >= TOUCHDOWN_MIN_LAND_MS;
                    if (!down) touchdown_since=0;
                    else if (!touchdown_since) touchdown_since=now;
                    if (touchdown_since && now-touchdown_since >= TOUCHDOWN_HOLD_MS &&
                        (!touchdown_sent || now-touchdown_sent >= TOUCHDOWN_RESEND_MS)) {
                        mavlink_force_disarm(); touchdown_sent=now;
                    }
#endif
                } else if (land_engaged) {
                    // Mode changed after PX4 accepted LAND (pilot or PX4 failsafe).
                    // Never fight it by re-commanding LAND.
                    phase(EXP_PILOT_TAKEOVER,corner); break;
                } else if (!last_action || now-last_action>=1000) {
                    mavlink_send_land_command(); last_action=now;
                }
                if (now-began>30000) { phase(EXP_ABORT,corner); break; }
            }
        }
    }
}
