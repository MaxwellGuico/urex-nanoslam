"""Run the actual onboard mission C state machine against a deterministic fake PX4.
This verifies control sequencing and timing, not aircraft dynamics or hardware.
"""
from pathlib import Path
import math
import subprocess
import pytest
ROOT=Path(__file__).resolve().parents[2]

@pytest.mark.parametrize('without_tof,obstacle_abort,yaw_to_travel',
                         [(False, True, False), (False, False, False), (True, False, False), (False, False, True)])
def test_onboard_mission_state_machine(tmp_path, without_tof, obstacle_abort, yaw_to_travel):
    includes={
    'esp_timer.h':'#include <stdint.h>\nint64_t esp_timer_get_time(void);\n',
    'esp_log.h':'#define ESP_LOGI(...) ((void)0)\n#define ESP_LOGW(...) ((void)0)\n#define ESP_LOGE(...) ((void)0)\n',
    'tof_task.h':'#include <stdbool.h>\n#define TOF_NAV_MAX_FRAME_AGE_MS 250\nbool tof_all_sensors_fresh(unsigned);\nfloat tof_get_min_range_in_sector(float,float);\n',
    'wifi_task.h':'#include <stdbool.h>\nbool wifi_land_requested(void);\nvoid wifi_clear_land_request(void);\nvoid wifi_clear_start_request(void);\n',
    # no localisation in the simulator: the mission keeps its takeoff home
    'loc_task.h':'#include <stdbool.h>\nstatic inline bool loc_map_frame_start(float *x,float *y,float *yaw)'
                 '{(void)x;(void)y;(void)yaw;return false;}\n',
    'freertos/FreeRTOS.h':'''#pragma once
#include <assert.h>
#define pdTRUE 1
#define portMAX_DELAY 0xffffffff
#define pdMS_TO_TICKS(x) (x)
#define configASSERT(x) assert(x)
''',
    'freertos/task.h':'void vTaskDelay(unsigned);\n',
    'freertos/queue.h':'''typedef void *QueueHandle_t;
QueueHandle_t xQueueCreate(unsigned,unsigned);
int xQueueSend(QueueHandle_t,const void *,unsigned);
int xQueueReceive(QueueHandle_t,void *,unsigned);
''',
    'freertos/semphr.h':'''typedef void *SemaphoreHandle_t;
SemaphoreHandle_t xSemaphoreCreateMutex(void);
int xSemaphoreTake(SemaphoreHandle_t,unsigned);
void xSemaphoreGive(SemaphoreHandle_t);
''',
    }
    for name,content in includes.items():
        path=tmp_path/name; path.parent.mkdir(parents=True,exist_ok=True); path.write_text(content)
    # Move just the translation unit so its hardware headers resolve to these fakes.
    mission=tmp_path/'experiment_task.c'; mission.write_text((ROOT/'main/experiment_task.c').read_text())
    simulator=tmp_path/'simulator.c'
    simulator.write_text(r'''
#include "experiment_task.h"
#include "mavlink_task.h"
#include "freertos/FreeRTOS.h"
#include <assert.h>
#include <math.h>
#include <setjmp.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static jmp_buf finished;
static drone_state_t d;
static experiment_request_t request;
static int force_count;
static unsigned longest_dwell;
static int delivered, scenario, land_count, arm_count, mode_count, land_ticks;
static int64_t now_us=1000000;
static unsigned last_phase=255,last_corner=255,dwell_began,dwell_count;
static float min_x=1000,max_x=-1000,min_y=1000,max_y=-1000,min_z=1000;
void *xQueueCreate(unsigned n,unsigned s) {(void)n;(void)s;return (void*)1;}
void *xSemaphoreCreateMutex(void) {return (void*)1;}
int xSemaphoreTake(void *p,unsigned t) {(void)p;(void)t;return 1;}
void xSemaphoreGive(void *p) {(void)p;}
int xQueueSend(void *q,const void *r,unsigned t) {(void)q;(void)t;request=*(const experiment_request_t*)r;return 1;}
int xQueueReceive(void *q,void *r,unsigned t) {
 (void)q;(void)t;
 if(delivered++) longjmp(finished,1);
 memcpy(r,&request,sizeof(request)); return 1;
}
int64_t esp_timer_get_time(void) {return now_us;}
void vTaskDelay(unsigned ms) {
 experiment_status_t status=experiment_status();
 if(last_phase==EXP_DWELL && (status.phase!=last_phase || status.corner!=last_corner)) {
    assert((unsigned)(now_us/1000)-dwell_began>=3000); ++dwell_count;
    if((unsigned)(now_us/1000)-dwell_began>longest_dwell) longest_dwell=(unsigned)(now_us/1000)-dwell_began;
 }
 if(status.phase==EXP_DWELL && last_phase!=EXP_DWELL) dwell_began=now_us/1000;
 last_phase=status.phase; last_corner=status.corner;
 now_us+=ms*1000;
 assert(now_us<200000000);
 d.last_pos_ms=d.last_att_ms=d.last_hb_ms=now_us/1000;
 /* Race: PX4 messages stamped by the MAVLink task 1 ms after the mission
  * loop read its clock. Must count as fresh, not as ~49 days old. */
 if(scenario==12) d.last_pos_ms=d.last_att_ms=d.last_hb_ms=now_us/1000+1;
 if(scenario==6 && status.phase==EXP_PRESTREAM) { d.armed=true; d.custom_main_mode=3; }
 if(scenario==7 && status.phase==EXP_ARM) d.custom_main_mode=3;
 if(scenario==2 && status.phase==EXP_LEG) d.custom_main_mode=3; // pilot takeover
 // PX4 accepted LAND, then the pilot switches mode 3 s later: the ESP must not re-command LAND.
 if(scenario==10 && status.phase==EXP_LAND && land_count && ++land_ticks==150) d.custom_main_mode=3;
 /* PX4 LAND descends at 0.2 m/s and stays armed (its land detector is slow): the
  * ESP must cut the motors once down and still, never while still descending. */
 if(scenario==13 && status.phase==EXP_LAND && land_count) {
    if(d.z<2.0f) { d.z=fminf(2.0f,d.z+0.2f*ms/1000.f); d.vz=0.2f; assert(force_count==0); }
    else d.vz=0;
 }
}
drone_state_t mavlink_get_state(void) {return d;}
clock_sync_status_t mavlink_clock_status(void) {
 return (clock_sync_status_t){.locked=!(scenario==3 && experiment_status().phase==EXP_LEG),.rtt_us=1000};
}
bool tof_all_sensors_fresh(unsigned age) {
 assert(!CONFIG_EXPERIMENT_WITHOUT_TOF);
 (void)age;return !(scenario==9 && experiment_status().phase==EXP_LEG);
}
float tof_get_min_range_in_sector(float a,float b) {
 assert(!CONFIG_EXPERIMENT_WITHOUT_TOF && CONFIG_EXPERIMENT_OBSTACLE_ABORT);
 (void)a;(void)b; return scenario==4 && experiment_status().phase==EXP_LEG ? .2f:10.f;
}
bool wifi_land_requested(void) {return false;}
void wifi_clear_land_request(void) {}
void wifi_clear_start_request(void) {}
void mavlink_set_hold(void) {}
void mavlink_set_offboard_mode(void) {++mode_count;if(scenario!=5) d.custom_main_mode=6;}
void mavlink_arm(bool armed) {++arm_count;d.armed=armed;}
void mavlink_force_disarm(void) {++force_count;d.armed=false;}
/* PX4 parameter re-read: 15 = EKF2_EV_CTRL 0 for a loc test, 16 = as expected,
 * 17 = PX4 never answers. Answers arrive 30 ms after a request. */
static int param_requests; static int64_t param_asked_us;
void mavlink_request_px4_params(void) {++param_requests; param_asked_us=now_us;}
px4_params_t mavlink_get_px4_params(void) {
 px4_params_t p={0};
 if(scenario==17 || !param_requests || now_us-param_asked_us<30000) return p;
 uint32_t t=(uint32_t)(now_us/1000);
 float v[3]={scenario==15?0.f:9.f,.32f,.9f};
 for(int i=0;i<PX4P_COUNT;++i){p.value[i]=v[i];p.rx_ms[i]=t;p.have[i]=true;}
 return p;
}
void mavlink_send_land_command(void) {
 ++land_count;d.custom_main_mode=4;
 if(scenario==10 || scenario==13) d.custom_sub_mode=6; else d.armed=false;
}
static bool have_sp; static float sp_x,sp_y,sp_yaw; static int turned_legs;
void mavlink_set_position_ned(float x,float y,float z,float yaw) {
 if(have_sp) {
    float dyaw=fabsf(remainderf(yaw-sp_yaw,6.2831853f));
    float dx=x-sp_x,dy=y-sp_y;
    if(CONFIG_EXPERIMENT_YAW_TO_TRAVEL) {
       /* ramped: never more than the turn rate per 20 ms tick */
       assert(dyaw<=CONFIG_EXPERIMENT_YAW_RATE_DPS*0.0174533f*0.02f+1e-4f);
       if(dyaw>1e-4f) assert(hypotf(dx,dy)<1e-3f);            /* turns on the spot */
       if(hypotf(dx,dy)>1e-3f) assert(fabsf(remainderf(atan2f(dy,dx)-yaw,6.2831853f))<1e-3f); /* nose first */
       if(dyaw>1e-4f) ++turned_legs;
    } else assert(fabsf(remainderf(yaw-.4f,6.2831853f))<1e-4f); /* fixed at the takeoff heading */
 }
 have_sp=true; sp_x=x; sp_y=y; sp_yaw=yaw;
 d.x=x;d.y=y;d.z=z;d.heading=yaw;
 /* Extents in the takeoff frame (forward/right of the nose at takeoff, home
  * (10,-3), heading .4 rad): the rectangle must follow the drone's nose, not
  * PX4's arbitrary north. */
 float dx=x-10,dy=y+3,c=cosf(.4f),s=sinf(.4f);
 float f=10+dx*c+dy*s,r=-3-dx*s+dy*c;
 min_x=fminf(min_x,f);max_x=fmaxf(max_x,f);
 min_y=fminf(min_y,r);max_y=fmaxf(max_y,r);min_z=fminf(min_z,z);
}
int main(int argc,char **argv) {
 assert(argc==2);scenario=atoi(argv[1]);
 d=(drone_state_t){.x=10,.y=-3,.z=2,.heading=.4,.last_pos_ms=1000,.last_att_ms=1000,.last_hb_ms=1000};
 if(scenario==8) d.x=NAN;
 experiment_init();
 request=(experiment_request_t){.id=22,.mode=(scenario==1||scenario==10||scenario==13)?1:(scenario==11?3:(scenario==14?6:2)),
                                 .width=scenario==14?-2:2,.length=3,.altitude=.5,.speed=.3};
 if(scenario>=15) { request.mode=1; request.check_params=true;
                    request.expect=(px4_params_expect_t){.ev_ctrl=9,.eva_noise=.32f,.flow_scale=NAN}; }
 assert(experiment_submit(&request));
 if(!setjmp(finished)) experiment_task(NULL);
 experiment_status_t status=experiment_status();
 assert(!experiment_controls_enabled());
 if(scenario==0 || scenario==1 || scenario==12 || (CONFIG_EXPERIMENT_WITHOUT_TOF && (scenario==4 || scenario==9))
    || (!CONFIG_EXPERIMENT_OBSTACLE_ABORT && scenario==4)) {
   assert(status.phase==EXP_DONE && land_count>0 && arm_count>0 && mode_count>0);
   assert(fabsf(d.x-10)<.001f && fabsf(d.y+3)<.001f && fabsf(min_z-1.5)<.001f);
   assert(dwell_count==(scenario==1?1:5));
   if(scenario!=1) {assert(fabsf(max_x-13)<.001f && fabsf(max_y+1)<.001f);}
 } else if(scenario==11) {
   /* centred rectangle: takeoff mid bottom edge, corners at E -1..+1 around home */
   assert(status.phase==EXP_DONE && land_count>0 && dwell_count==6);
   assert(fabsf(d.x-10)<.001f && fabsf(d.y+3)<.001f);
   assert(fabsf(max_x-13)<.001f && fabsf(min_x-10)<.001f);
   assert(fabsf(min_y+4)<.001f && fabsf(max_y+2)<.001f);
 } else if(scenario==2 || scenario==6 || scenario==7) {
   assert(status.phase==EXP_PILOT_TAKEOVER && land_count==0);
 } else if(scenario==3 || scenario==4 || scenario==9) {
   assert(status.phase==EXP_ABORT && land_count>0);
 } else if(scenario==8) {
   assert(status.phase==EXP_REJECTED && arm_count==0 && mode_count==0);
 } else if(scenario==10) {
   assert(status.phase==EXP_PILOT_TAKEOVER && land_count==1 && d.armed);
 } else if(scenario==5) {
   assert(status.phase==EXP_ABORT && arm_count==0);
 } else if(scenario==14) {
   /* go-to: 3 m forward, 2 m left of the takeoff nose (heading .4 rad), landed there */
   float c=cosf(.4f),s=sinf(.4f);
   assert(status.phase==EXP_DONE && land_count>0 && dwell_count==2 && longest_dwell>=5000);
   assert(fabsf(d.x-(10+3*c+2*s))<.001f && fabsf(d.y-(-3+3*s-2*c))<.001f);
   assert(fabsf(max_x-13)<.001f && fabsf(min_y+5)<.001f);
 } else if(scenario==13) {
   assert(status.phase==EXP_DONE && force_count>=1 && !d.armed && fabsf(d.z-2.0f)<1e-3f);
 } else if(scenario==15 || scenario==17) {
   /* wrong parameters, or PX4 silent: refused before streaming, never armed */
   assert(status.phase==EXP_REJECTED && arm_count==0 && mode_count==0 && param_requests>=1);
   if(scenario==17) assert(param_requests>=6);   /* re-asked every 0.5 s for 3 s */
 } else if(scenario==16) {
   assert(status.phase==EXP_DONE && land_count>0 && arm_count>0 && param_requests==1);
 }
 if(scenario<15) assert(param_requests==0);   /* old 23/24-byte commands: no check */
 if(scenario!=13) assert(force_count==0);
 if(status.phase==EXP_DONE) assert(fabsf(remainderf(d.heading-.4f,6.2831853f))<1e-4f); /* lands facing the takeoff nose */
 if(CONFIG_EXPERIMENT_YAW_TO_TRAVEL && (scenario==0 || scenario==11)) assert(turned_legs>0);
 puts("onboard simulation passed");
 return 0;
}
''')
    binary=tmp_path/'mission'
    subprocess.run(['cc','-std=c11','-Wall','-Wextra','-Wno-unused-variable',
        '-DCONFIG_EXPERIMENT_MISSION_ENABLED=1','-DCONFIG_BENCH_MODE=0','-DCONFIG_EXPERIMENT_TOUCHDOWN_DISARM=1',
        f'-DCONFIG_EXPERIMENT_WITHOUT_TOF={int(without_tof)}',
        f'-DCONFIG_EXPERIMENT_OBSTACLE_ABORT={int(obstacle_abort)}',
        f'-DCONFIG_EXPERIMENT_YAW_TO_TRAVEL={int(yaw_to_travel)}','-DCONFIG_EXPERIMENT_YAW_RATE_DPS=30',
        '-I',str(tmp_path),'-I',str(ROOT/'main'),str(mission),str(simulator),
        str(ROOT/'main/experiment_plan.c'),str(ROOT/'main/px4_params.c'),'-lm','-o',str(binary)],check=True)
    for scenario in range(18):
        subprocess.run([str(binary),str(scenario)],check=True)


def test_square_laps_waypoints(tmp_path):
    """Mode 4: the centred square flown 4 times (16 corners), takeoff first and
    landing last; firmware and laptop preview agree."""
    from experiment_protocol import mission_waypoints, MODE_CODES
    harness = tmp_path / 'h.c'
    harness.write_text(r'''
#include <stdio.h>
#include "experiment_plan.h"
int main(void) {
    unsigned n = experiment_waypoint_count(4);
    printf("%u\n", n);
    for (unsigned i = 0; i < n; i++) {
        experiment_xy_t p = experiment_waypoint(4, i, 2.0f, 2.0f);
        printf("%.3f %.3f\n", p.x, p.y);
    }
    return 0;
}
''')
    exe = tmp_path / 'h'
    subprocess.run(['cc', '-I', str(ROOT / 'main'), str(harness), str(ROOT / 'main/experiment_plan.c'),
                    '-lm', '-o', str(exe)], check=True)
    lines = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split('\n')
    n = int(lines[0])
    fw = [tuple(map(float, l.split())) for l in lines[1:1 + n]]
    assert n == 18
    assert fw[0] == (0, 0) and fw[-1] == (0, 0)
    corners = fw[1:17]
    assert corners[:4] == [(0, -1), (2, -1), (2, 1), (0, 1)]
    assert corners == corners[:4] * 4
    assert MODE_CODES['square-laps'] == 4
    assert [tuple(map(float, p)) for p in mission_waypoints('square-laps', 2, 2)] == fw


def test_square_laps_count_is_per_mission(tmp_path):
    """The lap count sent with the mission (CMD_EXPERIMENT byte 23) sets the
    waypoints; 0 means the default; firmware and laptop preview agree."""
    from experiment_protocol import mission_waypoints, build_experiment
    harness = tmp_path / 'h.c'
    harness.write_text(r'''
#include <stdio.h>
#include "experiment_plan.h"
int main(void) {
    unsigned laps[] = {2, 0, 99};
    for (int k = 0; k < 3; k++) {
        experiment_set_square_laps(laps[k]);
        unsigned n = experiment_waypoint_count(4);
        printf("%u", n);
        for (unsigned i = 0; i < n; i++) {
            experiment_xy_t p = experiment_waypoint(4, i, 5.0f, 3.0f);
            printf(" %.3f %.3f", p.x, p.y);
        }
        printf("\n");
    }
    return 0;
}
''')
    exe = tmp_path / 'h'
    subprocess.run(['cc', '-I', str(ROOT / 'main'), str(harness), str(ROOT / 'main/experiment_plan.c'),
                    '-lm', '-o', str(exe)], check=True)
    out = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split('\n')
    two = list(map(float, out[0].split()))
    assert int(two[0]) == 10
    fw = [(two[1 + 2 * i], two[2 + 2 * i]) for i in range(10)]
    assert [tuple(map(float, p)) for p in mission_waypoints('square-laps', 3, 5, 2)] == fw
    assert int(out[1].split()[0]) == 18          # 0 -> default 4 laps
    assert int(out[2].split()[0]) == 2 + 4 * 10  # clamped to the maximum
    assert len(build_experiment(1, 'square-laps', 3, 5, .5, .3)) == 23
    command = build_experiment(1, 'square-laps', 3, 5, .5, .3, laps=2)
    assert len(command) == 24 and command[23] == 2


def test_corner_laps_waypoints(tmp_path):
    """Mode 5: mode 4's rectangle with takeoff at its back-left corner; firmware
    and laptop preview agree, every lap ends at home, and the mission ends there."""
    from experiment_protocol import mission_waypoints, MODE_CODES, build_experiment
    harness = tmp_path / 'h.c'
    harness.write_text(r'''
#include <stdio.h>
#include "experiment_plan.h"
int main(void) {
    experiment_set_square_laps(2);
    unsigned n = experiment_waypoint_count(5);
    printf("%u", n);
    for (unsigned i = 0; i < n; i++) {
        experiment_xy_t p = experiment_waypoint(5, i, 5.0f, 3.0f);
        printf(" %.3f %.3f", p.x, p.y);
    }
    printf("\n");
    return 0;
}
''')
    exe = tmp_path / 'h'
    subprocess.run(['cc', '-I', str(ROOT / 'main'), str(harness), str(ROOT / 'main/experiment_plan.c'),
                    '-lm', '-o', str(exe)], check=True)
    v = list(map(float, subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split()))
    n = int(v[0])
    fw = [(v[1 + 2 * i], v[2 + 2 * i]) for i in range(n)]
    assert n == 9
    assert fw == [(0, 0), (5, 0), (5, 3), (0, 3), (0, 0), (5, 0), (5, 3), (0, 3), (0, 0)]
    assert [tuple(map(float, p)) for p in mission_waypoints('corner-laps', 3, 5, 2)] == fw
    assert MODE_CODES['corner-laps'] == 5
    assert build_experiment(1, 'corner-laps', 3, 5, .5, .3, laps=2)[2] == 5


def test_goto_waypoints(tmp_path):
    """Mode 6: takeoff, one target (length forward, width right, negatives allowed),
    landing at the target; firmware and laptop preview agree."""
    from experiment_protocol import mission_waypoints, MODE_CODES, build_experiment
    harness = tmp_path / 'h.c'
    harness.write_text(r'''
#include <stdio.h>
#include "experiment_plan.h"
int main(void) {
    unsigned n = experiment_waypoint_count(6);
    printf("%u\n", n);
    for (unsigned i = 0; i < n; i++) {
        experiment_xy_t p = experiment_waypoint(6, i, -1.5f, 2.25f);
        printf("%.3f %.3f\n", p.x, p.y);
    }
    float yaw = 0;
    int ok = experiment_leg_yaw(6, 1, -1.5f, 2.25f, &yaw);
    printf("%d %.4f\n", ok, yaw);
    return 0;
}
''')
    exe = tmp_path / 'h'
    subprocess.run(['cc', '-I', str(ROOT / 'main'), str(harness), str(ROOT / 'main/experiment_plan.c'),
                    '-lm', '-o', str(exe)], check=True)
    lines = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.split('\n')
    n = int(lines[0])
    fw = [tuple(map(float, l.split())) for l in lines[1:1 + n]]
    assert n == 2 and fw == [(0, 0), (-1.5, 2.25)]
    ok, yaw = lines[1 + n].split()
    assert ok == '1' and abs(float(yaw) - math.atan2(2.25, -1.5)) < 1e-3
    assert MODE_CODES['goto'] == 6
    assert [tuple(map(float, p)) for p in mission_waypoints('goto', 2.25, -1.5)] == fw
    assert build_experiment(1, 'goto', 2.25, -1.5)[2] == 6
    for width, length in ((0.1, 0.1), (0, 10.5), (-11, 0)):
        with pytest.raises(ValueError):
            build_experiment(1, 'goto', width, length)


def test_map_to_start_round_trip(tmp_path):
    """--target-map: map point -> (forward, right) of the start box, and back."""
    from experiment_protocol import map_to_start, read_loc_start
    sn, se, syaw = -0.058, -0.249, 33.0
    fwd, right = map_to_start(2.0, 1.5, sn, se, syaw)
    y = math.radians(syaw)
    assert abs(sn + fwd * math.cos(y) - right * math.sin(y) - 2.0) < 1e-9
    assert abs(se + fwd * math.sin(y) + right * math.cos(y) - 1.5) < 1e-9
    assert map_to_start(0, 0, 0, 0, 90) == pytest.approx((0, 0))
    assert map_to_start(0, 1, 0, 0, 90) == pytest.approx((1, 0))   # east is forward when facing east
    cfg = tmp_path / 'sdkconfig'
    cfg.write_text('CONFIG_LOC_START_X_MM=-58\nCONFIG_LOC_START_Y_MM=-249\nCONFIG_LOC_START_YAW_CDEG=386\n')
    assert read_loc_start(cfg) == pytest.approx((-0.058, -0.249, 3.86))
    cfg.write_text('CONFIG_DRONE_ID=8\n')
    with pytest.raises(ValueError):
        read_loc_start(cfg)


def test_px4_params_decode_and_check(tmp_path):
    """main/px4_params.c: PX4's bytewise INT32 PARAM_VALUE, freshness, mismatch text."""
    harness = tmp_path / 'p.c'
    harness.write_text(r'''
#include "px4_params.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
static float int_bits(int32_t v){float f;memcpy(&f,&v,4);return f;}
int main(void){
 px4_params_t p={0}; char why[96]; char id[16];
 memset(id,0,16); strcpy(id,"EKF2_EV_CTRL");
 assert(px4_params_update(&p,id,int_bits(9),6,100)==0 && p.value[0]==9.f);
 memset(id,0,16); strcpy(id,"EKF2_EVA_NOISE");
 assert(px4_params_update(&p,id,.32f,9,100)==1);
 memcpy(id,"SENS_FLOW_SCALE_",16);                      /* 16 chars, no NUL: not ours */
 assert(px4_params_update(&p,id,1.f,9,100)==-1);
 memset(id,0,16); strcpy(id,"SENS_FLOW_SCALE");
 assert(!px4_params_fresh_since(&p,50));
 assert(px4_params_check(&p,(px4_params_expect_t){9,.32f,NAN},why,sizeof why)==1 && strstr(why,"SENS_FLOW_SCALE"));
 assert(px4_params_update(&p,id,.9f,9,120)==2);
 assert(px4_params_fresh_since(&p,100) && !px4_params_fresh_since(&p,101));
 assert(px4_params_fresh_since(&p,0xfffffff0u));          /* across the 49-day wrap */
 assert(px4_params_check(&p,(px4_params_expect_t){9,.32f,.9f},why,sizeof why)==0);
 assert(px4_params_check(&p,(px4_params_expect_t){9,.32f,NAN},why,sizeof why)==0);
 assert(px4_params_check(&p,(px4_params_expect_t){0,NAN,NAN},why,sizeof why)==1);
 assert(!strcmp(why,"EKF2_EV_CTRL is 9, expected 0"));
 assert(px4_params_check(&p,(px4_params_expect_t){9,.05f,NAN},why,sizeof why)==1 && strstr(why,"EKF2_EVA_NOISE"));
 assert(px4_params_check(&p,(px4_params_expect_t){9,.32f,.88f},why,sizeof why)==1 && strstr(why,"SENS_FLOW_SCALE"));
 puts("ok"); return 0;
}
''')
    exe = tmp_path / 'p'
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-I', str(ROOT / 'main'), str(harness),
                    str(ROOT / 'main/px4_params.c'), '-lm', '-o', str(exe)], check=True)
    assert subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout.strip() == 'ok'
