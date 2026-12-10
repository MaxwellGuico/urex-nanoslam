"""SLAM -> EKF2 feedback (main/ekf2_feedback.h): the pure maths, and the
onboard mission with feedback on, against a fake PX4 and a fake SLAM bridge.
Verifies sequencing, not EKF2 itself (see ekf2_feedback.h for PX4's side).
"""
from pathlib import Path
import subprocess
import pytest
ROOT = Path(__file__).resolve().parents[2]


def build(tmp_path, name, sources, defines=(), includes=()):
    binary = tmp_path / name
    subprocess.run(['cc', '-std=c11', '-Wall', '-Wextra', '-Werror', '-Wno-unused-variable',
                    *[f'-D{d}' for d in defines], *sum((['-I', str(i)] for i in includes), []),
                    *map(str, sources), '-lm', '-o', str(binary)], check=True)
    return binary


def test_feedback_maths(tmp_path):
    harness = tmp_path / 'maths.c'
    harness.write_text(r'''
#include "ekf2_feedback.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#define NEAR(a,b) (fabsf((a)-(b))<1e-5f)
int main(void) {
  float dx=0, dy=0;
  /* PX4 drifted 10 cm north of SLAM: push it 10 cm south */
  assert(ekf2_fb_correction(1.0f,2.0f, 1.1f,2.0f, 0,0, .05f,.3f, &dx,&dy));
  assert(NEAR(dx,-.1f) && NEAR(dy,0));
  /* base: PX4 frame was 5 m off the odometry frame at arming */
  assert(ekf2_fb_correction(1.0f,2.0f, 6.0f,1.8f, 5.0f,0, .05f,.3f, &dx,&dy));
  assert(NEAR(dx,0) && NEAR(dy,.2f));
  /* below the minimum: nothing to send */
  assert(!ekf2_fb_correction(1.0f,2.0f, 1.03f,2.0f, 0,0, .05f,.3f, &dx,&dy));
  /* clipped to the maximum along the same direction */
  assert(ekf2_fb_correction(0,0, .6f,.8f, 0,0, .05f,.3f, &dx,&dy));
  assert(NEAR(hypotf(dx,dy),.3f) && NEAR(dx,-.18f) && NEAR(dy,-.24f));
  assert(!ekf2_fb_correction(NAN,0, 0,0, 0,0, .05f,.3f, &dx,&dy));

  /* step matching: PX4 applies roughly what was asked */
  assert(ekf2_fb_step_matches(-.098f,.003f, -.1f,0));
  assert(ekf2_fb_step_matches(.27f,-.01f, .3f,0));
  assert(!ekf2_fb_step_matches(0,0, -.1f,0));        /* ordinary sample: no step */
  assert(!ekf2_fb_step_matches(.004f,-.002f, .06f,0)); /* noise vs a small request */
  assert(!ekf2_fb_step_matches(.1f,0, -.1f,0));      /* wrong direction */
  assert(!ekf2_fb_step_matches(.6f,0, .1f,0));       /* a PX4 glitch, not ours */
  assert(!ekf2_fb_step_matches(.1f,0, 0,0));         /* nothing pending */

  /* burst measurement: extrapolated PX4 position + unapplied correction */
  float mx, my;
  ekf2_fb_measurement(1,2, .3f,0, .02f, -.1f,.05f, &mx,&my);
  assert(NEAR(mx,1.006f-.1f) && NEAR(my,2.05f));
  ekf2_fb_measurement(1,2, .3f,0, 5.0f, 0,0, &mx,&my);   /* age capped at 0.1 s */
  assert(NEAR(mx,1.03f));
  ekf2_fb_measurement(1,2, .3f,0, -1.0f, 0,0, &mx,&my);  /* clock skew: no rewind */
  assert(NEAR(mx,1.0f));
  puts("feedback maths ok");
  return 0;
}
''')
    binary = build(tmp_path, 'maths', [harness, ROOT / 'main/ekf2_feedback.c'],
                   includes=[ROOT / 'main'])
    subprocess.run([str(binary)], check=True)


FAKES = {
    'esp_timer.h': '#include <stdint.h>\nint64_t esp_timer_get_time(void);\n',
    'esp_log.h': '#define ESP_LOGI(...) ((void)0)\n#define ESP_LOGW(...) ((void)0)\n',
    'tof_task.h': '#include <stdbool.h>\n#define TOF_NAV_MAX_FRAME_AGE_MS 250\n'
                  'bool tof_all_sensors_fresh(unsigned);\nfloat tof_get_min_range_in_sector(float,float);\n',
    'wifi_task.h': '#include <stdbool.h>\nbool wifi_land_requested(void);\n'
                   'void wifi_clear_land_request(void);\nvoid wifi_clear_start_request(void);\n',
    'freertos/FreeRTOS.h': '#pragma once\n#include <assert.h>\n#define pdTRUE 1\n'
                           '#define portMAX_DELAY 0xffffffff\n#define pdMS_TO_TICKS(x) (x)\n'
                           '#define configASSERT(x) assert(x)\n',
    'freertos/task.h': 'void vTaskDelay(unsigned);\n',
    'freertos/queue.h': 'typedef void *QueueHandle_t;\nQueueHandle_t xQueueCreate(unsigned,unsigned);\n'
                        'int xQueueSend(QueueHandle_t,const void *,unsigned);\n'
                        'int xQueueReceive(QueueHandle_t,void *,unsigned);\n',
    'freertos/semphr.h': 'typedef void *SemaphoreHandle_t;\nSemaphoreHandle_t xSemaphoreCreateMutex(void);\n'
                         'int xSemaphoreTake(SemaphoreHandle_t,unsigned);\nvoid xSemaphoreGive(SemaphoreHandle_t);\n',
}

SIMULATOR = r'''
#include "experiment_task.h"
#include "mavlink_task.h"
#include "slam_bridge.h"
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
static int delivered, scenario, passes, resets, dwells;
static int64_t now_us=1000000;
static uint32_t pass_ready_ms, reset_at_ms, reset_seen_ms;
static unsigned last_phase=255,last_corner=255;
static mavlink_pos_reset_state_t reset_state;
static uint32_t ms(void) {return (uint32_t)(now_us/1000);}
void *xQueueCreate(unsigned n,unsigned s) {(void)n;(void)s;return (void*)1;}
void *xSemaphoreCreateMutex(void) {return (void*)1;}
int xSemaphoreTake(void *p,unsigned t) {(void)p;(void)t;return 1;}
void xSemaphoreGive(void *p) {(void)p;}
int xQueueSend(void *q,const void *r,unsigned t) {(void)q;(void)t;request=*(const experiment_request_t*)r;return 1;}
int xQueueReceive(void *q,void *r,unsigned t) {
 (void)q;(void)t; if(delivered++) longjmp(finished,1);
 memcpy(r,&request,sizeof(request)); return 1;
}
int64_t esp_timer_get_time(void) {return now_us;}
void vTaskDelay(unsigned t) {
 experiment_status_t st=experiment_status();
 if(last_phase==EXP_DWELL && (st.phase!=last_phase || st.corner!=last_corner)) {
   ++dwells;
   /* the 3 s hold restarts after PX4's step, as ETH resumes after correcting */
   if(scenario==0) assert(reset_seen_ms && ms()-reset_seen_ms>=3000);
 }
 last_phase=st.phase; last_corner=st.corner;
 now_us+=t*1000;
 assert(now_us<400000000);
 d.last_pos_ms=d.last_att_ms=d.last_hb_ms=ms();
 if(reset_state==POS_RESET_SENDING && ms()-reset_at_ms>=300) {
   reset_state = scenario==1 ? POS_RESET_FAILED : POS_RESET_APPLIED;
   if(scenario==0) { d.x+=0.1f; reset_seen_ms=ms(); }  /* PX4 steps; drone is now off the waypoint */
 }
}
drone_state_t mavlink_get_state(void) {return d;}
clock_sync_status_t mavlink_clock_status(void) {return (clock_sync_status_t){.locked=1,.rtt_us=1000};}
bool tof_all_sensors_fresh(unsigned a) {(void)a;return true;}
float tof_get_min_range_in_sector(float a,float b) {(void)a;(void)b;return 10.f;}
bool wifi_land_requested(void) {return false;}
void wifi_clear_land_request(void) {}
void wifi_clear_start_request(void) {}
void mavlink_set_hold(void) {}
void mavlink_set_offboard_mode(void) {d.custom_main_mode=6;}
void mavlink_arm(bool a) {d.armed=a;}
void mavlink_send_land_command(void) {d.custom_main_mode=4;d.armed=false;}
/* Hold the setpoint only after PX4's step has been flown out for 1 s */
void mavlink_set_position_ned(float x,float y,float z,float yaw) {
 if(reset_seen_ms && ms()-reset_seen_ms<1000 && fabsf(d.x-x)>.05f) return;
 d.x=x;d.y=y;d.z=z;d.heading=yaw;
}
bool slam_bridge_request_pass(uint32_t *seq) {
 ++passes; *seq=7; pass_ready_ms=ms()+(scenario==2?60000:2000); return scenario!=3;
}
bool slam_bridge_pass_done(uint32_t seq) {assert(seq==7); return ms()>=pass_ready_ms;}
bool slam_bridge_px4_correction(float *dx,float *dy) {*dx=-.1f;*dy=0;return true;}
bool mavlink_request_position_reset(float dx,float dy) {
 assert(dx==-.1f && dy==0); assert(reset_state!=POS_RESET_SENDING);
 /* only while holding steady at a waypoint, never mid-leg */
 assert(experiment_status().phase==EXP_DWELL && hypotf(d.vx,d.vy)<.08f);
 ++resets; reset_state=POS_RESET_SENDING; reset_at_ms=ms(); reset_seen_ms=0; return true;
}
mavlink_pos_reset_state_t mavlink_position_reset_state(void) {return reset_state;}
int main(int argc,char **argv) {
 assert(argc==2); scenario=atoi(argv[1]);
 d=(drone_state_t){.x=10,.y=-3,.z=2,.heading=.4,.last_pos_ms=1000,.last_att_ms=1000,.last_hb_ms=1000};
 experiment_init();
 /* the 2 m x 2 m square, takeoff at a corner */
 request=(experiment_request_t){.id=31,.mode=2,.width=2,.length=2,.altitude=.5,.speed=.3};
 assert(experiment_submit(&request));
 if(!setjmp(finished)) experiment_task(NULL);
 experiment_status_t st=experiment_status();
 printf("scenario %d: phase %u, %d holds, %d passes, %d resets, %.1f s\n",
        scenario, st.phase, dwells, passes, resets, now_us/1e6);
 assert(st.phase==EXP_DONE && dwells==5 && passes==5);
 /* 0 applied, 1 PX4 ignores it, 2 pass too slow (gives up), 3 too few poses */
 assert(resets==(scenario<=1?5:scenario==2?5:0));
 return 0;
}
'''


def test_mission_feedback_at_holds(tmp_path):
    for name, content in FAKES.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
    mission = tmp_path / 'experiment_task.c'
    mission.write_text((ROOT / 'main/experiment_task.c').read_text())
    sim = tmp_path / 'sim.c'
    sim.write_text(SIMULATOR)
    binary = build(tmp_path, 'mission', [mission, sim, ROOT / 'main/experiment_plan.c'],
                   defines=['CONFIG_EXPERIMENT_MISSION_ENABLED=1', 'CONFIG_BENCH_MODE=0',
                            'CONFIG_EXPERIMENT_WITHOUT_TOF=0', 'CONFIG_EXPERIMENT_OBSTACLE_ABORT=0',
                            'CONFIG_NANOSLAM_ENABLED=1', 'CONFIG_NANOSLAM_EKF2_FEEDBACK=1'],
                   includes=[tmp_path, ROOT / 'main'])
    for scenario in range(4):
        out = subprocess.run([str(binary), str(scenario)], check=True, capture_output=True, text=True)
        print(out.stdout.strip())
