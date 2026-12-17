#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "px4_params.h"
/* Command 0x07 on existing command port, no extra UDP ports. */
#define CMD_EXPERIMENT 0x07
#define EXPERIMENT_TAKEOFF_LAND 1
#define EXPERIMENT_RECTANGLE 2
/* Rectangle whose takeoff point is the middle of its bottom (south) edge,
 * flown clockwise: W to the SW corner, N, E, S, then W back to takeoff. */
#define EXPERIMENT_RECTANGLE_CENTRED 3
#define EXPERIMENT_SQUARE_LAPS_MODE 4
#define EXPERIMENT_CORNER_LAPS_MODE 5   /* mode 4's laps, taking off at the back-left corner */
#define EXPERIMENT_IS_LAPS(mode) ((mode)==EXPERIMENT_SQUARE_LAPS_MODE || (mode)==EXPERIMENT_CORNER_LAPS_MODE)
/* Go to one point and land there: length = metres forward, width = metres right
 * of the start box (either may be negative). With localisation the frame is the
 * map's start-box pose once EKF2 is in the map frame, else PX4's takeoff pose. */
#define EXPERIMENT_GOTO_MODE 6
/* Modes whose first hover is held for the localisation in-air init */
#define EXPERIMENT_LONG_FIRST_HOVER(mode) (EXPERIMENT_IS_LAPS(mode) || (mode)==EXPERIMENT_GOTO_MODE)
/* Go-to: hover held at the target before landing (time to read it on video) */
#define EXPERIMENT_GOTO_TARGET_HOVER_MS 5000
/* Phase is included in telemetry, and every phase transition is recorded by host. */
typedef enum {
    EXP_IDLE, EXP_PRESTREAM, EXP_OFFBOARD, EXP_ARM, EXP_TAKEOFF,
    EXP_DWELL, EXP_LEG, EXP_LAND, EXP_DONE, EXP_ABORT, EXP_REJECTED,
    EXP_PILOT_TAKEOVER
} experiment_phase_t;
typedef struct {
    uint32_t id; uint8_t mode; float width, length, altitude, speed;
    uint8_t laps;                  /* mode 4; 0 = default */
    /* PX4 parameters the test needs (px4_params.h), from the laptop's 33-byte
     * command. Read fresh from PX4 before arming; a mismatch rejects the
     * mission. false = older laptop script: no check. */
    bool check_params;
    px4_params_expect_t expect;
} experiment_request_t;
/* Time PX4 has to answer the parameter re-read before a mission is refused */
#define EXPERIMENT_PARAM_WAIT_MS 3000
typedef struct {
    uint32_t id; uint8_t phase, corner;
    uint32_t settled_ms;    /* EXP_DWELL: how long the hover has been stable (0 = not yet) */
} experiment_status_t;
/* Localisation tests (modes 4-6): the first hover is held this long once stable,
 * so loc_task can stack settled scans for its in-air init (loc_init.h). */
#define EXPERIMENT_LOC_FIRST_HOVER_MS 6000
void experiment_init(void);
bool experiment_submit(const experiment_request_t *request);
void experiment_task(void *arg);
bool experiment_controls_enabled(void);
experiment_status_t experiment_status(void);
