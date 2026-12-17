#pragma once
/* PX4 parameters that decide what a flight test measures, read from PX4 over
 * MAVLink (PARAM_REQUEST_READ / PARAM_VALUE) so a mission is refused when they
 * are not what the test needs. Block 3 of the 17 Dec map-accuracy experiment
 * flew 9 "MCL" flights with EKF2_EV_CTRL 0: the map fixes were sent and PX4
 * ignored them. Pure C (no ESP-IDF), host-tested in laptop/tests. */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { PX4P_EV_CTRL, PX4P_EVA_NOISE, PX4P_FLOW_SCALE, PX4P_COUNT };

typedef struct {
    float value[PX4P_COUNT];      /* INT32 parameters converted to float */
    uint32_t rx_ms[PX4P_COUNT];   /* ESP time of the last PARAM_VALUE */
    bool have[PX4P_COUNT];
} px4_params_t;

/* What a mission needs; sent by the laptop with the mission command. */
typedef struct {
    int8_t ev_ctrl;        /* EKF2_EV_CTRL, exact */
    float eva_noise;       /* EKF2_EVA_NOISE (rad); NaN = not checked */
    float flow_scale;      /* SENS_FLOW_SCALE; NaN = not checked */
} px4_params_expect_t;

/* Tolerance for float parameters (QGC shows EVA_NOISE in degrees, 2 decimals). */
#define PX4P_FLOAT_TOL 0.005f

const char *px4_param_name(int index);

/* Store a PARAM_VALUE if it is one of ours. id: 16 chars, not always
 * NUL-terminated. type: MAV_PARAM_TYPE (6 = INT32, sent bytewise by PX4;
 * 9 = REAL32). Returns the index, or -1 for another parameter. */
int px4_params_update(px4_params_t *p, const char id[16], float raw, uint8_t type, uint32_t now_ms);

/* All parameters received at or after since_ms. */
bool px4_params_fresh_since(const px4_params_t *p, uint32_t since_ms);

/* 0 = as expected; 1 = a parameter differs (why: one line naming it). */
int px4_params_check(const px4_params_t *p, px4_params_expect_t want, char *why, size_t n);
