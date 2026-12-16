/* Host tests for tm_head: when the wall heading starts, stops and starts over. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "tm_head.h"

static int s_failed;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); s_failed++; } } while (0)

static tm_head_t H;
static tm_head_input_t IN;
static double T;
static float TRUE_YAW, DRIFT_DPS; /* degrees; IN.heading follows the drifting gyro */
static bool WALLS;

/* A flat wall square to north, seen by a sensor that looks along +x when yaw is 0 */
static void wall(float body_yaw_deg, int16_t d[64], uint8_t s[64]) {
    for (int r = 0; r < 8; r++)
        for (int c = 0; c < 8; c++) {
            const float a = (22.5f - 2.8125f - c * 5.625f) / 57.29578f; /* column 0 most clockwise */
            const float b = body_yaw_deg / 57.29578f;
            /* distance along the sensor axis to the line x*cos(b) - y*sin(b) = 1.2 */
            d[r * 8 + c] = (int16_t)lrintf(1000.0f * 1.2f / (cosf(b) - tanf(a) * sinf(b)));
            s[r * 8 + c] = 5;
        }
}

static void run(double seconds, float height, float speed, float turn_dps) {
    int16_t d[64];
    uint8_t s[64];
    for (int i = 0; i < (int)(seconds * 50); i++) {
        T += 0.02;
        TRUE_YAW += turn_dps * 0.02f;
        IN.att_ms += 20;
        IN.yawspeed = (turn_dps + DRIFT_DPS) / 57.29578f;
        IN.heading = remainderf(IN.heading + IN.yawspeed * 0.02f, 6.2831853f);
        IN.height_m = height;
        IN.speed_mps = speed;
        tm_head_update(&H, T, &IN);
        if (WALLS) {
            wall(remainderf(TRUE_YAW, 90.0f), d, s);
            tm_head_frame(&H, T, d, s, 0.0f);
            tm_head_frame(&H, T, d, s, 90.0f); /* square room: the next wall looks the same */
        }
        float y;
        tm_head_yaw(&H, T, &y);
    }
}

static void begin(void) {
    tm_head_init(&H);
    memset(&IN, 0, sizeof(IN));
    IN.att_ms = 1000;
    IN.fresh = true;
    T = 10.0;
    TRUE_YAW = DRIFT_DPS = 0.0f;
    WALLS = true;
}

static float error_deg(void) {
    float y;
    if (!tm_head_yaw(&H, T, &y)) return INFINITY;
    return fabsf(remainderf(y * 57.29578f - TRUE_YAW, 360.0f));
}

int main(void) {
    float y;
    /* On the ground nothing starts; moving restarts the 5 s */
    begin();
    run(30, 0.02f, 0, 0);
    CHECK(H.state == TM_HEAD_WAIT);
    run(3, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_REFS && !tm_head_yaw(&H, T, &y));
    run(1, 0.6f, 0.5f, 0);
    CHECK(H.state == TM_HEAD_WAIT);
    run(3, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_REFS);
    run(3, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON && H.hl.wh.nref == 2);

    /* A drifting gyro is corrected, through a 90 deg turn too */
    DRIFT_DPS = 0.1f;
    run(60, 0.6f, 0.4f, 0);
    CHECK(error_deg() < 1.0f);
    CHECK(fabsf(IN.heading * 57.29578f) > 5.0f); /* PX4 ignores us in this test */
    run(3, 0.6f, 0.1f, 30);
    run(20, 0.6f, 0.4f, 0);
    CHECK(error_deg() < 1.5f);

    /* Near the floor nothing is sent; it resumes when lifted */
    run(1, 0.1f, 0, 0);
    CHECK(H.state == TM_HEAD_LOW && !tm_head_yaw(&H, T, &y));
    run(1, 0.35f, 0, 0);
    CHECK(H.state == TM_HEAD_LOW);
    run(1, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);

    /* No wall for over 2 s: nothing is sent */
    WALLS = false;
    run(3, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_NO_WALL && !tm_head_yaw(&H, T, &y));
    WALLS = true;
    run(1, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);

    /* PX4 heading far away: stop for good, until arming */
    IN.heading += 1.0f;
    run(1, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_CONFLICT && !tm_head_yaw(&H, T, &y));
    run(10, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_CONFLICT);
    IN.armed = true;
    run(1, 0.02f, 0, 0);
    CHECK(H.state == TM_HEAD_WAIT);

    /* A gap in the attitude, or a PX4 restart, starts over */
    begin();
    run(7, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);
    IN.att_ms += 400; /* short and not turning: carries on */
    run(0.04, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);
    run(0.5, 0.6f, 0, 30);
    IN.att_ms += 400;
    run(0.02, 0.6f, 0, 30);
    CHECK(!tm_head_yaw(&H, T, &y) && H.state != TM_HEAD_ON);
    run(7, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);
    IN.att_ms += 1500;
    run(0.02, 0.6f, 0, 0);
    CHECK(H.state != TM_HEAD_ON);
    run(7, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_ON);
    IN.att_ms = 500;
    run(0.02, 0.6f, 0, 0);
    CHECK(H.state != TM_HEAD_ON);

    /* Old data, or no walls at all: never starts */
    begin();
    IN.fresh = false;
    run(20, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_WAIT);
    begin();
    WALLS = false;
    run(20, 0.6f, 0, 0);
    CHECK(H.state == TM_HEAD_WAIT || H.state == TM_HEAD_REFS);

    printf(s_failed ? "%d checks failed\n" : "all head tests passed\n", s_failed);
    return s_failed != 0;
}
