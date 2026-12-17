#pragma once
#include <stdbool.h>
#include <stdint.h>
typedef struct { float x, y; } experiment_xy_t;
/* Mode 4 (localisation test): laps of mode 3's centred square, hovering at
 * every corner. Mode 5: the same rectangle with takeoff at its back-left
 * corner (forward length, right width, back, home), so a start box near a
 * wall can be used. The lap count comes with each mission (CMD_EXPERIMENT byte 23,
 * 1..EXPERIMENT_SQUARE_LAPS_MAX); a command without it flies the default. */
#define EXPERIMENT_SQUARE_LAPS 4
#define EXPERIMENT_SQUARE_LAPS_MAX 10
void experiment_set_square_laps(unsigned laps);   /* 0 = default */
unsigned experiment_square_laps(void);
/* Home + N length + E width + S length + W width back to home. */
experiment_xy_t experiment_corner(unsigned corner, float length, float width);
/* Waypoints of a mission, x forward / y right of the nose at takeoff. Waypoint 0 is
 * takeoff; the last one is where the vehicle lands. mode is
 * EXPERIMENT_TAKEOFF_LAND (1), EXPERIMENT_RECTANGLE (2, takeoff at a corner)
 * EXPERIMENT_RECTANGLE_CENTRED (3, takeoff mid bottom edge), square laps
 * (4, centred), corner laps (5, takeoff at the back-left corner) or go-to
 * (6: one waypoint at length forward, width right, landing there). */
unsigned experiment_waypoint_count(uint8_t mode);
experiment_xy_t experiment_waypoint(uint8_t mode, unsigned index, float length, float width);
/* Rotate a takeoff-frame offset (x forward, y right of the nose at takeoff)
 * into PX4 local NED (x north, y east). heading is PX4's yaw at takeoff,
 * clockwise from north. Without a compass PX4's north is arbitrary, so the
 * mission is laid out relative to the nose: place the drone square to the
 * room and the rectangle is square to the room. */
experiment_xy_t experiment_rotate(experiment_xy_t body, float heading);
/* Direction of the leg into waypoint index (from index-1), rad clockwise from the
 * nose at takeoff, in (-pi, pi]. Returns false for index 0 or a zero-length leg. */
bool experiment_leg_yaw(uint8_t mode, unsigned index, float length, float width, float *yaw);
bool experiment_settled(float distance, float speed, float tolerance);
experiment_xy_t experiment_step(experiment_xy_t current, experiment_xy_t goal,
                                float speed, float dt);
