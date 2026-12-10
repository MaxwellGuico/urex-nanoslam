#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "clock_sync.h"

// ---------------------------------------------------------------------------
// Configuration — adjust to your hardware
// ---------------------------------------------------------------------------
#define MAV_UART_PORT       UART_NUM_1
#define MAV_TX_PIN          5
#define MAV_RX_PIN          4
#define MAV_BAUD_RATE       921600

// MAVLink identity for this companion computer
#define OBC_SYSID           1           // Same vehicle system as PX4
#define OBC_COMPID          190         // MAV_COMP_ID_ONBOARD_COMPUTER

// PX4 target
#define PX4_SYSID           1
#define PX4_COMPID          1

// PX4 custom main mode — used to verify mode switches via drone_state_t
#define PX4_MAIN_MODE_OFFBOARD  6
#define PX4_MAIN_MODE_AUTO      4
#define PX4_SUB_MODE_AUTO_LAND  6   // with PX4_MAIN_MODE_AUTO

// FreeRTOS placement — Core 0, highest priority to meet 20Hz hard deadline
#define MAV_TASK_CORE       0
#define MAV_TASK_PRIORITY   5
#define MAV_TASK_STACK      6144

// ---------------------------------------------------------------------------
// Telemetry readback — written by mavlink_task, read by mission_task
// ---------------------------------------------------------------------------
typedef struct {
    // Position in NED frame, metres (from LOCAL_POSITION_NED)
    float x, y, z;

    // Jump-free position for SLAM: x/y with PX4 estimator position resets
    // removed (accumulated in slam_off_*). Use x/y for navigation setpoints,
    // slam_x/y for mapping.
    float slam_x, slam_y;
    float slam_off_x, slam_off_y;
    uint16_t pos_resets;
    // SLAM corrections pushed into EKF2 and removed from slam_x/y again
    // (ekf2_feedback.h); not counted in pos_resets.
    uint16_t slam_resets_applied;

    // Velocity in NED frame, m/s (from LOCAL_POSITION_NED)
    float vx, vy, vz;

    // Heading: radians, 0 = North, clockwise positive (from ATTITUDE)
    float heading;

    // Full attitude (raw PX4 values, for logging).
    float roll, pitch;                       // rad (ATTITUDE)
    float rollspeed, pitchspeed, yawspeed;   // body rates, rad/s (ATTITUDE / ATTITUDE_QUATERNION)
    float q[4];                              // w, x, y, z (ATTITUDE_QUATERNION, else built from ATTITUDE)
    uint8_t q_from_px4;                      // 1 = q came from ATTITUDE_QUATERNION, 0 = from ATTITUDE euler
    uint32_t pos_boot_ms;                    // PX4 time_boot_ms of the last LOCAL_POSITION_NED
    uint32_t att_boot_ms;                    // PX4 time_boot_ms of the last attitude message
    uint32_t last_q_ms;                      // ESP time of the last ATTITUDE_QUATERNION

    // Derived ENU-Z for altitude controller convenience (= -z)
    float enu_z;

    // PX4 arm + mode status (from HEARTBEAT)
    bool  armed;
    uint8_t custom_main_mode;   // 6 = offboard
    uint8_t custom_sub_mode;

    // Timestamp of last successful parse, ms since boot
    uint32_t last_pos_ms;
    uint32_t last_att_ms;
    uint32_t last_hb_ms;
} drone_state_t;

// ---------------------------------------------------------------------------
// Init & task entry
// ---------------------------------------------------------------------------

// Call once before starting the task
void mavlink_task_init(void);

// FreeRTOS task — pin to Core 0 at Priority 5
// Usage: xTaskCreatePinnedToCore(mavlink_task, "mav", MAV_TASK_STACK,
//                                NULL, MAV_TASK_PRIORITY, NULL, MAV_TASK_CORE);
void mavlink_task(void *arg);

// ---------------------------------------------------------------------------
// Setpoint API  (call from mission_task — thread-safe via mutex)
// ---------------------------------------------------------------------------

// Velocity mode: vx/vy/vz in NED m/s, yaw_rate in rad/s
// Unused position fields are sent as NaN automatically.
void mavlink_set_velocity_ned(float vx, float vy, float vz, float yaw_rate);

// Mixed mode: XY velocity (m/s NED) + Z position (NED metres, negative = above ground)
// + yaw position (NED radians, 0 = North, CW positive).
// PX4 holds altitude and yaw via its own controllers; XY velocity controller
// moves horizontally. Ideal for navigation at a fixed cruise altitude.
void mavlink_set_velocity_xy_position_z(float vx, float vy, float z, float yaw);

// Position hold: x/y/z in NED metres, yaw in radians (0 = North, CW+)
// Unused velocity fields are sent as NaN automatically.
void mavlink_set_position_ned(float x, float y, float z, float yaw);

// Stop all motion — switches to position hold at current location.
// Safe to call at any time; mavlink_task will use last known position.
void mavlink_set_hold(void);

// ---------------------------------------------------------------------------
// Command API
// ---------------------------------------------------------------------------

// Arm or disarm. Does NOT set offboard mode — call mavlink_set_offboard_mode()
// first when arming, or the drone will just idle in the current mode.
void mavlink_arm(bool arm);

// Switch PX4 to OFFBOARD mode via MAV_CMD_DO_SET_MODE.
// Precondition: setpoints must already be streaming (they are, once the task runs).
void mavlink_set_offboard_mode(void);

// Send MAV_CMD_NAV_LAND. PX4 will descend and disarm automatically.
void mavlink_send_land_command(void);

// ---------------------------------------------------------------------------
// Telemetry readback
// ---------------------------------------------------------------------------

// Thread-safe snapshot — safe to call from any task.
drone_state_t mavlink_get_state(void);

// Convenience: true if we have received position data recently (< 500ms)
bool mavlink_position_valid(void);


clock_sync_status_t mavlink_clock_status(void);

// ---------------------------------------------------------------------------
// SLAM -> EKF2 position reset (ekf2_feedback.h)
// ---------------------------------------------------------------------------
typedef enum {
    POS_RESET_IDLE = 0,
    POS_RESET_SENDING,   // burst in progress, waiting for PX4's step
    POS_RESET_APPLIED,   // PX4 stepped by the requested amount
    POS_RESET_FAILED,    // no matching step (EKF2_EV_CTRL off, link loss, ...)
} mavlink_pos_reset_state_t;

// Ask PX4 to move its horizontal position by (dx, dy) metres NED with a short
// ODOMETRY burst. The step is removed from slam_x/y when it arrives. Returns
// false while a previous request is still in progress. Thread-safe.
bool mavlink_request_position_reset(float dx, float dy);
mavlink_pos_reset_state_t mavlink_position_reset_state(void);
