#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "vfh.h"

/* ---------------------------------------------------------------------------
 * FreeRTOS placement
 * --------------------------------------------------------------------------- */
#define WIFI_TASK_CORE      0
#define WIFI_TASK_PRIORITY  2
#define WIFI_TASK_STACK     12288

/* Packet type bytes */
#define WIFI_PKT_TELEM       0x01
#define WIFI_PKT_HEAD        0x48   /* wall-direction heading state (head_task.h) */
#define WIFI_PKT_CMD         0x02
#define WIFI_PKT_TOF_RECORD  0x05
#define WIFI_PKT_TOF_DEBUG   0x03   /* debug: one raw ring-sensor 8×8 frame */

/* Separate UDP port for ToF debug stream so it doesn't conflict with comms.py */
#define WIFI_TOF_DEBUG_PORT  5007

/* Pixels per sensor frame (8×8 grid) — duplicated here to avoid pulling in tof_task.h */
#define WIFI_TOF_DEBUG_PIXELS  64

/* Command port (drone listens for laptop commands on this UDP port) */
#define WIFI_CMD_PORT        5006
#define WIFI_MAX_FOUND_TAGS  12

/* ---------------------------------------------------------------------------
 * Telemetry packet — sent at 10 Hz over UDP to laptop.
 * Packed so sizeof() gives the exact wire size.
 * --------------------------------------------------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;                      /* WIFI_PKT_TELEM                   */
    uint8_t  drone_id;                      /* CONFIG_DRONE_ID                  */

    float    ned_x;                         /* NED north (m)                    */
    float    ned_y;                         /* NED east  (m)                    */
    float    heading_rad;                   /* NED CW positive (rad)            */

    uint8_t  nav_state;                     /* nav_state_t cast to uint8_t      */
    int8_t   tag_id;                        /* last AprilTag ID, −1 if none     */
    float    tag_dist_m;                    /* horizontal dist to tag (m)       */

    uint8_t  vfh_blocked[VFH_BINS];         /* 1 = blocked, 0 = free            */
    uint8_t  is_stuck;                      /* 1 = STUCK or RETREATING          */

    uint16_t reloc_age_s;                   /* seconds since last nav-tag fix   */

    /* Appended extension. Keep legacy fields above in their original order. */
    uint16_t px4_hb_age_ms;
    uint16_t px4_pos_age_ms;
    uint16_t px4_att_age_ms;
    uint8_t  px4_link_ok;
    uint8_t  px4_armed;
    uint8_t  px4_custom_main_mode;

    float    ned_z;                         /* NED down (m), odom frame          */
    float    ned_vx;                        /* NED north velocity (m/s)          */
    float    ned_vy;                        /* NED east velocity (m/s)           */
    float    ned_vz;                        /* NED down velocity (m/s)            */

    /* Appended extension 2: full PX4 attitude for logging (raw PX4 values). */
    float    q_w, q_x, q_y, q_z;            /* attitude quaternion (body FRD -> NED) */
    float    roll_rate, pitch_rate, yaw_rate; /* body rates (rad/s)               */
    float    roll_rad, pitch_rad;           /* from ATTITUDE                      */
    uint32_t px4_pos_boot_ms;               /* PX4 time_boot_ms of position sample */
    uint32_t px4_att_boot_ms;               /* PX4 time_boot_ms of attitude sample */
    uint8_t  q_from_px4;                    /* 1 = ATTITUDE_QUATERNION, 0 = from euler */
    /* Versioned, additive experiment timing extension; total 165 bytes. */
    uint64_t esp_send_us;
    int64_t clock_offset_us;
    uint32_t sync_rtt_us, sync_age_us;
    uint16_t sync_samples;
    uint8_t sync_locked, experiment_phase;
    uint32_t mission_id;
    uint8_t corner, tof_side, tof_hz, passive;
    uint32_t boot_id;
    /* Appended extension 3 (166 bytes): ToF integration time, 0 = ToF off */
    uint8_t tof_integration_ms;
    /* Appended extension 4 (168 bytes): PX4 battery voltage, mV; 0 = unknown or older than 5 s */
    uint16_t battery_mv;
    /* Appended extension 5 (180 bytes): PX4 parameters that decide what a test
     * measures (px4_params.h), re-read every 2 s, and what this build sends EKF2. */
    int8_t   px4_ev_ctrl;                   /* EKF2_EV_CTRL; -1 = not read yet     */
    float    px4_eva_noise;                 /* EKF2_EVA_NOISE (rad); NaN = not read */
    float    px4_flow_scale;                /* SENS_FLOW_SCALE; NaN = not read      */
    uint16_t px4_params_age_ms;             /* oldest of the three; 65535 = not all read */
    uint8_t  build_vision;                  /* 0 none, 1 position + yaw (loc), 2 yaw only (wall heading) */
} wifi_telem_pkt_t;

/* 88-byte native frame header, then side*side int16 distances and uint8 statuses.
 * Readiness and readout boundaries are logged, not optical exposure.
 * flags bit0=sync locked, bit1=previous-not-ready bound valid,
 * bit2=sensor frame counter changed between ready check and result readout. */
typedef struct __attribute__((packed)) {
    uint8_t pkt_type, version, drone_id, sensor, rows, cols, hz, flags;
    uint32_t boot_id, sequence, queue_drops;
    uint64_t ready_before_us, ready_after_us, read_start_us, read_end_us;
    uint64_t previous_not_ready_us, send_us;
    int64_t clock_offset_us;
    uint32_t sync_rtt_us, sync_age_us;
    uint16_t transfer_bytes;
    uint8_t streamcount, sync_samples;
} wifi_tof_record_header_t;

/* ---------------------------------------------------------------------------
 * Command packet — received from laptop over UDP.
 * --------------------------------------------------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;                      /* WIFI_PKT_CMD                     */
    uint8_t  cmd_type;                      /* CMD_GOTO / CMD_LAND / CMD_HOLD   */
    float    goal_x;                        /* NED north (m)                    */
    float    goal_y;                        /* NED east  (m)                    */
    int8_t   found_tag_ids[WIFI_MAX_FOUND_TAGS]; /* −1 = unused slot           */
} wifi_cmd_pkt_t;

#define CMD_GOTO          0x01
#define CMD_LAND          0x02
#define CMD_HOLD          0x03
#define CMD_SET_NAV_TAGS  0x04
#define CMD_START         0x05   /* arm and take off */
#define CMD_SET_PEERS     0x06   /* update nearby drone positions */
/* 0x07: CMD_EXPERIMENT (experiment_task.h) */
#define CMD_LOC_UPLOAD    0x08   /* re-send the last localisation log (loc_task.h) */

/* ---------------------------------------------------------------------------
 * Navigation-tag position packet — received from laptop over UDP.
 * Tells the drone where known AprilTags are in the map frame so it can
 * correct its odometry when it detects them.
 * --------------------------------------------------------------------------- */
#define WIFI_MAX_NAV_TAGS   16

typedef struct __attribute__((packed)) {
    int8_t   id;
    float    odom_x;    /* NED north in drone odom frame (m) = map_x − start_x */
    float    odom_y;    /* NED east  in drone odom frame (m) = map_y − start_y */
} wifi_nav_tag_entry_t;

typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;      /* WIFI_PKT_CMD                                         */
    uint8_t  cmd_type;      /* CMD_SET_NAV_TAGS                                     */
    uint8_t  tag_count;     /* number of valid entries (≤ WIFI_MAX_NAV_TAGS)        */
    float    start_map_x;   /* this drone's start position in map frame (NED north) */
    float    start_map_y;   /* this drone's start position in map frame (NED east)  */
    wifi_nav_tag_entry_t tags[WIFI_MAX_NAV_TAGS];
} wifi_nav_tags_pkt_t;

/* ---------------------------------------------------------------------------
 * Peer drone positions — received from laptop, used for inter-drone avoidance.
 * Positions are in map frame; nav_task converts to odom for VFH injection.
 * --------------------------------------------------------------------------- */
#define WIFI_MAX_PEERS  7

typedef struct {
    float map_x;    /* NED north in map frame (m) */
    float map_y;    /* NED east  in map frame (m) */
} wifi_peer_t;

typedef struct {
    wifi_peer_t peers[WIFI_MAX_PEERS];
    uint8_t     count;
    uint32_t    update_ms;  /* esp_timer ms when last CMD_SET_PEERS arrived */
} wifi_peer_list_t;

/* Thread-safe snapshot of current peer positions. */
wifi_peer_list_t wifi_get_peers(void);

/* ---------------------------------------------------------------------------
 * ToF debug packet — each sensor sent at 10 Hz to WIFI_TOF_DEBUG_PORT.
 * The original 199-byte prefix is preserved for existing laptop readers.
 * The appended sender uptime lets viewers age an already-old source frame.
 * --------------------------------------------------------------------------- */
typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;                              /* WIFI_PKT_TOF_DEBUG           */
    uint8_t  sensor_idx;                            /* ring / mux index 0..7        */
    uint8_t  sensor_ok;                             /* 1 if sensor initialised      */
    uint32_t timestamp_ms;                          /* frame timestamp from sensor  */
    uint16_t distance_mm[WIFI_TOF_DEBUG_PIXELS];    /* raw distances, 0 = invalid   */
    uint8_t  target_status[WIFI_TOF_DEBUG_PIXELS];  /* 5 = valid, 9 = valid-weak    */
    uint32_t sent_ms;                               /* sender uptime at snapshot    */
} wifi_tof_debug_pkt_t;

/* ---------------------------------------------------------------------------
 * Lifecycle
 * --------------------------------------------------------------------------- */

/* Initialise WiFi station and start background connection/reconnect.
 * Returns without waiting for an IP so sensing and localization can start. */
/* Wall-direction heading state, 10 Hz on the telemetry port (CONFIG_HEAD_ENABLED);
 * laptop/experiment_protocol.py parse_head(). */
typedef struct __attribute__((packed)) {
    uint8_t  pkt_type;          /* WIFI_PKT_HEAD */
    uint8_t  drone_id;
    uint32_t boot_id;
    uint64_t esp_us;
    float    psi_deg, corr_deg, rate_dps, ref0_deg, ref1_deg;
    uint8_t  nref, sending;
    uint32_t matched, seen;
} wifi_head_pkt_t;
_Static_assert(sizeof(wifi_head_pkt_t) == 44, "laptop parse_head expects 44 bytes");

void wifi_task_init(void);

/* FreeRTOS task entry — pin to Core 0, Priority 2.
 *   xTaskCreatePinnedToCore(wifi_task, "wifi", WIFI_TASK_STACK,
 *                           NULL, WIFI_TASK_PRIORITY, NULL, WIFI_TASK_CORE); */
void wifi_task(void *arg);

/* Returns true once the laptop has sent CMD_LAND. */
bool wifi_land_requested(void);

/* Pause telemetry and ToF-record streaming (commands are still received), so
 * a burst such as the NanoSLAM upload gets the whole Wi-Fi link. ToF records
 * queued while paused are discarded rather than sent late. */
void wifi_set_streaming_paused(bool paused);
bool wifi_streaming_paused(void);

/* Clear the land-request flag (call after acting on it). */
void wifi_clear_land_request(void);

/* Returns true once the laptop has sent CMD_START. */
bool wifi_start_requested(void);

/* Clear the start-request flag (call after acting on it). */
void wifi_clear_start_request(void);

/* Returns true while the WiFi link is up (IP obtained, not disconnected). */
bool wifi_is_connected(void);
