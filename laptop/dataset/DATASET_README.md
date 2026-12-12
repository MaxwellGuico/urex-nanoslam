# Drone 8 indoor flight dataset (ToF ring + PX4 + SLAM + localisation + Vicon)

Every flight on drone 8 that finished and landed back near its takeoff point,
from the first flights on 2026-11-07 to the Vicon-room flights on 2026-12-10.
Each flight is one folder in `runs/`. `runs_index.csv` lists them all.

**Drone:** PX4 v1.15 on a MICOAIR H743, optical flow and a downward rangefinder,
no compass, no GPS. An ESP32-S3 carries a ring of 8 VL53L5CX ToF sensors
(8x8 zones at 15 Hz, or 4x4 at 30 Hz). Flights are autonomous offboard
missions at about 0.5 m altitude.

**Counted as successful:** the mission reached DONE on its own, or the pilot or
host only stepped in during the final landing, and the drone touched down
within about 0.7 m of where it took off. Aborted flights, crashes and mid-flight
pilot takeovers are left out.

## Folder layout

```
runs_index.csv                 one row per flight: mode, size, landing error, which data exists
common/
  maps/                        room_measured.json (Dec 8 room, tape), viconroom_measured.json (Dec 10 room)
  tof_geometry/                tof_geometry.json: sensor yaw, position on the ring, zone angles
  px4_params/                  PX4 parameter files (QGC export)
  tof_bench_calibration/       flat board at 0.5/1/1.5 m, all 8 sensors (2026-12-10)
runs/NN_<date>_<run>/
  start_pose.png               start point, nose direction at takeoff, landing point, flight path
  start_pose.json              the same numbers, in each frame the run has (see below)
  experiment/                  laptop recording of the flight
    run.json                   mission settings (mode, size, altitude, speed, ToF profile)
    summary.json               packet counts, per-sensor rates, outcome
    events.jsonl               mission phase changes (host clock)
    telemetry.csv              ~80 Hz drone state: PX4 position/attitude/rates, phase, battery
    tof.csv                    one row per sensor frame: 64 (or 16) zone distances + status
    packets.jsonl              raw UDP packets (base64), for exact replay
  px4/*.ulg                    PX4 flight log (where we have it)
  slam_map/                    onboard NanoSLAM result (where mapped)
    map/ map-raw/              occupancy grid (map.pgm + map.yaml, occupancy.npz); map-raw = before optimisation
    trajectory.csv             SLAM poses, raw and optimised
    slam_result.npz            scan points, free-space rays, poses
    map_overview.png           PX4 poses vs SLAM poses, free-space rule A vs D
  localisation/                onboard MCL capture (Dec 8 localisation flights)
    records.csv, scans.npz     per-scan MCL pose, odometry, accept/reject; scans used
    landing.json               tape-measured landing point (ground truth)
    replay-*/                  offline replays of the same flight through NDT/ICP/MCL/AMCL
  vicon/                       motion capture (Dec 10 flights)
    vicon.csv                  120 Hz poses of every Vicon object, laptop clock
```

## Coordinate frames

| Frame | Axes | Where |
|---|---|---|
| PX4 local | north = `ned_x`, east = `ned_y`, down = `ned_z` (m); heading clockwise from north | telemetry.csv, PX4 log |
| SLAM map | ENU: x = east, y = north, yaw counter-clockwise from east | slam_map/ |
| Room map (Dec 8) | x = forward, y = right from the room's reference box | common/maps/room_measured.json, localisation/ |
| Vicon | Vicon global, z up, metres | vicon/ |

- **No compass.** PX4's "north" is simply whichever way the nose pointed when EKF2
  started, so it differs from flight to flight. This is why each run records its
  takeoff heading: rotating each flight by its heading puts all flights from one
  session in the same nose-forward frame.
- From 2026-11-13 the mission path is laid out from the nose. The first leg goes
  straight ahead.
- Dec 8 localisation flights (runs 12-16 that day) switch EKF2 onto the room map
  during the first hover. Their telemetry jumps by about 1.7 m at that moment. For
  these flights, `start_pose.json` gives the start in the map frame.
- SLAM maps share the PX4 frame. The takeoff point is the origin, so the map
  overlays the telemetry path directly (see `start_pose.png`).

## start_pose.json

```
frames.px4_local.start     north_m, east_m, heading_deg (cw from PX4 north), yaw_enu_deg
frames.px4_local.landing   EKF2 landing point; landing_error_m (EKF2, excludes flow drift)
frames.room_map            Dec 8 localisation flights: start box pose and tape-measured landing
frames.vicon               Dec 10: start/landing from Vicon; yaw = PX4 heading rotated into Vicon
                           by fitting the flight path (px4_to_vicon); the Vicon object's own
                           orientation was unreliable that day (marker swaps)
landing_error_m            best available: Vicon > tape > EKF2 (landing_error_source)
```

## Clocks

- `host_receive_ns` columns use the laptop's Unix clock. This includes
  `vicon.csv`, which was logged on the same laptop. Telemetry, ToF and Vicon
  therefore line up directly, apart from Wi-Fi delay of tens of ms.
- `px4_*_boot_ms` / `frame_reference_px4_us` are PX4 boot time, the same clock as
  the `.ulg` timestamps.
- Matching PX4 to anything else needs a drift fit: PX4 on this board runs about
  +2500 ppm fast.
- `vicon/sync.json`, where present, gives `laptop_unix_s` as a function of
  `px4_boot_s`.

## Things to know

- **Nov 7 runs before 21:43:** IMU1 caused slow yaw drift (0.3-0.5 °/s), so those
  maps are warped. IMU1 was disabled from Nov 7 run 10 on.
- **Heading drift after that:** EKF2 heading still drifts about 0.1 °/s. The ToF
  ring heats the IMU, and there is no compass.
- **ToF zone readings:** each zone's distance is depth along the sensor axis, not
  beam length. Place a point at `(d, d*tan(zone_angle))` in the sensor frame.
- **Old maps use a different projection:** maps built before 2026-12-10 used the
  radial (cos/sin) model, which bends straight walls slightly.
- **ToF status codes:** -2 means no target within 2.5 m. That beam can clear free
  space up to 2.5 m.
- **Vicon object names:** in Vicon, drone 8 is `safmc_drone1`. Session
  20261210-160418 (the manual flight) has no `safmc_drone1`; there `safmc_drone2`
  tracked the drone.
- **Dec 10 manual flight:** drone telemetry was not recorded. Use the PX4 log plus
  Vicon.
- **Nov 7 run 9:** the PX4 log is truncated after 12 s.

Rebuild: `~/.venvs/vicon/bin/python laptop/dataset/build_flight_dataset.py --out results/dataset/<name>`.
