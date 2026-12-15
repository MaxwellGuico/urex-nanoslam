# Wall-direction heading: run sheet

Drone 8, Vicon room, clear start box (1.5 m from the walls, nose along the wall, no
blocks or boxes near it). Design: `docs/superpowers/specs/2026-12-15-wall-heading-design.md`.

The ESP corrects heading from the direction of straight walls and sends it to PX4
as yaw-only external vision. Flow keeps doing position. Two flights: **A** logging
only, **B** heading sent to EKF2.

## Before the first flight

1. **Reflash the ESP.** The ESP still has the Dec 10 `slam-to-ekf2` build
   (NanoSLAM EKF2 feedback: an EKF2 position reset at every hover). Every build
   below is made without it.
2. **PX4 parameters** (save to `qgc-params/` afterwards):

   | Parameter | Flight A | Flight B |
   |---|---|---|
   | `EKF2_EV_CTRL` | 0 | **8** (yaw only) |
   | `EKF2_EVA_NOISE` | any | 0.05 (the minimum) |
   | `EKF2_EV_DELAY` | 0 | 0 |
   | `SENS_FLOW_SCALE` | 0.88 | 0.88 |
   | `SENS_FLOW_MINHGT` | 0.0 | 0.0 |
   | `MAV_RNG_OFFSET` | 0.02 | 0.02 |

   **Known limit for flight B:** PX4 1.16 uses `EKF2_EVA_NOISE` as a *variance*
   (`ev_yaw_control.cpp`: `max(orientation_var, ev_att_noise, 0.01²)`). At its
   minimum 0.05 that is a 12.8° heading uncertainty, not our 0.5°, so EKF2 follows
   our heading slowly (estimate ~15 s; at ~0.1°/s drift ~1.5° behind). A one-line
   local PX4 patch (`sq(_params.ev_att_noise)`) makes it 2.9° (~3 s, ~0.3°).
   Flight A does not depend on this.

## Build and flash

```bash
source ~/.espressif/tools/activate_idf_v6.0.2.sh
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head-log-only   # flight A
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head            # flight B
D=build-experiments/rectangle-8x8_15-headlog        # or rectangle-8x8_15-head
idf.py -B $D -D SDKCONFIG=$D/sdkconfig -p /dev/ttyACM0 flash monitor
```

(`prepare_experiment.py --build` does not work with this activation script:
`idf.py` is a shell function there. Use the `idf.py -B` line.)

At boot the monitor shows:

```
tof: ToF sensor angle calibration on (drone 8): S0..S7 +3.66 +3.80 +3.13 +2.51 +3.53 +3.25 +1.12 +2.91 deg
head: wall-direction heading on: LOGGING ONLY (nothing sent) ...   (flight A)
head: wall-direction heading on: sending to PX4 (EKF2_EV_CTRL must be 8) ...   (flight B)
```

## Bench check (flight B build, props off, before flying B)

Hold the drone at ~0.5 m in the start box. The heading only starts in a mission's
first hover, so on the bench check that PX4 accepts the input path:

1. `listener estimator_status_flags`: `cs_opt_flow: True`, `cs_ev_pos: False`.
2. After the first hover of flight B (check the log after landing): `cs_ev_yaw`
   switched on once and stayed on while walls were visible; `vehicle_local_position`
   has **no** xy reset at that moment (xy_reset_counter unchanged).

## Flights

Start the Vicon logger first (Tracker live, `safmc_drone1` ~110 Hz, occluded 0):

```bash
~/.venvs/vicon/bin/python laptop/vicon/vicon_logger.py --datastream 172.20.10.2
python3 laptop/run_experiment.py --mode rectangle --start corner --length 5.5 --width 7.5 \
    --profile 8x8_15 --record-tof --drone-id 8 --execute
```

The run folder gets `head.csv` (10 Hz: gyro heading, correction, drift rate,
references, sending flag). In the monitor, the first hover ends with
`head: references: 2 (x, y deg); correcting`. **Two references** are expected from
the clear start box; fewer means the start box did not show two walls.

Throttle centred, as for every offboard flight.

## Scoring

```bash
python3 laptop/localisation/wall_heading.py results/experiments/<run> \
    --ulg <the flight's PX4 log> --vicon results/vicon/<log>/vicon.csv --static-object -1.73 5.03
```

- Flight A: the replay's heading error (`summary.json`, plot) is what flight B
  should achieve. Its references should match `head.csv` `ref0_deg`/`ref1_deg`
  to within ~1° (onboard psi is the integrated gyro rate, the replay uses EKF2's
  heading, so small differences are expected).
- Flight B: the same command scores the flight; heading truth is the Vicon track.

**Pass (flight B):** worst heading error ≤ 1.5°, landing closer to the takeoff spot
than flow + gyro alone (Dec 15 run 3: 86 cm).
