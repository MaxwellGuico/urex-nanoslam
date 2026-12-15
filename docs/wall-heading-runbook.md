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

   **Flight B needs the patched PX4** `px4-firmware/micoair_h743-v2_v1.16.0-urex-20261215b.px4`:
   stock 1.16 uses `EKF2_EVA_NOISE` as a variance in the yaw check (a ~13° floor at
   0.05 instead of 2.9°), so EKF2 would follow our heading ~5x slower. Flight A
   does not depend on it.

## Build and flash

```bash
source ~/.espressif/tools/activate_idf_v6.0.2.sh
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head-log-only   # flight A
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head            # flight B
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head-bench      # bench check only
D=build-experiments/rectangle-8x8_15-headlog        # or rectangle-8x8_15-head / -headbench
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

## Bench check (before flight B, props off)

Flash the bench build (`--head-bench`, below). With it the heading starts without
arming: references 3 s after boot, then the heading goes to PX4.

1. PX4 on the patched firmware (`px4-firmware/micoair_h743-v2_v1.16.0-urex-20261215b.px4`),
   `EKF2_EV_CTRL = 8`, `EKF2_EVA_NOISE = 0.05`.
2. Boot with the drone in hand at ~0.5 m in the start box, facing two walls; hold
   still 5 s. Monitor: `head: references: 2 (...); correcting`.
3. QGC MAVLink console:
   - `listener estimator_status_flags`: `cs_ev_yaw: True`, `cs_opt_flow: True`,
     `cs_ev_pos: False`.
   - `listener vehicle_local_position`: `xy_reset_counter` unchanged while EV yaw
     starts (a heading reset is fine and tiny).
4. Turn slowly by ~30° and back: `heading` follows, no jumps.
5. **Reflash a flight build afterwards** (bench mode is not for flight; arming ends it,
   but don't fly it).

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

The figure compares Vicon rigid-body yaw with PX4 attitude yaw in Vicon axes. A single offset aligns the frames during the first hover. The lower panel shows the magnitude of the shortest angular difference at paired samples. Both axes are linear within 10° and logarithmic beyond that range to keep orientation outliers visible.

The two summary scores below measure track-direction disagreement estimated from leg displacements. The figure uses the recorded orientations.

- **as flown** (`summary.json` → `odometry`): the heading the drone actually used.
- **replay**: the wall correction added on top of that heading. Meaningful only
  when nothing was corrected onboard (flight A, old flights); for flight B it is
  corrected twice and means nothing.

- Flight A: the **replay** line is what flight B should achieve. Its references
  should match `head.csv` `ref0_deg`/`ref1_deg` to within ~1° (onboard psi is the
  integrated gyro rate, the replay uses EKF2's heading). In flight A `head.csv`
  `sending` = 1 means "would send"; nothing reaches PX4.
- Flight B: the **as flown** line is the result.

**Pass (flight B):** "as flown" worst heading error ≤ 1.5° (`summary.json`
`odometry.max_heading_deg`), landing closer to the takeoff spot than flow + gyro
alone (Dec 15 run 3: 86 cm).

## Flight C: wall heading + yaw to travel

Same as flight B, but each leg is flown nose-first. In the first hover the drone
faces the takeoff heading, as before, so the references are collected the same
way. At the start of each leg it turns on the spot at 30 deg/s to face the next
corner. It moves only once it is within 2° of that direction and turning slower
than 3 deg/s. Before landing it turns back to the takeoff heading. The wall
heading skips ToF frames while the drone is yawing faster than 10 deg/s (on
every build, not only this one).

```bash
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head --yaw-to-travel   # --yaw-rate 20 to slow the turns
D=build-experiments/rectangle-8x8_15-head-yaw
idf.py -B $D -D SDKCONFIG=$D/sdkconfig -p /dev/ttyACM0 flash monitor
```

Fly with the same `run_experiment.py` line as flight B. At each corner the monitor shows
`experiment: corner N: facing the leg (+90.0 deg from the takeoff nose)`.
Score it as flight B ("as flown" line). Also check the corner turns in the
Vicon yaw panel: each one should be 90° ± 1°.
