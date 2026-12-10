# Map accuracy, odom calibration, map format

Discussion notes, 2026-12-09 (drone 8, branch `localisation`). Diagrams of every experiment:
https://claude.ai/artifact/UswHwnct4rGqbKW58BKbYD

## Summary

- Localisation (MCL) is only as good as the map, and the map is only as good as the odometry and ToF scans used to build it.
- Error sources, biggest first: **IMU heading drift** (~0.1 °/s), then **optical flow** (scale, rotation, offsets, delay), then **ToF ring geometry** (still uncalibrated).
- Plan: calibrate on the bench (tests 1–7), confirm with one check flight (test 8), then feed SLAM back into EKF2 using **two streams** (raw odometry in, corrected pose out).
- Map sharing: mapper drones run ICP + pose-graph SLAM, build an **MCL likelihood grid on the ESP** after landing, and broadcast it peer to peer to the landers, which localise with MCL.

## 1. What limits map accuracy

| Source | Evidence | Effect |
|---|---|---|
| IMU heading (yaw gyro bias) | −28° in a 4-min flight on 2026-12-08 (~0.1 °/s). Compass off (`EKF2_MAG_TYPE=5`) and `TC_G_ENABLE=0`, so PX4 cannot learn the bias | 1° heading error moves a wall at 2 m by ~3.5 cm |
| Optical flow | Flow drift +0.08 → +0.21 m east over 4 laps; `EKF2_OF_POS_*`, `EKF2_RNG_POS_*`, `EKF2_IMU_POS_*` all 0; `EKF2_OF_DELAY=20` never measured | Error grows with distance flown; offset errors hit at every corner |
| ToF ring | `config/experiments/tof_geometry.json` is `"calibrated": false`; open −1 to −3° map tilt | cm-level wall offsets, small map rotation |

## 2. Findings from the Dec 8 / Nov 13 PX4 logs

Logs: `~/Documents/QGroundControl/Logs/Dec08/log_44..57`, `Nov13/log_16`.

| Question | Finding |
|---|---|
| Hover throttle | 13.6–15.9 % thrust (`MPC_THR_HOVER 0.13`); ~27 % at the ESC because of `DSHOT_MIN 0.15`. Not 50–60 %: the drone is heavily overpowered. `THR_MDL_FAC=0` (try 0.3–0.5) |
| Height | EKF2 height = downward range sensor (`EKF2_HGT_REF=2`). Height vs setpoint within 2–4 cm (95th percentile); range 0.48–0.54 m at the 0.52 m target. Visible bobbing beyond ±3 cm means the range sensor is being fooled (floor surface, objects) |
| Path drift | In PX4's own frame, cross-track error is only 3–6 cm along every leg. The ~18 cm along-track lag is the 25 cm setpoint lead in `main/experiment_task.c:244`, by design |
| "Drifts off, then comes back" | PX4's estimate is wrong, not the controller. Localisation flights: EV innovations median 4 cm, p95 16–18 cm, max 31 cm. Flow lets the estimate wander, then a map fix pulls it back and the drone follows. Mapping flights: likely transient flow errors while speeding up and slowing down (tests 5 and 6) plus climb drift |
| Flow scale parameter | This PX4 1.15 build has no `SENS_FLOW_SCALE`. A scale error has to be fixed in the flow module or a newer PX4 |

## 3. Calibration experiments

Order: tests 1–3 in one turntable session, 4–6 in one trolley session, then 7, then 8.

| # | Test | Sensor | Where | Gives |
|---|---|---|---|---|
| 1 | ToF turntable | ToF ring | Bench | Per-sensor range offset, range scale, yaw offset |
| 2 | Timing spin | ToF + PX4 clock | Bench | ToF timestamp lag τ |
| 3 | Cover window | ToF ring | Bench | Crosstalk correction (only if there is a window) |
| 4 | Trolley line | Optical flow | Bench | Flow scale and rotation |
| 5 | Yaw on the spot | Optical flow | Bench | Sensor offset, gyro compensation error |
| 6 | Rocking | Optical flow | Bench | Flow delay (`EKF2_OF_DELAY`) |
| 7 | IMU heat | PX4 IMU | Bench | Whether heat causes the heading drift |
| 8 | Check flight | All | Flight, EV off | End-to-end check after 1–7 |

### Test 1: ToF turntable
- Drone on a lazy susan at hover height (~0.5 m), protractor marks every 45°. Board fixed at a measured distance from the drone centre.
- At 0.5, 1, 1.5, 2 and 2.5 m (optional 3 m): turn through the 8 marks, ~3 s each, so each sensor faces the board. At 1 m add ±10° stops (zone order and field of view).
- Why these distances: even 0.5 m spacing for the offset/scale fit; 1.5–2.5 m is where most room walls are and where range error grows. 2.5 m is the firmware cutoff (`SCAN_MAX_VALID_MM`), so the capture logs raw distances, not the filtered scan. The optional 3 m stop shows whether the cutoff could be raised (init failed on 2026-12-08 when a wall sat just past 2.5 m).
- The board must cover the 45° beam: width ≥ 0.83 × distance (0.41, 0.83, 1.24, 1.66, 2.07 m). Use a real wall for 2 m and beyond, probably 1.5 m too.
- Laptop script records the ToF debug stream (UDP 5007), fits each sensor and writes a calibrated `tof_geometry.json`.
- Assumes: flat board square to the mark; turntable axis under the drone centre.

### Test 2: Timing spin
- Same turntable, PX4 powered, in a room with walls. Spin ~60°/s clockwise, then anticlockwise.
- Wall direction in the room = wall angle the sensor sees + PX4 heading at the frame's timestamp. A lag τ shifts it by ω·τ, with opposite sign for each spin direction.
- τ = (clockwise angle − anticlockwise angle) ÷ (2 × rotation speed). At 60°/s, 10 ms → 0.6°.

### Test 3: Cover window
- Clear plastic in front of a sensor reflects some light straight back (crosstalk), so readings come out short, worst at long range.
- Fix: VL53L5CX crosstalk calibration (`calibrate_xtalk` example), per sensor. Skip if the sensors are bare.

### Test 4: Trolley line
- Drone on a trolley at hover height, props off. Push 3 m forward, 3 m sideways, then back along floor tape.
- Analysis integrates raw flow × height from the PX4 log, so EKF2 doesn't need to be flying.
- Short path = scale error; turned path = rotation error (`SENS_FLOW_ROT`).
- Assumes: constant height, same floor surface as flights, drone square on the trolley.

### Test 5: Yaw on the spot
- Turn 360° each way about the drone centre at hover height. The estimate should stay a dot; a loop means wrong `EKF2_OF_POS_*` or gyro compensation. Measure the real sensor offset with a ruler first.

### Test 6: Rocking
- Rock the drone gently forward-back and side to side, 30 s each. The lag between the gyro and flow curves is the flow delay.

### Test 7: IMU heat
- `SDLOG_MODE 2`, `IMU_GYRO_CAL_EN 0` (set back to 1 afterwards). Cold drone, ToF ring ranging, untouched 15 min, then a fan for 5 min. Download over USB.
- Plot heading against IMU0 temperature (`vehicle_imu_status.temperature_accel`). If heading moves with temperature, do a thermal calibration (`TC_G_ENABLE=1`): chill the drone, let the ToF ring warm it. Warming up before flight alone is not enough, since prop wash cooled IMU0 from 41 to 36 °C in flight.

### Test 8: Check flight
1. Take off at the start mark, hover 10 s.
2. Fly 3 m along a flat wall ~1 m from it, and back (wall distance should stay constant: flow rotation).
3. Yaw 360° each way (offsets).
4. Fly toward the wall from 2 m to 0.7 m and back (wall distance change vs PX4 distance: scale).
5. Land on the mark; tape-measure the landing.
- Needs a new mission mode. Assumes tests 1–7 applied, flat wall (string line), flat floor, clock sync locked.

## 4. Feeding SLAM back into EKF2

ETH's NanoSLAM and Duncan's port apply the SLAM correction to the drone's estimate. Ours deliberately doesn't (`main/slam_bridge.c:6`). The pieces already exist: `slam_bridge.c` computes the correction (map = D ⊕ odom) after each optimisation, and `ev_sender.c` streams poses to EKF2 at 25 Hz.

**The trap: double counting.** The SLAM graph uses PX4's position as "how far I moved". Once SLAM's fix goes into EKF2, PX4's position already contains that fix and SLAM subtracts it again.

| Step | Naive loop | Two streams |
|---|---|---|
| Drift | Truly at 0, PX4 says +20 cm, correction −20 | Same |
| Send fix | SLAM sends 0; PX4 now says 0 | Same |
| Next pose | SLAM reads PX4 = 0, adds −20 again, sends −20 | ESP odometry still +20 (EKF2 can't touch it): +20 − 20 = 0 |
| Result | Flies 20 cm the wrong way, oscillates | Stays at the true position |

**Two-stream design:**
1. **Raw odometry → SLAM.** The ESP integrates its own odometry from raw flow + height (`OPTICAL_FLOW_RAD`, `DISTANCE_SENSOR` streamed from PX4) and the **gyro yaw rate**. It must not read PX4's position or heading.
2. **SLAM → correction.** ICP (point-to-line) gives scan-to-scan and loop-closure links; pose-graph optimisation gives the correction, about every 10 s.
3. **Correction ⊕ raw odometry → corrected x, y, yaw → EKF2** at ~25 Hz via `ev_sender`. EKF2 blends it with flow and IMU; height stays on the range sensor.
4. EKF2 only receives. SLAM never reads it back.

Details:
- The odometry heading weight is 0.1° today, so SLAM corrects position only. To correct heading drift, raise it toward ETH's weights; replay-test first, since one ICP match is only good to ±1–2° (outliers to 8°).
- Blend each new correction in over 1–2 s rather than stepping, or EKF2 may reject it (`EKF2_EVP_GATE`).
- MCL gets away with reading PX4's position because its map is fixed, so a small re-count can't build up. SLAM builds its map from those poses, so the error compounds.

## 5. ICP vs MCL

| | SLAM (ICP + PGO) | Localisation (MCL) |
|---|---|---|
| Map | Built during the flight | Fixed, made beforehand |
| Matcher | ICP between scans + pose graph | Particles scored against a likelihood grid |
| Correction rate | Every ~10 s | Every scan |
| Strength | Needs no prior map | Steady: the map doesn't move |
| Weakness | Map can bend while built; ICP heading noisy | Needs an accurate map |

**MCL needs an accurate map.** It cannot tell a wrong map from a wrong pose: a wall 20 cm off in the map gives a pose ~20 cm off near it. Evidence: with the old run 11 SLAM map, poses were off up to 0.6 m at the far corners; guessed object ends in the tape map caused a 1.1 m slide; with properly measured ends, landings were 4–19 cm. MCL tolerates scan noise, a few unmapped objects and a rough start, but not wrong geometry, and one long flat wall pins only the distance to it. Rule of thumb: map walls must be more accurate than the pose accuracy you want.

## 6. Map and graph sizes

**Pose graph (NanoSLAM):** at most 64 poses (`MAX_POSES`); at one pose per 1.5 s that is ~96 s of flight. Per pose: x, y, yaw + one scan (5 frames × 8 sensors × 8 columns × 16 bit ≈ 640 B), ~42 KB in total. The solver's three matrices take ~330 KB of PSRAM, working memory only.

**MCL / localisation maps (measured room, ~9.4 × 7.3 m):**

| File | Kind | Grid | Size |
|---|---|---|---|
| `room_field.bin` | Likelihood field, 10 cm | 94 × 73 | 6.9 KB |
| `room_field5.bin` | Likelihood field, 5 cm | 187 × 146 | 27 KB |
| `room_ndt.bin` | NDT, 0.5 m cells | 20 × 15 | 7.1 KB |
| `room_icp.bin` | ICP, 928 wall points | 37 × 28 buckets | 19 KB |

## 7. Mapper → landers: map format and sharing

**Design:** mapper drones use ICP + PGO (with two-stream feedback); after landing they build an MCL likelihood grid on the ESP and broadcast it peer to peer; landers load it at runtime and run MCL.

**Building the grid on the ESP** (same output as `build_field` in `laptop/localisation/map_blob.py`):
1. After the final optimisation, pass 1 over optimised poses + scans: bounding box of all wall points (valid 0.3–2.5 m, drop `SCAN_NO_TARGET`), plus a 0.5 m margin.
2. Allocate the u8 grid (27 KB at 5 cm for this room), fill with 0.
3. Pass 2: for each wall point, update cells within 0.5 m (21 × 21 at 5 cm) with 255·exp(−d²/2σ²), σ = 0.1 m, keeping the highest value per cell. Highest value = nearest point, so it matches the laptop. Use an exp lookup table.
4. Pack with the existing 40-byte `LOCM` header and CRC-32.

Cost: ~20k points × 441 cells ≈ 9 M updates, under 1 s at 240 MHz; points are generated pose by pose, never stored.

**Peer-to-peer transfer:** 27 KB is ~110 ESP-NOW packets of 250 B, or UDP broadcast on the existing Wi-Fi. Numbered chunks, re-request missing ones, check the CRC; include a map ID and a quality score.

**Watch for:**
- Landers inherit every map error: only send a map that passes a quality check (final solve converged, enough loop closures, small ICP residuals).
- Shared frame: the map is in the mapper's frame. Each lander needs a rough start pose in it (takeoff pad at a known offset from the mapper's start) or a wide initial search.
- Coverage: 64 poses ≈ 96 s; the mapper must see every wall the landers need, or the graph must grow beyond 64 poses.
- Unmapped walls give low scores; keep landers inside the mapped area.
- Build and send after the mapper lands (final poses are the most accurate).
- Several mappers merging one map is multi-robot SLAM: a much bigger step, out of scope for now.

## 8. Next steps

1. Bench session A: tests 1–3 (turntable). Needs a lazy susan; confirm whether the sensors have a cover window.
2. Bench session B: tests 4–6 (trolley).
3. Test 7 (IMU heat), then thermal calibration if confirmed.
4. Test 8 check flight (needs a new mission mode).
5. ESP grid builder in C + host test comparing it with Python `build_field` on a recorded flight (±1 per cell).
6. Runtime map loading in `map_loader.c`.
7. Prove an ICP-built map works for MCL: mapper uploads, grid loaded on a lander, fly MCL.
8. Two-stream SLAM feedback (raw flow + range + gyro odometry on the ESP, corrected pose via `ev_sender`); replay-test first.
9. Peer-to-peer broadcast.

Open questions: do the ToF sensors have a cover window? Is the visible height bobbing larger than ±3 cm, and at fixed floor spots? Will landers fly while the mapper is still in the air?
