# Wall-direction heading on the ESP

Date: 2026-12-15 · Branch: `localisation` · Status: approved by the user 2026-12-15

## Why

Drone 8 has no compass; EKF2 heading comes from the gyro and drifts ~0.1°/s
(Vicon flights: 5-10° by the end of a 5.5 × 7.5 m rectangle). That rotates the
flown path (corners turn 84-88° instead of 90°) and the map. Approach B
(scan-to-live-map) made heading worse; the 2026-12-15 replays found why (ToF ring
~3° off the flight frame, now calibrated in firmware, `TOF_RING_CAL`) and showed
that the steadiest heading reference is the **direction of the walls**:
replayed on the Dec 15 rectangle it held heading to 0.8° rms / 1.4° worst
(gyro alone 5.8° / 9.7°) and cut the landing error from 86 to 18 cm.

## Goals

- Heading within ~1° (target) / 1.5° (pass) of Vicon truth for a whole
  rectangle flight from the clear start box (1.5 m from the walls).
- Landing clearly better than flow + gyro alone.
- Same results on the ESP as the Python replay (scratch `wallhead.py`) on the
  three Vicon runs before any flight.

## Non-goals

- Position correction (flow keeps position; B's position fixes were erratic).
- Starts next to clutter (Dec 10 corner blocks, run 5): needs per-wall line
  tracking, a later step.
- NanoSLAM EKF2 feedback: not in this build (it caused the hover resets).

## Anti-goals

- A heading jump when the correction starts (EKF2 must see a continuous yaw).
- Sending a heading when no wall has been seen for a while: then send nothing
  and let EKF2 fall back to its gyro.

## Approaches (decided in conversation)

1. B unchanged + ring calibration: big gain but fragile (±0.6° calibration change
   swings worst heading 3.8-9.8°). Rejected.
2. Heading from a stacked submap: premise false (stacking does not reduce
   wall-direction noise: 1.2-2° per scan vs 1.7-2.9° stacked). Rejected.
3. **Heading from wall directions (picked):** per ToF frame, a straight wall
   segment's direction is compared with fixed reference directions taken in the
   first hover; parallel walls share a direction, so no wall identity is needed.

## Design

### Measurement (per sensor frame, as the replay)
- Columns as `scan.c`: rows 2-5, status 5/9, 300-2500 mm, ≥ 2 rows within
  100 mm, median.
- Points in the sensor frame `(r + lens, r·tan(col angle))`; the largest subset
  within 3 cm of a line through two columns; need ≥ 5 columns, line rms ≤ 2 cm,
  span ≥ 0.3 m.
- Direction in the body frame (mod 180°) with the calibrated sensor heading
  (`tof_sensor_angle_deg`).

### Filter
- Own heading ψ = integral of PX4 `yawspeed` (bias-corrected by EKF2), started
  equal to EKF2's heading when the references are taken, + correction c.
- References: first hover (mission DWELL corner 0), segment directions in the
  ψ frame clustered (8°); keep clusters with ≥ 10 segments and ≥ 20 % of the
  largest, each ≥ 20° from a stronger one.
- Each segment after that: innovation = nearest reference − segment direction
  (mod 180) if within 6°, clipped to ±3°; c += K·innov (K = 0.01); drift rate
  r += KI·innov (KI = 0.0002), |r| ≤ 0.3°/s, applied every step, decayed when
  no segment matched for > 2 s.

### To PX4
- VISION_POSITION_ESTIMATE at 25 Hz with yaw = ψ + c (x, y = EKF2's own, huge
  variance; yaw variance from a setting), `EKF2_EV_CTRL = 8` (yaw only).
- Sent only after references exist and a segment matched in the last 2 s;
  otherwise nothing is sent.
- Kconfig switch: send on / off (off = logging-only flight A).

### Log
- Every segment (time, sensor, direction, innovation, used) and the filter state
  logged and available to the laptop after landing, so flight A can be scored
  against Vicon exactly like the replay.

## Verification before flying
1. Host unit tests of segment extraction and the filter.
2. Parity: a host replay of the C code on the three runs' `tof.csv` + odometry
   gives the replay's numbers (run 3 0.76° rms, run 2 1.49°, run 5 4.89°).
3. Bench: PX4 1.16 accepts yaw-only EV alongside flow and our flow patch
   (`cs_ev_yaw` and `cs_opt_flow` both True), no position reset.

## Flights
- A: logging only. B: heading to EKF2. Clear start box, today's rectangle.
  Pass B: worst heading ≤ 1.5°, landing better than flow + gyro.

## Left to the builder
Task placement and frame plumbing, log format and upload path, EV yaw variance
value, exact Kconfig names, PX4 EV parameters other than EV_CTRL.
