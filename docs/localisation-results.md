# Onboard localisation: results and recommendation

**Status (2026-12-07): no flights yet.** Everything below the line "after flights" is
filled in from `laptop/localisation/evaluate.py table`. Procedure: `docs/localisation-runbook.md`.

**Question:** does matching ToF scans to the run 11 map onboard, fused into EKF2, drift less
than optical flow alone, and which of NDT, ICP, MCL and AMCL should we use?

## Before flights: what is already known

| | NDT | ICP | MCL | AMCL |
|---|---|---|---|---|
| Map | 0.5 m cells, 288 Gaussians | 2,178 points + normals (3 cm) | 5 cm likelihood field | same |
| Map size (PSRAM copy) | 8.4 KB | 39.3 KB | 30.1 KB | 30.1 KB |
| Firmware image | 989 KB | 1,020 KB | 1,011 KB | 1,011 KB |
| Agrees with the laptop prototype (20 real scans, run 10 vs run 11 map) | all 15 accepted poses within 1 cm / 0.5°, accept/reject 20/20 | all 13 within 1 cm / 0.5°, 20/20 | 12/14 accepted, all within 8 cm / 4° of NDT or ICP | 12/14, same |

- Static RAM is the same for all four builds: 191 KB of 342 KB internal DIRAM (56 %).
  The mapping build uses 211 KB. The matchers' working memory is about 17 KB of internal
  RAM in every build. The map copy and the 1.2 MB flight log live in PSRAM.
- The two scans MCL/AMCL reject are scans where NDT and ICP themselves disagree by
  0.25–0.8 m, so rejecting them is reasonable.
- Not yet measured: time per scan on the ESP32-S3 (logged on every flight as `match_us`).

## After flights

### Results table

Accuracy is the error of the pose averaged over each 3 s corner hover against the
ground truth (read by eye on the 1 m floor grid, so roughly ±5 cm). Rows with vision use
the EKF2 pose PX4 flew on. The odometry-only row is the four EV-off check flights.

| Method | Flights | Hovers | Median (cm) | Worst (cm) | Drift (cm/min) | Accepted (%) | Lost (>20 cm) | Scan median (ms) | Scan max (ms) | Internal RAM (KB) | PSRAM (KB) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| ICP | | | | | | | | | | | |
| NDT | | | | | | | | | | | |
| MCL | | | | | | | | | | | |
| AMCL | | | | | | | | | | | |
| odometry only | | | | | | - | | - | - | - | - |

Drift plot: `results/localisation/drift.png` (hover error vs time and vs lap).

### Recommendation

_To write after the table: the method with the lowest worst-case hover error and drift,
with no lost events, and with time per scan well under the 400 ms scan period. On a tie,
prefer the smaller map and simpler tuning._

### Caveats

- Ground truth is read by eye. It's good enough to show that a method beats odometry,
  but not to rank methods that are within ~5 cm of each other. Motion capture can replace
  `ground_truth.csv` with the same columns (t, x, y, yaw).
- Two fused flights per method is a small sample.
