# Onboard scan-to-map localisation — design

Date: 2026-12-07. Branch: `localisation` (local only, never pushed).

## Why

Drone 8 flies on PX4 EKF2 with IMU + optical flow and no compass, so its
position and heading drift. The aim is to show that matching each ToF scan
against a saved map **onboard** and fusing the result into EKF2 lets the drone
fly with less drift than flow alone. Four matchers are compared against an
odometry-only baseline, and one is recommended.

## Goals

- Four localisation methods in C running on the ESP32-S3: ICP (point-to-line),
  NDT, MCL and AMCL. One firmware build per method.
- Each pose sent to PX4 as `VISION_POSITION_ESTIMATE` and fused by EKF2
  (`EKF2_EV_CTRL` xy + yaw). PX4 flies on the fused estimate.
- Map export tool (laptop), evaluation script (results table + drift plots),
  short write-up recommending a method.
- Repo restructured first, in its own commit with no new code.

## Non-goals

- Onboard mapping changes. The map is the run 11 point cloud, built on the
  laptop as it is today.
- Motion capture. Ground truth is read by eye for now, but stored so mocap
  can replace it later.
- Global localisation or kidnapped-robot recovery. Every flight starts from
  the marked start box with a known heading.
- Pushing to GitHub.

## Anti-goals (would be failure even if it "works")

- Sending poses PX4 trusts when they're wrong. Bad matches must be gated,
  and EKF2 must fall back to flow when the matcher is lost.
- Breaking the existing mapping builds or laptop scripts during the
  restructure.
- Methods compared on different plumbing, which would make the table unfair.
  All four share the scan source, map loader, EV sender, gating and logging.

## Constraints

- ESP32-S3 with 8 MB octal PSRAM. ToF ring: 8 × VL53L5CX, 8x8 at 15 Hz.
  A scan is `SCAN_NUM_FRAMES` = 5 frames × 8 directions × 8 columns
  (`components/nanoslam/scan.h`), assembled in `scan_acquire()`.
- PX4 v1.15. PX4 parameters are taken from the user's QGC export
  `qgc-params/urex-drone-7nov.params` (in the repo), which is
  the reference for this work (it overrides older notes about port wiring).
  Relevant values in it: `MAV_0_CONFIG` 101 at 921600 (TELEM 1),
  `MAV_1_CONFIG` 102 (TELEM 2, 115200), `EKF2_HGT_REF` 2 (range),
  `EKF2_RNG_CTRL` 2, `EKF2_OF_CTRL` 1, `EKF2_GPS_CTRL` 7, `EKF2_MAG_TYPE` 5
  (none), `CAL_GYRO1_PRIO` 0, and `EKF2_EV_CTRL`/`EV_DELAY`/`EV_NOISE_MD`/
  `EV_POS_*` all 0. Only the `EKF2_EV_*` parameters below change; a copy of
  the changed values is saved next to it in `qgc-params/` (e.g.
  `urex-drone-ev-on.params`), so `qgc-params/` is the one place for PX4
  parameters.
- No compass. PX4's heading at takeoff is arbitrary, and its local origin
  is wherever it was armed. Run 11's map frame is the run 11 takeoff frame.
  Known residual: −1 to −3° between walls and the ring's forward direction.
- `results/` and `run-logs/` are gitignored. Changes there are disk-only.
- Flight builds come from `scripts/prepare_experiment.py`, which copies the
  tracked `sdkconfig` (it holds PSRAM, Wi-Fi and flight settings) into
  `build-experiments/<name>/sdkconfig`.

## Approaches considered (build configuration)

- **A.** Move all real settings into `sdkconfig.defaults`, keep Wi-Fi
  credentials in a gitignored fragment, and build with
  `idf.py -B build-ndt -D SDKCONFIG_DEFAULTS="sdkconfig.defaults;config/sdkconfig.ndt"`.
  This is the clean ESP-IDF way, but it means proving the new defaults
  reproduce the run 11 build.
- **B. (chosen by the user.)** Keep `prepare_experiment.py` and add
  `--loc ndt|icp|mcl|amcl`. It copies `sdkconfig` as today and then applies
  `config/sdkconfig.<method>` (a plain fragment of `CONFIG_…` lines) on top.
  This is the least change and keeps every flight build made the same way.
- C. A runtime method switch in one firmware. Rejected: the spec asks for
  one build per method, and RAM per method differs too much (PSRAM points
  vs a likelihood field).

## Restructure (step 0, one commit: "restructure", no new code)

```
main/                      app entry, flight logic, mode select
                           (main.c, mavlink_task, nav_task, tof_task, vfh,
                            odom, wifi_task, experiment_*, clock_sync, at_detect)
components/nanoslam/       + slam_bridge.c/.h, slam_upload.h moved from main/
components/localisation/   NEW (empty skeleton only in this commit: CMakeLists, Kconfig)
config/                    experiments/ (as now), sdkconfig.{ndt,icp,mcl,amcl}
laptop/mapping/            nanoslam_receive.py, offline_slam.py,
                           make_occupancy_grid.py, OFFLINE_SLAM.md
laptop/localisation/       localise_offline.py (+ its test)
laptop/common/             shared loaders / plotting (visualise.py etc.)
laptop/                    mission/experiment scripts stay at top level
maps/                      exported map blobs (tracked)
qgc-params/                PX4 parameter files from QGC (tracked)
docs/                      UREX_INTEGRATION.md, experiments/*.md notes
results/mapping/<run>/     disk-only: today's results/slam/* moved here
results/localisation/<method>/<run>/   disk-only
results/logs/              disk-only: today's run-logs/* (build/flash logs)
```

- The restructure commit also commits the pending `.gitignore` change, the
  pending `sdkconfig` edit (ToF integration 5 ms, ETH weights off, so flight
  builds are reproducible from git) and the untracked `localise_offline.py`
  + test, moved to their new home. `.graphifyignore` is left uncommitted.

### No passwords in git

- The tracked `sdkconfig` already holds the Wi-Fi password, and it is on
  GitHub in `origin/main` (MaxwellGuico/urex-nanoSLAM-lite). Removing it from
  future commits doesn't remove it from history, so the user should change
  that Wi-Fi password. Rewriting GitHub history is the user's call and is
  not part of this work.
- From the restructure commit on, the tracked `sdkconfig` has
  `CONFIG_WIFI_SSID` and `CONFIG_WIFI_PASSWORD` set to `""`. The real values
  live in `config/sdkconfig.secrets` (gitignored, mode 600), which
  `prepare_experiment.py` applies last when it writes the build's sdkconfig.
  It refuses to build a flight config if the secrets file is missing.
- Generated configs live in `build-experiments/` and `build*/`, both
  gitignored.
- A local git pre-commit hook (`scripts/check_no_secrets.sh`, installed into
  `.git/hooks/`) blocks any commit that adds a non-empty
  `CONFIG_WIFI_PASSWORD` or the secrets file.
- Nothing on this branch is pushed.
- `.gitignore` adds `build*/`, `graphify-out/`, `.pytest_cache/`.
- Scripts that write to `run-logs/` or `results/slam/` (`idf_logged.sh`,
  `nanoslam_receive.py`, etc.) get their paths updated. Moving
  `slam_bridge` into nanoslam means nanoslam now `REQUIRES` the main-side
  headers it uses, or those calls go through a small interface. The
  builder chooses whichever compiles cleanly without new behaviour.
- Check before moving on: the run 11 mapping build
  (`prepare_experiment.py --stage rectangle --profile 8x8_15 --slam`) builds;
  the laptop pytest suite passes; `nanoslam_receive.py --rebuild` on run 11
  reproduces its `slam_result.npz`.

## Localisation design

### Shared interface (`components/localisation/localise.h`)

```c
typedef struct { float x, y, yaw; } pose2_t;          // map frame, ENU, rad
typedef struct { pose2_t pose; float cov[3][3];        // x, y, yaw
                 float score; bool accept; uint32_t us; } loc_result_t;
esp_err_t localise_init(const void *map_blob, size_t len);
void      localise(const scan_t *scan, pose2_t guess, loc_result_t *out);
```

Exactly one method is compiled in, chosen by Kconfig
(`CONFIG_LOC_METHOD_{NDT,ICP,MCL,AMCL}`; AMCL = MCL + `CONFIG_LOC_AMCL`).

### Data flow per scan

1. `scan_acquire()` builds the scan (reused from nanoslam).
2. Guess = current EKF2 pose from `LOCAL_POSITION_NED` + `ATTITUDE`,
   converted to ENU. Because PX4's origin is the map origin (the start box),
   no extra transform is needed. MCL/AMCL use the odometry delta since the
   last scan for prediction instead of the absolute guess.
3. `localise()` returns pose, covariance, score, accept flag and time taken.
4. Gate: reject if the score is below a threshold, the jump from the guess
   is above the max (e.g. 0.3 m / 10°), or too few points match. After
   N rejections in a row (e.g. 2 s), stop sending until a match passes.
   EKF2 then runs on flow alone.
5. If accepted, `ev_sender` sends `VISION_POSITION_ESTIMATE` (NED,
   timestamped at the scan's middle frame on the PX4 clock via
   `clock_sync`) with covariance from the match quality.
6. Log everything (below).

### Methods and maps

All maps come from the same run 11 point cloud (`slam_result.npz`, scans
at their optimised poses), exported by `laptop/localisation/export_map.py`
to `maps/run11_<method>.bin`. Each blob has a small versioned header
(magic, method, resolution, origin, counts, CRC). The blob is built into
the firmware image with `EMBED_FILES`, so no SPIFFS partition is needed.

| Method | Map | Matcher |
|---|---|---|
| ICP | points downsampled to 3 cm + normals, in PSRAM; a grid index for nearest-neighbour lookups | point-to-line Gauss-Newton, reusing `icp_line.c` where possible |
| NDT | 0.5 m cells, mean + 2×2 covariance, cells with < 4 points dropped; 4 grids offset by half a cell, as in the Python prototype | Gauss-Newton on the NDT score |
| MCL | likelihood field, 10 cm (5 cm if RAM allows) | ~200 particles, odometry prediction, likelihood-field weights, low-variance resampling; sends particle mean + spread |
| AMCL | same field | MCL + KLD-adaptive particle count + random-particle injection on low average weight |

`laptop/localisation/localise_offline.py` is the reference. It has ICP
and NDT today; the builder adds MCL and AMCL there first (builder's call).
Each C method is checked against its Python twin on recorded run scans
before it flies.

**MCL/AMCL prediction (builder's call):** once EV is fused, EKF2 position
already contains MCL's own past corrections, so position deltas would count
them twice. Prediction therefore integrates EKF2 *velocity* (`vx, vy` from
`LOCAL_POSITION_NED`, mostly flow-driven) and the ATTITUDE yaw rate over the
scan interval, not position differences.

### PX4 configuration

- `EKF2_EV_CTRL`: 0 for the check flight, then xy + yaw (bits 0 and 3 = 9).
- All other parameters stay as in the QGC export.
- `EKF2_EV_DELAY`: measured from logs, as the latency between scan
  middle-frame time and the MAVLink send time plus link latency.
- `EKF2_HGT_REF` unchanged (range finder). `EKF2_EV_NOISE_MD` = 0 so the
  sent covariance is used.

### Rollout

1. NDT end to end. Fly once with `EKF2_EV_CTRL = 0`: poses are sent and
   logged but ignored. Check they track the real path, then set it to 9
   and fly.
2. ICP, MCL, AMCL on the same plumbing, each with the same check flight.
3. **Odometry-only baseline:** the `EV_CTRL = 0` check flights are
   flow-only flights with the matcher logging alongside, so they double as
   baseline runs. One extra flow-only flight is optional.

### Logging (every flight → `results/localisation/<method>/<run>/`)

Per scan: ESP timestamp, PX4 timestamp, raw scan (all frames, distances
in mm), EKF2 pose, method pose, covariance, score, accept flag, time per
scan. Plus RAM at start (internal vs PSRAM, via `heap_caps`).

Route: buffered in PSRAM during the flight and uploaded after landing.
This reuses the existing streaming-paused upload path in `wifi_task`.
About 1 KB per scan × 3 Hz × 180 s is roughly 0.6 MB. A laptop receiver
(`laptop/localisation/loc_receive.py`) writes `scans.bin`,
`poses.csv` and `summary.json`.

### Test flight

New mission mode: from the start box, fly a square for 4 laps (2–3 min)
and hover 3 s at each corner. The square is 2 × 2 m, inside the run 11
room and centred on the room's long axis. The builder fixes the corners
from the run 11 map. Each hover is logged with its corner index and lap.

### Agreed with the user

- **Frame alignment:** the start box goes on run 11's takeoff spot, aimed
  the same way. The floor-tape-to-map offset (x, y, yaw) is measured once
  from walls visible in both the map and the tape, and applied as a fixed
  transform to ground truth before any results.
- **Flights:** 2 fused flights per method. The 4 check flights with
  `EV_CTRL = 0` are pooled as the odometry-only row (4 flights).
- **Check-flight pass:** at every corner hover the method's pose is within
  15 cm of the eye-read position, and no accepted match jumps more than
  0.3 m. A method that fails is tuned and re-checked before flying fused,
  and stays in the table either way.

### Ground truth and evaluation

- `results/localisation/<method>/<run>/ground_truth.csv`: `t, x, y, yaw`
  (hover time and position read by eye against 1 m taped squares, written
  by hand). The same format can later come from mocap.
- `laptop/localisation/evaluate.py` produces one table (rows: ICP, NDT,
  MCL, AMCL, odometry only) and drift plots:
  1. Accuracy: median and worst hover error (cm). The error is between the
     pose averaged over the hover window and the ground truth. Which pose
     depends on the row: the EKF2 pose for fused flights, and the PX4 pose
     for odometry only.
  2. Drift: hover error vs time and vs lap; slope in cm/min.
  3. Reliability: % of scans accepted; lost events (error > 20 cm).
  4. Cost: time per scan (median, max) and RAM (internal vs PSRAM).
- Write-up: `docs/localisation-results.md`, simple and to the point.

Localisation builds turn off the existing nanoslam correction of offboard
setpoints, so only EKF2 decides where the drone is (builder's call).

## Left to the builder

- Gate thresholds and covariance scaling (tune on the check flights).
- Exact blob layout and the grid index for ICP.
- Whether MCL can afford a 5 cm field.
- How `slam_bridge` dependencies are untangled when it moves.
