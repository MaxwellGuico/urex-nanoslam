# Onboard Localisation Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Onboard scan-to-map localisation (NDT, ICP, MCL, AMCL) on the ESP32-S3, fused into PX4 EKF2 via VISION_POSITION_ESTIMATE, with map export, flight logging and evaluation tooling.

**Architecture:** A hardware-free `components/localisation` (host-testable like nanoslam) holds the map loader, the four matchers behind one `loc_localise()` interface, gating and the MAVLink EV packer. `main/loc_task.c` is the glue: it takes scans, keeps the map←odom alignment, gates, sends EV, and logs to PSRAM for post-flight UDP upload. Laptop tools export maps from run 11, receive logs and evaluate.

**Tech Stack:** ESP-IDF v6.0.2 (C11, FreeRTOS), MAVLink v2 C headers, Python 3.12 (numpy, scipy, matplotlib, pytest).

**Spec:** `docs/superpowers/specs/2026-12-07-localisation-design.md`

## Global Constraints

- Branch `localisation`, never pushed. No Wi-Fi SSID/password in any commit.
- PX4 parameters come from `qgc-params/`; only `EKF2_EV_*` change.
- Onboard frames are PX4 NED: x north, y east, yaw clockwise from north, body x forward / y right. Python prototypes are ENU (x east, y north, yaw CCW from east, body forward/left); conversion happens only in `export_map.py` / test-vector export.
- Map: run 11 = `results/mapping/8x8_15hz_run11_20261113_174842/slam_result.npz`.
- ICP map 3 cm points + normals in PSRAM; NDT 0.5 m cells, mean + covariance, cells with < 4 points dropped; MCL/AMCL likelihood field 10 cm (5 cm if RAM allows), ~200 particles.
- Gate: reject on low score, jump > 0.3 m or > 10° from the guess, or too few matched points; stop sending after 2 s of consecutive rejections until a match passes.
- `EKF2_EV_CTRL` 0 for check flights, 9 (xy + yaw) for fused flights.
- Square route: 2 × 2 m, 4 laps, 3 s hover per corner.
- Log per scan: timestamps, raw scan, EKF2 pose, method pose, covariance, score, accept flag, time per scan; RAM internal vs PSRAM.

## Review Focus

1. EKF2 position reset mid-flight (PX4 jumps x/y): the odom→map alignment must not register a jump as a 0.3 m "correction"; uses jump-free `slam_x/slam_y` for odometry. Test: `test_align_ignores_odom_reset` in Task 4.
2. Scan with all sensors stale or empty (ToF dropout): `loc_localise` must return `accept=false` without touching the alignment. Test: `test_empty_scan_rejected` in Task 3.
3. Map blob corrupt / wrong method (flashed the NDT map into the ICP build): `loc_map_load` must fail cleanly and the task must log and idle, never send EV. Test: `test_blob_bad_crc`, `test_blob_wrong_method` in Task 2.
4. Yaw wrap at ±π in residuals and in the EV yaw: test `test_ndt_yaw_wrap` in Task 3 and `test_ev_yaw_wrap` in Task 4.
5. Upload lost packets / laptop started late: receiver must write what it got and report gaps, not crash. Test: `test_receive_with_gaps` in Task 6.

---

### Task 1: Restructure (one commit "restructure", no new code) + secrets out of git

**Files (moves, `git mv`):**
- `UREX_INTEGRATION.md` → `docs/UREX_INTEGRATION.md`; `experiments/*.md` → `docs/experiments/` (logs under `experiments/with*` → disk-only `results/logs/experiments/`, then removed from git).
- `laptop/{nanoslam_receive,offline_slam,make_occupancy_grid}.py`, `laptop/OFFLINE_SLAM.md`, `laptop/requirements-offline.txt` → `laptop/mapping/`.
- `laptop/localise_offline.py` → `laptop/localisation/` (first committed here).
- `laptop/{run_naming,align_experiment}.py` → `laptop/common/`.
- Create `components/localisation/{CMakeLists.txt,Kconfig}` (empty component: `idf_component_register()` with no sources; Kconfig with `menu "Localisation"` and `LOC_ENABLED` bool default n), `config/sdkconfig.{ndt,icp,mcl,amcl}` (fragments listing `CONFIG_LOC_ENABLED=y` + method), `maps/.gitkeep`.
- `slam_bridge.c` stays in `main/`: ESP-IDF components cannot depend on `main`, and it calls `mavlink_task`, `tof_task`, `wifi_task`. nanoslam stays hardware-free.
- Disk-only: `results/slam/*` → `results/mapping/`; `run-logs/*` → `results/logs/`.

**Path fixes:** each moved script gets `sys.path` entries for `laptop/` and `laptop/common/` (one line block at import time); `laptop/tests/conftest.py` puts `laptop`, `laptop/common`, `laptop/mapping`, `laptop/localisation` on `sys.path`; defaults `results/slam` → `results/mapping`; `scripts/idf_logged.sh` writes to `results/logs/`; docs path mentions updated.

**Secrets:** tracked `sdkconfig` gets `CONFIG_WIFI_SSID=""` and `CONFIG_WIFI_PASSWORD=""`; real values in `config/sdkconfig.secrets` (gitignored, 600). `prepare_experiment.py` applies it last and errors if missing. `scripts/check_no_secrets.sh` + `.git/hooks/pre-commit` block a non-empty password or the secrets file. `.gitignore` adds `build*/`, `graphify-out/`, `.pytest_cache/`, `config/sdkconfig.secrets`.

- [ ] Move files, fix paths, create the empty component, secrets file, hook.
- [ ] Verify: `python3 -m pytest -q laptop` → 63 + localise tests pass (63 before the move).
- [ ] Verify: `python3 laptop/mapping/nanoslam_receive.py --rebuild results/mapping/8x8_15hz_run11_20261113_174842 --output <scratch>` reproduces the same node count / map.
- [ ] Verify: `scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --slam --name restructure-check --build` builds.
- [ ] Verify: `git show HEAD | grep -c 'WIFI_PASSWORD="[^"]'` → 0.
- [ ] Commit "restructure".

### Task 2: Map blobs — export tool and onboard loader

**Files:** Create `laptop/localisation/map_blob.py` (format, reader/writer), `laptop/localisation/export_map.py` (CLI), `components/localisation/{loc_types.h,map_loader.h,map_loader.c}`, tests `laptop/tests/test_map_blob.py`, `components/localisation/tests/test_localisation.c` (host CMake like nanoslam).

**Interfaces (produces):**
```c
typedef struct { float x, y, yaw; } loc_pose_t;            // NED
typedef enum { LOC_MAP_NDT = 1, LOC_MAP_ICP = 2, LOC_MAP_FIELD = 3 } loc_map_kind_t;
typedef struct { float x, y; } loc_pt_t;
typedef struct { loc_pt_t mean; float info[3]; } loc_ndt_cell_t;  // info xx, xy, yy
typedef struct { loc_pt_t p, n; } loc_icp_pt_t;
typedef struct { loc_map_kind_t kind; float res; float x0, y0; uint16_t w, h; uint32_t count;
                 const void *grid; const void *items; } loc_map_t;
esp_err-free: int loc_map_load(const uint8_t *blob, size_t len, loc_map_kind_t expect, loc_map_t *out); // 0 ok, <0 error code
```
Blob: header `{char magic[4]="LOCM"; u16 version=1; u16 kind; f32 res; f32 x0,y0; u16 w,h; u32 count; u32 payload_len; u32 crc32}` (32 bytes, little-endian) then payload. NDT: 4 shifted grids, each `w*h` int32 index (−1 empty) into cells; ICP: `w*h+1` int32 cell-start offsets (CSR) into points sorted by cell (0.25 m buckets); FIELD: `w*h` uint8 likelihood (0..255 ↔ exp(−d²/2σ²), σ = 0.1 m, d clipped 0.5 m).

- [ ] Tests (Python): `test_roundtrip_ndt`, `test_ndt_drops_small_cells` (cell with 3 pts absent), `test_enu_to_ned` (ENU (1,2) → NED (2,1)), `test_field_peak_at_points`.
- [ ] Tests (C): `test_blob_ok`, `test_blob_bad_crc`, `test_blob_wrong_method` on a blob written by `export_map.py --fixture`.
- [ ] Implement; export `maps/run11_{ndt,icp,field10,field5}.bin`.
- [ ] Commit.

### Task 3: Matchers behind one interface

**Files:** `components/localisation/localise.h`, `ndt/ndt.c`, `icp/icp_map.c`, `mcl/mcl.c` (AMCL under `CONFIG_LOC_AMCL`), tests in `tests/test_localisation.c`; Python twins `laptop/localisation/mcl.py`; golden vectors `laptop/localisation/export_vectors.py` → `components/localisation/tests/data/run11_vectors.bin`.

**Interfaces (produces):**
```c
typedef struct { loc_pose_t pose; float cov[3][3]; float score; int matched; bool accept; uint32_t us; } loc_result_t;
int  loc_init(const loc_map_t *map);
void loc_reset(loc_pose_t start);                 // MCL: spawn particles around start
void loc_localise(const loc_pt_t *body, int n, loc_pose_t guess, loc_pose_t odom_delta, loc_result_t *out);
const char *loc_method_name(void);
```
NDT = port of `ndt_register` (Gauss-Newton, step clamp 0.1 m / 0.05 rad, 30 iterations, inlier Mahalanobis² < 9.21, accept if inliers ≥ 50 % and condition ≥ 0.1); covariance = inverse Hessian scaled by residual. ICP = point-to-line to map points via cell index (gate 0.25 m), accept if matched ≥ 50 % and RMSE ≤ 0.08 m. MCL = 200 particles, motion noise 5 cm + 10 %/2° + 10 %, likelihood-field weights (beam skip below 0.3 m / above 2.5 m), low-variance resample when N_eff < N/2; AMCL = KLD sampling (bin 0.1 m/10°, ε 0.05, z 0.99, 50..400 particles) + random injection when short-term weight avg < 0.5 × long-term. MCL pose = weighted mean (circular yaw), cov = weighted spread; accept if spread < 0.15 m and avg weight above floor.

- [ ] Tests: `test_ndt_matches_python` / `test_icp_matches_python` (golden vectors: ≤ 1 cm, ≤ 0.5°), `test_empty_scan_rejected`, `test_ndt_yaw_wrap`, `test_mcl_converges` (synthetic room, 30 steps, error < 5 cm), `test_amcl_particle_count_shrinks`.
- [ ] Implement; host `ctest` green.
- [ ] Commit per method.

### Task 4: Gating, alignment, EV packing

**Files:** `components/localisation/{loc_gate.h,loc_gate.c,ev_sender.h,ev_sender.c}`, tests in `test_localisation.c`.

**Interfaces:**
```c
typedef struct { float max_jump_m, max_jump_rad, min_score; uint32_t lost_after_us; } loc_gate_cfg_t;
typedef struct { loc_pose_t map_T_odom; uint32_t last_ok_us; bool sending; int rejected_in_row; } loc_gate_t;
void loc_gate_init(loc_gate_t *g, loc_pose_t map_T_odom);
loc_pose_t loc_guess(const loc_gate_t *g, loc_pose_t odom);           // map_T_odom ⊕ odom
bool loc_gate_update(loc_gate_t *g, const loc_gate_cfg_t *c, loc_pose_t odom, loc_result_t *r, uint32_t now_us); // sets r->accept; true = send
void ev_pack(mavlink_message_t *msg, uint8_t sysid, uint8_t compid, uint64_t usec, loc_pose_t p, const float cov[3][3]);
```
EV covariance: 21-element upper triangle, indices 0 (xx), 1 (xy), 5 (x yaw), 6 (yy), 10 (y yaw), 20 (yaw yaw); z/roll/pitch (11, 15, 18) = 1e3; others 0.
- [ ] Tests: `test_gate_rejects_jump`, `test_gate_stops_after_2s`, `test_gate_resumes`, `test_align_ignores_odom_reset`, `test_ev_cov_layout`, `test_ev_yaw_wrap`.
- [ ] Commit.

### Task 5: Firmware glue, logging and upload, mission mode 4, per-method builds

**Files:** Create `main/scan_source.{c,h}` (move `scan_acquire()` out of `slam_bridge.c` unchanged; `void scan_source_acquire(scan_t *scan, int64_t *mid_us);`), `main/loc_task.{c,h}`, `main/loc_upload.h`; modify `main/main.c` (start `loc_task` when `CONFIG_LOC_ENABLED`), `main/mavlink_task.{c,h}` (`void mavlink_send_message(const mavlink_message_t *msg);`), `main/experiment_plan.c` (mode 4 = mode-3 square × `CONFIG_EXPERIMENT_SQUARE_LAPS` (4)), `main/experiment_task.c` (accept mode 4), `laptop/experiment_protocol.py` (`square-laps` → 4), `components/localisation/CMakeLists.txt` (sources by method, `EMBED_FILES ../../maps/${CONFIG_LOC_MAP_FILE}`), `Kconfig`, `scripts/prepare_experiment.py --loc`.

loc_task loop: wait for PX4 position + armed-or-ground; on the ground take 3 scans and run init search (±10° step 1°, ±0.3 m step 0.1 m, best NDT/field score) to set `map_T_odom`; then every scan: guess, localise, gate, send EV (timestamp = scan mid on ESP clock; PX4 converts via TIMESYNC), log record to a PSRAM ring (≤ 1200 records). After disarm: pause streaming, upload `LOC_PKT_SUMMARY/RECORD/END` ×3 repeats, resume.

- [ ] Verify each build: `prepare_experiment.py --stage rectangle --profile 8x8_15 --loc {ndt,icp,mcl,amcl} --build` → builds; record image size and static RAM.
- [ ] Host tests still green; `test_onboard_mission.py` gains `test_square_laps_waypoints` (18 waypoints, corners repeat 4×).
- [ ] Commit.

### Task 6: Laptop receive + evaluation + run sheet

**Files:** `laptop/localisation/loc_receive.py` (UDP → `results/localisation/<method>/<run>/{packets.bin,scans.npz,poses.csv,summary.json}`, `--replay`), `laptop/localisation/evaluate.py` (hovers from poses.csv phase/corner; ground_truth.csv `t,x,y,yaw`; floor→map transform `results/localisation/floor_to_map.json`; table + drift plots), `laptop/localisation/replay_onboard.py` (offline: feed a run's scans through the Python twins to sanity-check logs), `docs/localisation-runbook.md`, `qgc-params/urex-drone-ev-on.params`, `docs/localisation-results.md` (template).
- [ ] Tests: `test_receive_roundtrip`, `test_receive_with_gaps`, `test_hover_error`, `test_drift_slope` (synthetic 1 cm/min → 1.0), `test_lost_events`, `test_table_rows` (5 rows incl. odometry only).
- [ ] Commit.
