# Wall-direction heading Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** The ESP measures heading from the direction of straight walls in every ToF frame and sends it to PX4 EKF2 as yaw-only external vision.

**Architecture:** A pure-C module (`components/localisation/wall_heading.*`) does segment extraction and the filter and is tested on the host, including a replay that must match the Python reference (`laptop/localisation/wall_heading.py`, ported from the 2026-12-15 prototype) on three Vicon flights. A FreeRTOS task (`main/head_task.c`) feeds it every ToF frame and PX4's gyro rate, sends VISION_POSITION_ESTIMATE (yaw only) at 25 Hz and a 10 Hz state packet to the laptop, which records it.

**Tech Stack:** C11 / ESP-IDF v6.0.2 / FreeRTOS, MAVLink v2 (`components/mavlink`), host CMake tests (`components/localisation`), Python 3 (numpy, matplotlib, pyulog in `~/.venvs/vicon`).

**Spec:** `docs/superpowers/specs/2026-12-15-wall-heading-design.md`

## Global Constraints

- Angles: body headings clockwise from the nose (NED), degrees in the module API; directions are mod 180°.
- Sensor headings come from `tof_sensor_angle_deg()` (includes `TOF_RING_CAL`); the host code takes them as a parameter.
- Segment: centre rows 2-5, status 5 or 9, 300-2500 mm, ≥ 2 rows within 100 mm, median; point `(r + 0.037, r·tan(a_col))`, `a_col = π/8 − π/64 − col·π/32` (col 0 most clockwise); largest subset within 0.03 m of a line through two columns; ≥ 5 columns, rms ≤ 0.02 m, span ≥ 0.3 m.
- Filter constants: cluster 8°, reference ≥ 10 segments and ≥ 20 % of the largest, ≥ 20° apart; ASSOC 6°, CLIP 3°, K 0.01, KI 0.0002 (per segment), |rate| ≤ 0.3°/s, rate decays with τ 5 s after 2 s without a match.
- Send yaw only after references exist and a segment matched within the last 2 s; 25 Hz; `EKF2_EV_CTRL = 8`.
- Never build or flash with `CONFIG_NANOSLAM_EKF2_FEEDBACK` (that branch caused the hover resets).
- Commits: no Co-Authored-By trailer (user rule). Source `~/.espressif/tools/activate_idf_v6.0.2.sh` before `idf.py`.

## Review Focus

- No wall seen in the first hover (ring blocked, open space): no references → never sends; the drone flies on gyro as today. Test in Task 1.
- A blind sensor (all status 255, e.g. S7 in the Dec 15 hover) or a frame with < 5 valid columns: no segment, no crash. Test in Task 1.
- Directions near the 0°/180° seam (a wall at 179.5° vs reference 0.5°): innovation must be −1°, not 179°. Test in Task 1.
- Walls disappear mid-flight (long gap): rate stops being trusted, sending stops after 2 s, resumes on the next match without a jump. Test in Task 1.
- Disarm and re-arm without reboot (second mission): state from the first flight must not leak into the second. Test in Task 4 (head task resets the filter on arming).

---

### Task 1: `wall_heading` module (segment + filter) with host tests

**Files:**
- Create: `components/localisation/wall_heading.h`, `components/localisation/wall_heading.c`
- Modify: `components/localisation/CMakeLists.txt` (add `wall_heading.c` to `LOC_SOURCES`)
- Test: `components/localisation/tests/test_localisation.c` (existing CHECK/RUN harness)

**Interfaces:**
- Produces:
  - `typedef struct { float dir_deg; float span_m; float dist_m; int cols; } wh_segment_t;` (dir in body frame, mod 180)
  - `bool wh_segment(const int16_t dist_mm[64], const uint8_t status[64], float sensor_yaw_deg, wh_segment_t *out);`
  - `typedef struct { float cluster_deg, min_ref_count, min_ref_share, ref_sep_deg, assoc_deg, clip_deg, k, ki, rate_max_dps, stale_s, decay_tau_s; } wh_cfg_t;` `wh_cfg_t wh_default_cfg(void);`
  - `typedef struct { ... } wh_t;` with public fields `int nref; float ref_deg[4]; float corr_deg; float rate_dps; double t_last_match; uint32_t matched, seen;`
  - `void wh_init(wh_t *w, const wh_cfg_t *c);`
  - `void wh_seed_add(wh_t *w, float dir_deg);` (direction in the ψ frame, i.e. body dir + ψ)
  - `int wh_seed_finish(wh_t *w);` (returns nref)
  - `bool wh_observe(wh_t *w, double t_s, float dir_deg, float *innov_deg);` (dir in ψ frame without correction; advances time, returns matched)
  - `void wh_advance(wh_t *w, double t_s);` (applies rate, decay)
  - `bool wh_should_send(const wh_t *w, double t_s);`

- [ ] **Step 1: Write failing tests** in `test_localisation.c`, run with `RUN()`:
  - `test_wh_segment_face_on`: all 8 columns 1500 mm status 5 at sensor yaw 0 → returns true, `fabsf(wrap180(out.dir_deg - 90)) < 0.5`, `out.cols == 8`, `out.dist_m` ≈ 1.537.
  - `test_wh_segment_rejects_blind`: all status 255 → false.
  - `test_wh_segment_largest_subset`: columns 0-1 at 1180 mm, 2-7 at 1530 mm → true with `cols == 6`.
  - `test_wh_segment_slanted`: depths of a wall at 20° to the face (generate `r_c = d0 / (1 - tan(a_col)·tan(20°))`) → `dir_deg` within 0.5° of 110 (90 + 20).
  - `test_wh_seed_refs`: 30 segments at 10°, 30 at 100°, 3 at 40° → `wh_seed_finish == 2`, refs ≈ 10 and 100.
  - `test_wh_seam`: ref 0.5°, observe 179.5° → `innov ≈ +1.0` (ref − dir wrapped) and matched.
  - `test_wh_tracks_drift`: refs {0, 90}; observations every 0.05 s of a wall whose ψ-frame direction drifts at −0.1°/s for 100 s → final `|corr − 10| < 1.0`.
  - `test_wh_stale_stops_send`: after the last match at t = 10, `wh_should_send(w, 11.9)` true, `wh_should_send(w, 12.1)` false; `|rate|` at t = 20 smaller than at t = 12.
  - `test_wh_no_refs_never_sends`: no seed → `wh_should_send` false and `wh_observe` returns false.

- [ ] **Step 2: Run, verify they fail**
  Run: `cmake -S components/localisation -B /tmp/loc-build && cmake --build /tmp/loc-build && /tmp/loc-build/loc_tests`
  Expected: build error (no `wall_heading.h`).

- [ ] **Step 3: Implement** `wall_heading.c` following the Global Constraints exactly (algorithm = `segments()` and `run_filter()` in `laptop/localisation/wall_heading.py` from Task 2 / the scratch prototype). References: running doubled-angle mean per 8° cluster, then the keep rule. `wh_observe`: `wh_advance(t)`; `dm = dir + corr`; innovation to nearest ref (wrap180); if `|innov| ≤ assoc`: clip, `corr += k·innov`, `rate = clamp(rate + ki·innov)`, `t_last_match = t`.

- [ ] **Step 4: Run tests, verify pass** (same command; all `ok`).

- [ ] **Step 5: Commit** `git commit -m "localisation: wall-direction heading module + host tests" -- components/localisation/wall_heading.* components/localisation/CMakeLists.txt components/localisation/tests/test_localisation.c`

### Task 2: Python reference + Vicon scoring in the repo

**Files:**
- Create: `laptop/localisation/wall_heading.py`
- Create: `laptop/tests/test_wall_heading.py`

**Interfaces:**
- Consumes: run folders: `results/experiments/<run>` (telemetry.csv, tof.csv, events.jsonl), optional PX4 `.ulg`, optional `vicon.csv`.
- Produces:
  - `segments(tof_csv: Path, sensor_cal_deg: list[float]) -> list[tuple[float, float, int, float, float]]` (px4_t_s, body_dir_deg, sensor, span_m, dist_m)
  - `run_filter(segs, odom_t, odom_heading_deg, hover: tuple[float, float], land_t: float, **cfg) -> dict(T, C, refs)` (same constants as Task 1)
  - CLI: `python3 laptop/localisation/wall_heading.py <experiment dir> [--ulg F] [--vicon F --static-object X Y] [--out DIR]` → `<out>/wall_heading.csv` (`t, corr_deg, rate_dps, matched`) and, with Vicon, `summary.json` (`max_heading_deg`, `rms_heading_deg`, odometry row) and `wall_heading.png`.
  - Odometry: from the `.ulg` (`vehicle_local_position`, reset deltas removed) or from telemetry (resets = steps EKF2 velocity does not explain, > 0.06 m) — port `load_odometry`, `load_odometry_telemetry`, `host_to_px4_clock`, `load_phases`, `load_vicon`, `truth_frame`, `score` from scratch `liveB/laptop/localisation/live_replay.py` (commit c2fc8e2 + the 2026-12-15 telemetry fallback).
  - `SENSOR_CAL_DEG = [3.66, 3.80, 3.13, 2.51, 3.53, 3.25, 1.12, 2.91]`.

- [ ] **Step 1: Failing test** `test_segment_matches_c_cases`: the four segment cases of Task 1 give the same `dir_deg` (±0.01°) through `segments()` on a synthetic one-row tof.csv.
- [ ] **Step 2: Run** `python3 -m pytest laptop/tests/test_wall_heading.py -q` → fails (no module).
- [ ] **Step 3: Implement** by porting scratch `wallhead.py` (`per` calibration, defaults above) + the helpers listed.
- [ ] **Step 4: Run the test** → pass. **Run the three flights** and record the numbers:
  - `... wall_heading.py results/experiments/8x8_15hz_run3_20261215_124245 --vicon results/vicon/20261215-124216/vicon.csv --static-object -1.73 5.03` → rms 0.76 ± 0.02°, max 1.43 ± 0.05°.
  - Dec 10 runs 2 and 5 from `results/dataset/drone8_flight_dataset_20261211/runs/{39,40}_*` (`--ulg`, `--vicon`, static −1.05 5.06) → 1.49 / 3.05° and 4.89 / 7.51°.
- [ ] **Step 5: Commit** both files.

### Task 3: C replay and parity with the Python reference

**Files:**
- Create: `components/localisation/tests/wall_heading_replay.c` (host target `wall_heading_replay` in `CMakeLists.txt`)
- Modify: `laptop/localisation/wall_heading.py` (`--export FILE` writes the replay input; `--check-c TOOL` runs the C replay and compares)

**Interfaces:**
- Consumes: Task 1 API; Task 2 `segments` inputs.
- Produces: input file `WHIN` (little-endian): `char magic[4]="WHIN"; uint32 n; float hover0, hover1, land; n × { double t_s; float psi_deg; uint8 sensor, pad[3]; int16 dist[64]; uint8 status[64]; }` (frames sorted by t; psi = odometry heading at the frame time); output CSV to stdout: `t,corr_deg,rate_dps,matched` per frame after the hover.

- [ ] **Step 1: Failing check**: `--check-c` prints `PARITY FAIL` until the tool exists.
- [ ] **Step 2: Implement** the replay: per frame `wh_segment` with sensor yaw = nominal + `SENSOR_CAL_DEG[sensor]`; seed during `[hover0 + 0.5, hover1]`, `wh_seed_finish` at the first frame after `hover1`; then `wh_observe`.
- [ ] **Step 3: Verify parity** on all three runs: `max |corr_C − corr_py| < 0.05°` and identical reference count. Expected output: `PARITY OK run3 ... run2 ... run5`.
- [ ] **Step 4: Commit.**

### Task 4: Head task on the ESP

**Files:**
- Create: `main/head_task.c`, `main/head_task.h`
- Modify: `main/tof_task.c`, `main/tof_task.h` (frame hook), `main/main.c` (init + start, core 1, priority below tof), `main/CMakeLists.txt`, `components/localisation/Kconfig`

**Interfaces:**
- Consumes: Task 1 API; `tof_sensor_angle_deg()`; `mavlink_get_state()` (`yawspeed`, `att_boot_ms`, `heading`, `armed`, `x`, `y`, `z`, `q`); `experiment_status()` / mission phase; `ev_pack()` + the existing MAVLink send path used by `loc_task.c`.
- Produces:
  - `void tof_set_frame_hook(void (*hook)(const tof_record_t *r));` called in the tof task for every frame (after the record is built, before the queue send).
  - Kconfig `HEAD_ENABLED` (bool, default n), `HEAD_SEND` (bool, default y; n = logging-only flight A), `HEAD_YAW_STD_CDEG` (int, default 50 = 0.5°).
  - `void head_task_init(void); void head_task(void *arg);` and `head_state_t head_get_state(void)` for Task 5 (`esp_us, psi_deg, corr_deg, rate_dps, nref, ref_deg[2], matched, seen, sending`).

- [ ] **Step 1:** Hook + task skeleton build: `idf.py build` with `HEAD_ENABLED=y` passes; with `n` the binary is unchanged in behaviour (hook null).
- [ ] **Step 2:** Behaviour (implement): ψ = integral of `yawspeed` over PX4 `att_boot_ms` steps (skip steps > 0.2 s), set to EKF2 `heading` at the moment the first hover starts; on arming `wh_init` (Review Focus: re-arm); seed while the mission is in DWELL corner 0 (after 0.5 s), finish when it leaves; each frame: `wh_segment` → `wh_observe(dir + ψ)`; every 40 ms: if `HEAD_SEND && wh_should_send` → `ev_pack(yaw = ψ + corr, x/y/z = EKF2's, cov xx = yy = 1e3, yaw var = (HEAD_YAW_STD_CDEG/100 °)²)`.
- [ ] **Step 3:** Build passes with `-Wall`; check RAM: frame queue 32 × `tof_record_t` fits (log `heap_caps_get_free_size` once at start).
- [ ] **Step 4: Commit.**

### Task 5: State packet, laptop recording, experiment build

**Files:**
- Modify: `main/head_task.c` (10 Hz UDP packet to the telemetry destination via the existing wifi send helper), `laptop/experiment_protocol.py` (parse type byte `0x48`), `laptop/run_experiment.py` (write `head.csv`), `scripts/prepare_experiment.py` (`--head`, `--head-log-only`)
- Test: `laptop/test_protocol.py` (round-trip of the HEAD packet)

**Interfaces:**
- Packet (packed, little-endian): `uint8 type=0x48; uint8 drone_id; uint32 boot_id; uint64 esp_us; float psi_deg, corr_deg, rate_dps, ref0_deg, ref1_deg; uint8 nref, sending; uint32 matched, seen;`
- `head.csv` columns: `host_receive_ns,esp_us,psi_deg,corr_deg,rate_dps,ref0_deg,ref1_deg,nref,sending,matched,seen`.
- `prepare_experiment.py --stage rectangle --profile 8x8_15 --head [--head-log-only]` → `CONFIG_HEAD_ENABLED=y`, `CONFIG_HEAD_SEND=n` with `--head-log-only`; refuses `--profile off`; directory suffix `-head` / `-headlog`; never sets `NANOSLAM_EKF2_FEEDBACK`.

- [ ] **Step 1: Failing test** `test_head_packet_roundtrip` (pack in Python with the struct above, `parse_head()` returns the same values).
- [ ] **Step 2: Implement** parse + recording + build flags.
- [ ] **Step 3: Verify**: test passes; `python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --head-log-only --build` builds.
- [ ] **Step 4: Commit.**

### Task 6: Bench check, parameters and flight runbook

**Files:**
- Create: `docs/wall-heading-runbook.md`
- Modify: `qgc-params/` (new file after the user saves params)

- [ ] **Step 1:** Write the runbook: flash `-headlog` build; PX4 `EKF2_EV_CTRL = 8`, `SENS_FLOW_SCALE = 0.88`, `SENS_FLOW_MINHGT = 0.0`; bench check with the `-head` build (drone in hand, Vicon not needed): `listener estimator_status_flags` → `cs_ev_yaw: True`, `cs_opt_flow: True`, `cs_ev_pos: False`; `listener vehicle_local_position` shows no xy reset when sending starts. Flight A (logging only) and Flight B (sending), clear start box, today's rectangle; scoring command (Task 2 CLI on the run + Vicon log; compare onboard `head.csv` corr with the replay).
- [ ] **Step 2:** Pass criteria copied from the spec: B worst heading ≤ 1.5°, landing better than flow + gyro.
- [ ] **Step 3: Commit.**
