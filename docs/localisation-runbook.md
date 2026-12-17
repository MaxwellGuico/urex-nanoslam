# Localisation flights: run sheet

Drone 8. Map = run 11 (`maps/run11_*.bin`, PX4 NED of run 11). One firmware per method:
NDT, ICP, MCL, AMCL. Order: NDT first, end to end, then ICP, MCL, AMCL on the same steps.

Per method: **1 check flight (EV off) → if it passes, 2 fused flights (EV on).**
The check flights fly on optical flow alone, so together they are the odometry-only baseline.

## Once, before the first flight

1. **Wi-Fi credentials.** `config/sdkconfig.secrets` holds `CONFIG_WIFI_SSID` and
   `CONFIG_WIFI_PASSWORD` (gitignored, already created from your old sdkconfig).
   `prepare_experiment.py` refuses to prepare a build without it.
2. **Start box.** Put it where run 11 took off, nose the same way as run 11. The firmware
   searches ±0.2 m / ±10° around run 11's first pose (north −0.058 m, east −0.249 m,
   heading 3.9°; `CONFIG_LOC_START_*`).
3. **Floor grid → map.** Tape the 1 m squares. Measure where the grid's origin and x axis
   sit in the map (tape measure to the walls; the walls are in `results/mapping/8x8_15hz_run11_*/map_overview.png`)
   and write `results/localisation/floor_to_map.json`:
   `{"x": <north m>, "y": <east m>, "yaw_deg": <grid x axis, degrees clockwise from map north>}`.
4. **Route.** 2 × 2 m square from the middle of its bottom edge (the start box), 4 laps,
   3 s hover at each corner, 0.5 m altitude, 0.3 m/s. It sits inside run 11's 3 × 5 m rectangle.
5. **Laptop firewall.** UDP 5009 open (log upload), as 5008 for mapping.
6. **Takeover.** Check that you can land or take over before any fused flight. A wrong
   vision pose moves PX4's estimate, and the drone follows it.

## Build and flash (per method)

```bash
source ~/.espressif/tools/activate_idf_v6.0.2.sh
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --loc ndt   # icp | mcl | amcl
idf.py -B build-experiments/rectangle-8x8_15-loc-ndt \
       -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-ndt/sdkconfig -p /dev/ttyACM0 flash monitor
```

All four are already built in `build-experiments/rectangle-8x8_15-loc-{ndt,icp,mcl,amcl}`.

**On the bench (props off), in the start box**, the monitor should show within a few seconds:

```
loc: ndt ready: map run11_ndt.bin (8360 B, 20x16 @ 0.50 m), start (-0.06, -0.25, 3.9 deg)
loc: init ok: map (-0.05, -0.24, 4.1 deg) score 0.9x, NNN points
loc: #12 ok n=140 score=0.9 (-0.05,-0.24,4.0) accept sent 9000 us
```

If it keeps printing `init: no match around the start box yet`, the box is off by more than
0.2 m / 10°, or the ToF ring isn't seeing the walls. Fix that before flying. Moving the drone
by hand should move the printed pose the same way.

## Check flight (EKF2_EV_CTRL = 0)

1. PX4 parameters: `qgc-params/urex-drone-7nov.params` as is (EV off).
2. Laptop, two terminals:
   ```bash
   python3 laptop/localisation/loc_receive.py
   python3 laptop/run_experiment.py --mode square-laps --width 2 --length 2 --drone-id 8 --execute
   ```
3. Film the flight so the hover positions can be read against the tape afterwards.
4. After landing the log arrives in `results/localisation/ndt/ndt_run<N>_<date>_<time>/`.
   Fill in `ground_truth.csv` (one row per hover, prefilled with the hover times;
   x, y in floor-grid metres).
5. Verdict:
   ```bash
   python3 laptop/localisation/evaluate.py check results/localisation/ndt/<run>
   ```
   Pass = every hover ≤ 15 cm and no accepted jump > 0.3 m. Also check `overview.png`:
   the method's path should follow EKF2's.
6. Add the run to `results/localisation/runs.csv` with `ev` = `off`.

If it fails: look at `records.csv` (`status_name`, `score`), tune, re-check. A failed method
still goes in the table.

## Fused flights (EKF2_EV_CTRL = 9), 2 per method

1. Load `qgc-params/urex-drone-ev-on.params` in QGC (only `EKF2_EV*` change). Reboot PX4.
   Vision noise floors stay at PX4's 0.1 m / 0.1 rad for now.
2. Power on in the start box. The ESP sends poses before arming once `init ok` is printed, so
   EKF2 takes the map frame on the ground (QGC local position jumps to about (−0.06, −0.25)).
   **Go/no-go before arming:** the monitor shows `accept sent` on recent scans. If it shows
   only rejects, don't take off: EKF2 is on flow alone.
3. Fly as above, fill `ground_truth.csv`, and add the run to `runs.csv` with `ev` = `on`.
4. **EKF2_EV_DELAY.** Poses carry the scan time on the ESP clock, which PX4 converts through
   TIMESYNC. In the PX4 log, `vehicle_visual_odometry.timestamp − timestamp_sample` should
   be about `latency_ms_median` in `summary.json`. If it is about 0 instead (no time
   sync), set `EKF2_EV_DELAY` to `latency_ms_median`.
5. Back to EV off (`EKF2_EV_CTRL 0`) before the next method's check flight.

## Results

```bash
python3 laptop/localisation/evaluate.py table     # reads results/localisation/runs.csv
```

This writes `results/localisation/results.md`, `results.csv` and `drift.png`. Copy the table
into `docs/localisation-results.md` and write the recommendation.

`runs.csv`:

```
method,run,ev
ndt,ndt_run1_20261208_101500,off
ndt,ndt_run2_20261208_103000,on
ndt,ndt_run3_20261208_104000,on
```

## What each flight logs

`records.csv`, one row per scan (about 2.3/s): EKF2 pose, odometry, guess, method pose,
covariance, score, accept/sent, time per scan, latency, mission phase and corner.
`scans.npz`: the raw scans. `summary.json`: accept %, time per scan (median and max),
RAM (internal vs PSRAM), and the init result.

## Go-to flights (map accuracy test, added 2026-12-17)

Mission mode 6 flies to one point, hovers 5 s there and lands there. The first hover
(6 s) is the localisation init, as in square-laps.

```bash
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --loc mcl --loc-map viconroom
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --loc mcl --loc-map <slam_prefix> \
        --loc-start-map <N> <E> <YAW_DEG> --name slam
python3 laptop/run_experiment.py --mode goto --target-map <N> <E> \
        --sdkconfig build-experiments/<build>/sdkconfig --drone-id 8            # preview; add --execute
```

- `--target FWD RIGHT` gives the target relative to the start box instead.
- SLAM maps (`*_maps.json` source is a `.npz`) build with `CONFIG_TOF_RING_CAL` off, because
  the laptop projects them with the nominal sensor angles. Measured maps keep it on.
  `--ring-cal on|off` overrides.
- A map outside the run 11 / room frame needs `--loc-start-map` (the mapping run's first
  pose for a SLAM map); `maps/<prefix>_measured.json` maps take their start box from it.
- PX4 on the patched v1.16.0 firmware: `qgc-params/urex-drone-loc-ev-on-v116.params`
  (EV_CTRL 9, EVA_NOISE 0.32). `urex-drone-15dec2026.params` has EV_CTRL 8 (yaw only),
  which ignores the localisation position.
- `maps/viconroom_*` (accurate map) is built from `maps/viconroom_measured.json`; the
  left-wall recess and any partition are not in it. Keep targets within ~2 m of a wall.
