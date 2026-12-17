# Localisation experiment: all commands (drone 6, 17 Dec)

Every command starts in `~/cde1302/urex-nanoslam`.
Suggested order: **block 1 → 3** (same firmware, PX4 change only) **→ 2 → 4 → 5 → 6**.

## PX4 parameter check (from 18 Dec)
`run_experiment.py --execute` now reads `EKF2_EV_CTRL`, `EKF2_EVA_NOISE` and `SENS_FLOW_SCALE` from
PX4 (through the drone) and **does not send the mission** if they are wrong for the test, printing
which ones and the params file to load. The drone re-checks them before arming. This needs firmware
built from the `localisation-tests` branch: **rebuild and reflash every build** (old firmware is
refused unless `--skip-param-check`). On 17 Dec all 9 block 3 flights flew with `EKF2_EV_CTRL` 0.

- `--ev auto` (default): what the flashed build sends. loc build = 9 + EVA 0.32 rad (18.33 deg in
  QGC); head build = 8 + EVA 0.05 rad (2.86 deg).
- `--ev off`: flow only (`EKF2_EV_CTRL` 0), for block 1 flown with the MCL build.
- `SENS_FLOW_SCALE`: from `config/px4_expected.json` (drone 6 = 0.90); `--flow-scale X` overrides.
- Params files (QGC > Parameters > Tools > Load from file, then reboot): `qgc-params/urex-drone-ev-off.params`,
  `urex-drone-loc-ev-on-v116.params`, `urex-drone-head-ev-yaw-v116.params` (EV parameters only).

## Once per session (separate terminals, leave running)
```
python3 laptop/vicon/vicon_logger.py
caffeinate -d
python3 laptop/vicon/vicon_where.py --start -2.621 3.718
```

## Build ahead (optional, spare terminal, drone not needed)
```
. ~/cde1302/esp-idf-6.0.2/export.sh
for b in head-d6 loc-mcl-vicon10run2-startmap-d6b loc-amcl-vicon10run2-startmap-d6b loc-icp-vicon10run2-startmap-d6b; do idf.py -B build-experiments/rectangle-8x8_15-$b -D SDKCONFIG=build-experiments/rectangle-8x8_15-$b/sdkconfig build || break; done
```

## Flashing (once per block, drone on USB)
Load ESP-IDF once in the flashing terminal: `. ~/cde1302/esp-idf-6.0.2/export.sh`. Each block below has its full flash command. `Ctrl-]` exits the monitor; then unplug.

## Block 1: flow only
- QGC: load `qgc-params/urex-drone-ev-off.params` (`EKF2_EV_CTRL` 0), reboot

Flash:
```
idf.py -B build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6 -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig -p /dev/cu.usbmodem3101 flash monitor
```
Fly:
```
python3 laptop/run_experiment.py --mode goto --target 3.990 1.050 --drone-id 6 --ev off --execute
python3 laptop/run_experiment.py --mode goto --target 0.021 2.995 --drone-id 6 --ev off --execute
python3 laptop/run_experiment.py --mode goto --target 1.462 1.541 --drone-id 6 --ev off --execute
```

## Block 3: MCL, accurate map
- No reflash (same firmware as block 1). QGC: load `qgc-params/urex-drone-loc-ev-on-v116.params` (EV_CTRL 9, EVA_NOISE 0.32), reboot

Fly:
```
python3 laptop/run_experiment.py --mode goto --target-map 4.498 1.077 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 0.529 3.022 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 1.970 1.568 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-viconroom-start-d6/sdkconfig --drone-id 6 --execute
```

## Block 2: wall heading
- QGC `EKF2_EV_CTRL` 8, `EKF2_EVA_NOISE` 0.05, reboot

Flash:
```
idf.py -B build-experiments/rectangle-8x8_15-head-d6 -D SDKCONFIG=build-experiments/rectangle-8x8_15-head-d6/sdkconfig -p /dev/cu.usbmodem3101 flash monitor
```
Fly:
```
python3 laptop/run_experiment.py --mode goto --target 3.990 1.050 --drone-id 6 --no-loc-receive --execute
python3 laptop/run_experiment.py --mode goto --target 0.021 2.995 --drone-id 6 --no-loc-receive --execute
python3 laptop/run_experiment.py --mode goto --target 1.462 1.541 --drone-id 6 --no-loc-receive --execute
```

## Block 4: MCL, SLAM map
- QGC as block 3 (EV_CTRL 9, EVA_NOISE 0.32), reboot

Flash:
```
idf.py -B build-experiments/rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b/sdkconfig -p /dev/cu.usbmodem3101 flash monitor
```
Fly:
```
python3 laptop/run_experiment.py --mode goto --target-map 4.663 0.961 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 0.887 3.076 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 2.521 1.591 --sdkconfig build-experiments/rectangle-8x8_15-loc-mcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
```

## Block 5: AMCL, SLAM map
- QGC as block 3

Flash:
```
idf.py -B build-experiments/rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b/sdkconfig -p /dev/cu.usbmodem3101 flash monitor
```
Fly:
```
python3 laptop/run_experiment.py --mode goto --target-map 4.663 0.961 --sdkconfig build-experiments/rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 0.887 3.076 --sdkconfig build-experiments/rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 2.521 1.591 --sdkconfig build-experiments/rectangle-8x8_15-loc-amcl-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
```

## Block 6: ICP, SLAM map (fly last, pilot ready)
- QGC as block 3

Flash:
```
idf.py -B build-experiments/rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b/sdkconfig -p /dev/cu.usbmodem3101 flash monitor
```
Fly:
```
python3 laptop/run_experiment.py --mode goto --target-map 4.663 0.961 --sdkconfig build-experiments/rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 0.887 3.076 --sdkconfig build-experiments/rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
python3 laptop/run_experiment.py --mode goto --target-map 2.521 1.591 --sdkconfig build-experiments/rectangle-8x8_15-loc-icp-vicon10run2-startmap-d6b/sdkconfig --drone-id 6 --execute
```

## After every flight
```
python3 laptop/localisation/experiment_table.py
```
If the localisation log didn't arrive (drone still powered, not re-armed):
```
python3 laptop/localisation/loc_receive.py --once --drone-ip 10.25.87.2
```

## Each flight, in order
1. Drone in the start box; `vicon_where` reads about x −2.62, y +3.72, same yaw as before. Flow sensor pen mark OK.
2. Power on, wait ~20 s. Pilot ready (blocks 2–6: a bad fix moves PX4 and the drone follows).
3. Run the command (each cross 3 times per block: T1, T2, T3, then repeat).
4. Wait for `DONE` and the saved localisation log; run `experiment_table.py`.
