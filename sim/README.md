# Three-drone map merge: tests on real flights and in the simulator

The merge itself is `components/teammerge` (C, runs on each drone). This folder
builds it for the laptop and drives it from Python.

Build the library (once, and after changing any C file or `config/map_config.h`):

```
cmake -S sim -B sim/build -DCMAKE_BUILD_TYPE=Release
cmake --build sim/build
```

On this Mac, put `SDKROOT=/Library/Developer/CommandLineTools/SDKs/MacOSX26.5.sdk`
in front of both commands (the default SDK 27 fails to link).

Real flights from one session replayed as separate drones (runs 18-20,
21/23/24, 39/40; 39/40 checked against Vicon):

```
python sim/replay_flights.py ../drone8_flight_dataset_20261211
```

Three drones in the simulator (github.com/akash6001/SAFMC_personal, any
checkout; the simulator's files are not changed):

```
python sim/teammerge_sim.py --sim /path/to/SAFMC_personal --seeds 0-9 --set loc.method=odom
```

ToF errors default to values measured on drone 8 (`--tof measured`):
range noise 0.0063 x distance and +12 mm bias from the bench captures in
`common/tof_bench_calibration`, and 0.1 % outliers from flights 18-40.
Missed readings and the grazing-angle model stay at the simulator's values
(not measured). `--tof sim` uses the simulator's own defaults (0.008 + 0.012
x distance, 1 % outliers), which are about three times noisier.

`--set` takes any simulator setting and wins over `--tof`. Each drone runs three merges side by
side: start poses only, online filter, and smoothed (the one to record).
The column to judge the merge by is "drone-to-drone": a teammate keyframe's
position relative to this drone's nearest keyframe, against the truth. A
drone's own drift ("own kf err") is not something the merge can fix.

"chip ms/pose" predicts ESP32-S3 ICP time from counted point-pair distance
checks: 192 ms per million checks + 15 ms per match, fitted to the logged
in-flight passes of runs 18-40 (median error 12 %, worst 36 %).

Map resolution: `config/map_config.h` (`MAP_RES_M`), see the comment there.

The drones' own firmware code, two simulated drones with 20 % radio loss
(about 70 s), and the data for the drone's start-up self-test:

```
sh sim/firmware_host/run.sh ../.venv/bin/python
python sim/make_selftest.py ../drone8_flight_dataset_20261211
```

Run `make_selftest.py` after any change to the merge, the ICP or the scan
projection, and then rebuild the firmware.

Wall heading of the team build (`--head`), replayed on the flights that have
Vicon (needs `pip install pyulog`):

```
python sim/replay_heading.py ../drone8_flight_dataset_20261211
```

Open loop, 2026-12-16: 2.2 -> 2.4 deg rms on flight 39 and 3.5 -> 4.0 on
flight 40, so no gain is shown on these two. Flight 40 started next to clutter.
On flight 39 the result depends on which seconds of the hover the wall
directions are taken from: moving them by 0.5 s gives 1.5 to 3.2 deg.
