# Localisation flights, 8 Dec 2026

Drone 8, onboard MCL against a tape-measured room map, fused into PX4 EKF2 (EV on).

## Result

| | Start of day | End of day |
|---|---|---|
| Landing error (EKF2 estimate vs tape) | 35 cm (optical flow only) | **4–19 cm, mean 11 cm over 5 flights** (MCL, EV on; includes floor skid) |
| Heading drift seen by flow alone | up to 28° in 4 min | tracked by MCL and corrected through EV yaw |
| Mission | 2 × 2 m square, 4 laps | 3 × 5 m loop, 2 laps, completes every time |
| Scans matched | 23 % (NDT) | ~81 % (MCL) |
| EV fused | 0 % | 91–94 % of the flight |

Final setup flown 5 times in a row: 8, 4, 9, 19, 17 cm (**mean 11 cm, SD 6 cm**). Most of it is a sideways skid on the floor after touchdown, not localisation.

## Flights

| Time | Setup | Landing (tape) | Estimate error | Outcome / lesson |
|---|---|---|---|---|
| 11:06 | NDT, EV off, 2×2 ×4, SLAM map | 16.5 cm right | 17 cm (flow) | ground init 0.43 m off |
| 12:22 | MCL, EV off, 2×2 ×4, tape map | 26 fwd, 25 right | flow 35 cm, MCL 14 cm | flow heading drifted 28°, MCL tracked it |
| 13:59 | MCL, EV on | not measured | – | EKF2 never fused EV (poses only every 400 ms) |
| 14:28 | MCL, EV on, 25 Hz stream | 62.5 fwd, 3 right | 24 cm | EV fused 39 %, 9 restarts; home followed a correction |
| 15:05 | MCL, EV on, 3×5 | aborted at a corner | – | corner never settled: EKF2 copied MCL noise (stream over-trusted) |
| 15:18 | MCL, EV on, 3×5 ×2 | 42 behind, 75.5 right | ~98 cm | cardboard ends guessed wrong, 1 m forward slide |
| 15:28 | MCL, EV on, 3×5 | pilot took over | – | loop rotated 4° (missed heading reset); near left wall |
| 16:00 | MCL, EV on, corrected map | 1 fwd, 30 right | 23 cm | sideways unobservable at the old box; landing drift |
| 16:20 | MCL, 3×5 ×1 | 10 fwd, 26 right | 13 cm (flow) | init failed: left wall just past the 2.5 m ToF limit |
| 16:41 | MCL, EV on, new box, corner start ×2 | 12.5 fwd, 17 right | **8 cm** | hard touchdown 0.54 m/s shifted it |
| 16:56 | same, landing crawl below 0.2 m | 7.5 fwd, 12.5 left | **4 cm** | touchdown still 0.53 m/s |
| 17:11 | same, crawl the whole descent (0.2 m/s) | 0 fwd, 12.5 right | **9 cm** | soft touchdown 0.21 m/s |
| 17:28 | same | 5 fwd, 11 left | **19 cm** | soft; came down within ~1 cm, then skidded 12 cm on the floor |
| 17:42 | same + touchdown motor cut | 6 fwd, 14 right | **17 cm** | cut fired but 1.75 s after contact (EKF2 vz jitter on the floor) |

Logs: `results/localisation/{ndt,mcl}/<run>/`, PX4 logs in `~/Documents/QGroundControl/Logs/Dec08/`.

## What we changed

**Firmware (ESP32)**
- In-air init: first fix in the settled first hover (6 s), 5 scans stacked, ±0.4 m / ±10° search. The map is at 0.5 m, so the ground sees too little.
- Odometry from EKF2's jump-free position instead of integrated velocity (that drifted 0.5 m).
- Vision stream at 25 Hz (EKF2 needs EV < 200 ms apart, `EV_MAX_INTERVAL`), carried forward on velocity between scans, up to 10 s.
- Stream variance × 10 (each fix is sent ~10 times), floors 10 cm / 2°.
- MCL re-seeded around the predicted pose after 5 rejections in a row.
- Mission: laid out from the start box's map pose once EKF2 is in the map frame; home moves only for the first frame switch.
- Takeoff climb 0.5 m/s (was 0.2).
- Mission mode 5: laps flown from the back-left corner; lap count per mission (`--laps`).
- Log re-send command (CMD_LOC_UPLOAD); upload no longer waits for fresh sensor data.
- Touchdown motor cut (`CONFIG_EXPERIMENT_TOUCHDOWN_DISARM`, default on): in PX4 LAND, EKF2 height < 3 cm above takeoff and |vz| < 5 cm/s for 0.3 s → forced disarm. PX4's land detector took > 1.4 s, and the drone skidded ~12 cm at near-hover thrust (17:28).

**Laptop**
- `run_experiment.py` starts `loc_receive.py` itself; `--laps`, `--start corner`; timeout scales with the loop.
- `localisation/replay.py`: replays a flight log through all four methods (the firmware's own C code).
- `localisation/measured_map.py`, `fit_walls.py`, `anchor_map.py`: maps from tape, straightened, anchored.
- `prepare_experiment.py --loc-map room --loc-start FWD RIGHT`.

**Map:** `maps/room_measured.json`, tape-measured from the start box. Right side from the 15:50 sketch.

**PX4 (QGC):** `EKF2_EV_CTRL 9`, `SDLOG_PROFILE 129`, level horizon, `MPC_LAND_SPEED 0.5`, `MPC_LAND_ALT3 1.0`, `MPC_LAND_CRWL 0.2`, `LNDMC_TRIG_TIME 0.3`.

## What we learned

- **The map decides accuracy.** The SLAM map was 6–14 cm off everywhere (flow scale 2.3 %, shift 10 cm). Guessed object ends slid MCL 1 m. Tape measurements fixed both.
- **Only the ends of objects fix position along them.** Walls and panels give the distance to them, not the position along them.
- **ToF range is 2.5 m.** Any spot where fewer than two perpendicular surfaces are within 2.5 m (the old start box, the front half of the 2×2 square) cannot be localised.
- **Drone 8's gyro heading drifts** (6–28° per flight, compass off). MCL sees it; flow alone does not. Heat is not proven (warmer flights drifted less).
- **EKF2 is strict about vision input:** samples < 200 ms apart, and each sample counts as independent.
- **MCL/AMCL beat NDT/ICP here:** 80–89 % of scans matched vs 27–38 %. ICP/NDT need a good starting guess.
- **The last landing error is a floor skid, not localisation:** at 17:28 the drone came down within ~1 cm, then skidded 12 cm in the 1.4 s before PX4 cut the motors.
- **Takeoff and landing move the drone where nothing can see it:** ~10–20 cm slide on takeoff (tilt + ground effect), shift on touchdown and while the motors spin down.

## Repeatability

Five flights (16:41–17:42) ran with the final setup: 8, 4, 9, 19, 17 cm, mean 11 cm, SD 6 cm. Init, EV fusion (91–94 %) and mission completion repeated every time; the landing number is dominated by the floor skid. These five were not fully controlled (box by eye, parameters changed between some), so treat them as a first estimate.

**What changed between flights today, and must be fixed next time**

| Factor | Today | Make it repeatable |
|---|---|---|
| Start box and nose direction | moved once, placed by eye | tape marks for the box corners and a nose line; photo before each flight |
| Room | object removed, chairs → cardboard | photo the room each session; any change → re-measure before flying |
| PX4 parameters | changed between flights | save a `.params` file per session (`qgc-params/`) and note its name per run |
| Firmware | rebuilt many times | one build per session; note the git commit per run |
| Drone temperature | cold after lunch vs warm | same warm-up each time (e.g. power on, 5 min, then fly) |
| Battery | not recorded | note the voltage at takeoff |
| Landing measurement | tape, by eye | mark the touchdown spot under the drone's centre, then tape from the box marks |

**Per-run record (add to `results/localisation/runs.csv`):** time, firmware commit, params file, map file, start box, mission (size, laps), battery voltage, landing forward/right/heading, notes.

**Target:** 5 flights with an identical setup, then report the mean and spread of the landing error, not a single best flight.

## Next time

1. ~~Softer landing~~ done 17:11: `MPC_LAND_ALT3 1.0`, `MPC_LAND_CRWL 0.2` (QGC allows 0.1 steps): touchdown 0.21 m/s.
2. **Touchdown motor cut:** raise the stillness threshold from 5 to 10 cm/s (EKF2 vz jitters 5–7 cm/s on the floor; descent is 14–20 cm/s) so the cut fires ~0.3 s after contact, not 1.75 s. Grippy feet as well if it still slides.
3. **Controlled repeatability set:** 5 flights with everything in the table above fixed; score the position just before touchdown (overhead video or floor mark) separately from the resting spot.
4. **Fly AMCL** with EV on once (matched 89 % in replay, never flown).
5. **In-flight ground truth:** tape marks under the corners plus overhead video, or AprilTags, for corner errors, not just the landing.
6. **Downward rangefinder:** its raw reading drops to 0.02 m below ~38 cm. Check its minimum range.
7. **Gyro heat bench test:** `SDLOG_MODE 2`, `IMU_GYRO_CAL_EN 0` (test only), cold start, 15 min still, then a fan.

## How to fly the current setup

```bash
source ~/.espressif/tools/activate_idf_v6.0.2.sh
python3 scripts/prepare_experiment.py --stage rectangle --profile 8x8_15 --loc mcl --loc-map room --loc-start 0 -1.5
idf.py -B build-experiments/rectangle-8x8_15-loc-mcl-room-start \
       -D SDKCONFIG=build-experiments/rectangle-8x8_15-loc-mcl-room-start/sdkconfig -p /dev/ttyACM0 flash
python3 laptop/run_experiment.py --mode square-laps --start corner --width 3 --length 5 --laps 2 --drone-id 8 --execute
```

Drone on the box 1.5 m left of run 11's box, nose forward. Flash with QGC closed and the ESP's USB plugged in; fly on battery.
