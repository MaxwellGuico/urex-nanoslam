# Drone 8 calibration tasks

Drone 8, PX4 v1.16.0 (self-built, MicoAir743v2), 2026-12-14. Do the tasks in this order. Each task has a goal, the current value, the steps and a pass check.

Before every PX4 change: **Parameters → Tools → Save to file** into `qgc-params/`, so you can always go back.

| # | Task | Where | Time | Status (end of 2026-12-14) |
|---|---|---|---|---|
| 1 | Rangefinder | Bench (Vicon room if you can) | ~45 min | **Done**: +2 cm offset applied |
| 2 | Flow scale | Flight | ~30 min | Ready to fly (5.5 × 7.5 m path); not flown |
| 3 | Board level offsets | Bench + short hover | ~20 min | Bench check passed; hover not done |
| 4 | Gyro thermal calibration | Bench, cold start | ~1.5 h | **Done**: not needed, don't load |
| 5 | Gyro filters (notch) | Hover + log review | ~45 min | Not started (needs flying) |
| 6 | VL53L5CX sharpener | Bench | ~45 min | Not started |

## Progress on 2026-12-14

- **Firmware:** our PX4 v1.16.0 build with three local changes is flashed and stored in `px4-firmware/` (`.px4`, patch, README). Parameters saved as `qgc-params/urex-drone-14dec2026.params`.
- **Task 1, rangefinder:** reads ~2 cm short on the bench → `MAV_RNG_OFFSET = 0.02` (new parameter in our build).
- **Task 3, board level:** `SENS_BOARD_X_OFF = 0.5`, `SENS_BOARD_Y_OFF = 0.3` set. On a spirit-levelled surface: roll −0.1°, pitch +0.3° (pass, pitch at the limit). Note: QGC **Level Horizon** overwrites these two values.
- **Task 4, gyro thermal:** 30-min bench log. Gyro 0 (BMI088, the one PX4 uses) has no temperature reading, so PX4 can't apply thermal correction to it, and its yaw bias doesn't follow temperature anyway. Heat is **not** the cause of the in-flight heading drift. `TC_G_ENABLE = 0`, `IMU_GYRO_CAL_EN = 1`.
- **Task 2 prep:** new Vicon-room path 5.5 m forward × 7.5 m right, 1.5 m from every wall (start box 0.5 m forward of the Dec 10 spot). Vicon DataStream checked: `safmc_drone1` at 112 Hz, no occlusion.
- **RC fixed (not a numbered task):** ELRS sticks jittered and RC dropped out. Cause: stock PX4 1.16 starts `rc_input` on the RC port even when `crsf_rc` uses it, so both drivers read `/dev/ttyS5` (~38 % bad packets, two `input_rc` instances with different scaling). Our build no longer starts `rc_input` when `RC_CRSF_PRT_CFG = 300`, and the `crsf_rc` parser no longer freezes on a corrupted packet. After the fix: 0 bad packets, ~250 valid/s, one `input_rc`, `link_quality` 100. Settings: `RC_CRSF_PRT_CFG = 300`, `RC_PORT_CONFIG = 0`; receiver CRSF at 420000 baud.

**Next:** task 3 hover → task 2 flow-scale flight (expect `SENS_FLOW_SCALE` ≈ 0.88) → task 5 notch from a hover log (also the next place to look for heading drift) → task 6 on the bench.

---

## 1. Rangefinder: calibrate, then check against a measured height

> **Done 2026-12-14.** Bench, tape from the lens, fixed floor:
>
> | Real | Reading | Error |
> |---|---|---|
> | 0.30 m | 0.27 m | −3 cm |
> | 0.40 m | 0.38 m | −2 cm |
> | 0.50 m | 0.48 m | −2 cm |
> | 0.60 m | 0.58 m | −2 cm |
>
> Reads a constant **~2 cm short**, no scale seen. On the ground it reads a fixed **0.02 m** (too close to measure; matches `EKF2_MIN_RNG = 0.02`).
>
> **Applied:** new PX4 parameter **`MAV_RNG_OFFSET = 0.02`** (our v1.16.0 build, see `px4-firmware/`). It adds the offset to readings above 0.10 m, both in `DISTANCE_SENSOR` and in the flow message's distance. Readings ≤ 0.10 m (the 0.02 on the ground) are left as they are. Readings come in whole cm.
>
> **Check after flashing:** `listener distance_sensor -n 20` reads 0.02 on the ground and ~0.50 at 0.5 m from the lens.
>
> **Not done:** 0.7 and 1.0 m points; the Vicon-room floor and cameras on/off (step 6). Dec 10 suggested the sensor reads ~3 cm *high* in the Vicon room, so if the task 2 flight shows EKF2 height above Vicon, come back here.

**Goal:** the downward rangefinder reads the true height. On Dec 10 (Vicon run 5) it read **0.515 m when the drone was really at 0.483 m (~6.7% high)**. EKF2 uses this height for altitude and to turn flow into distance, so this error goes straight into the flow scale.

**Now:** no correction. The sensor is inside the flow module on TELEM 2 and sends its readings over MAVLink. PX4 has no offset or scale setting for a MAVLink rangefinder.

### Steps

1. **Find the module model** (label, or the order). Check whether its maker's tool has an offset or scale setting. If it doesn't, the correction goes into our PX4 build (two new parameters, a small change).
2. **Set up:** props off, battery in, drone level on boxes or a stand. If you're in the Vicon room, keep the markers on so Vicon gives the true height.
3. **Measure the true height** with a tape, from the **rangefinder lens** to the floor. Also write down the lens height when the drone sits on its legs.
4. **Read the sensor:** in QGC, **Analyze Tools → MAVLink Console**:
   ```
   listener distance_sensor -n 20
   ```
   Write down the average `current_distance` of the 20 samples.
5. **Repeat at 0.3, 0.4, 0.5, 0.7, 1.0 m.** Hover is 0.5 m, so take extra care there. The Dec 8 notes say the raw reading drops to 0.02 m below ~38 cm; the 0.3 m point checks this.
6. **Repeat on each floor you fly on** (Vicon room, Dec 8 room). In the Vicon room, do 0.5 m once with the Vicon cameras **on** and once **off**.
7. **Fit** `reading = scale × true + offset`:

   | Pattern | Meaning | Fix |
   |---|---|---|
   | Same cm error at every height | Offset | Offset only |
   | Error grows with height | Scale | Scale only |
   | Different per floor | Floor surface | Calibrate for the floor you fly on most |
   | Changes with Vicon cameras on | Camera infrared | Vicon room only: shield the sensor or correct for that room |

8. **Apply** the correction (maker's tool or the new PX4 parameters), reboot.

### Check

- Repeat 0.3, 0.5 and 1.0 m: reading within **±1 cm** of the tape.
- Hover in Position mode in the Vicon room: EKF2 height (`ned_z`) within ±1 cm of the Vicon height.

---

## 2. Flow scale: test `SENS_FLOW_SCALE` in flight

**Goal:** EKF2's distances match the real ones. Only do this **after task 1**, otherwise the rangefinder error ends up baked into the flow scale.

**Now:** `SENS_FLOW_SCALE = 1.0`. Dec 10 Vicon legs gave **0.918** (mean of 8 legs). The +2 cm rangefinder offset makes EKF2 distances ~4% longer at hover (0.535 vs 0.515 m), so expect **~0.88** (0.918 × 0.515 / 0.535). That is an estimate; set the value this flight measures.

### Steps

1. **Confirm the parameter exists** (QGC Parameters, search `SENS_FLOW_SCALE`). If it's missing, the 1.16 firmware isn't running.
2. **Position mode hover, 1 min**, at 0.5 m. Hands off the sticks. Check it holds position (no slow circling, no drift). This only proves the flow still works after the firmware change; it can't measure the scale.
3. **Scale flight:** the new Vicon-room rectangle, **5.5 m forward × 7.5 m right**, 1.5 m from every wall (`maps/viconroom_measured.json` → `path_1p5m`; plot: `results/vicon_path_1p5m.png`).
   - **Start box:** 0.5 m forward of the Dec 10 start box (1.5 m from the wall behind and 1.5 m from the bottom wall), nose towards the left wall. Path corners pass 1.09–1.19 m from the corner blocks.
   - Start the Vicon logger first (drone laptop on the hotspot, Tracker live):
     ```
     ~/.venvs/vicon/bin/python laptop/vicon/vicon_logger.py --datastream 172.20.10.2
     ```
     Check it shows `safmc_drone1` at ~110 Hz, occluded 0.
   - Vicon must see the drone on the ground before takeoff (zero point for height).
   - Fly with the same ToF profile, altitude and speed as Dec 10:
     ```
     python3 laptop/run_experiment.py --mode rectangle --start corner --length 5.5 --width 7.5 \
         --profile 8x8_15 --record-tof --drone-id 8 --execute
     ```
4. **Send the flight folder** to Claude. It computes, per leg, **Vicon length ÷ EKF2 length**. The mean is the new scale.
5. Set `SENS_FLOW_SCALE` to that value. Don't divide by the old value: it was 1.0 for this flight.

### Check

- Fly the 5.5 × 7.5 m rectangle once more: each leg within **±2%** of Vicon.
- Dec 10 showed forward legs (0.93) and sideways legs (0.905) differ. If that gap is still there, it is not a scale problem; check `SENS_FLOW_ROT` and the sensor mounting next.

**Optional bench check that PX4 applies the scale:** set `SENS_FLOW_SCALE` to 0.5, slide the drone over a textured floor, compare `listener sensor_optical_flow` (raw) with `listener vehicle_optical_flow` (scaled). The scaled `pixel_flow` should be about half. **Set it back afterwards.**

---

## 3. Board level offsets: X 0.5, Y 0.3, then a short hover

**Goal:** PX4 sees 0° roll and pitch when the drone is really level, so it doesn't drift in one direction.

**Now:** `SENS_BOARD_X_OFF = 0.5`, `SENS_BOARD_Y_OFF = 0.3` (were 1.19° / 1.20° from an earlier QGC Level Horizon). Bench check 2026-12-14 on a spirit-levelled surface: roll −0.1°, pitch +0.3° → pass. **Still to do: steps 4–5 (hover).** Running QGC Level Horizon again overwrites these values; only do it on a spirit-levelled surface.

### Steps

1. Save the parameters to a file first.
2. Set `SENS_BOARD_X_OFF = 0.5` and `SENS_BOARD_Y_OFF = 0.3`. Leave `SENS_BOARD_Z_OFF` at 0. **Reboot.**
3. **Bench check:** put the drone on a surface you've checked with a spirit level. In the MAVLink Console, run `listener vehicle_attitude` or watch the QGC artificial horizon. Roll and pitch should read **within ±0.3°**.
4. **Short hover:** 30–60 s in **Position mode** at 0.5 m, hands off, in a space with no draughts.
5. **Repeat in Stabilized mode** (3–5 s only, be ready on the sticks): the drone should drift slowly or not at all. A steady drift to one side means that axis is still off.

### Check

- In Position mode, roll and pitch while hovering both average near 0° (in the log: `vehicle_attitude`, or `roll_rad`/`pitch_rad` in our telemetry).
- If it drifts, change the matching axis by 0.2° at a time: X for a sideways drift (roll), Y for a forward/back drift (pitch). If the drift gets worse, go the other way. Re-test after each change.
- Do this on the same floor and with the same battery position every time: battery position shifts the balance.

---

## 4. Gyro thermal calibration: turn on `TC_G_ENABLE`

> **Result 2026-12-14 (log `log_0_2026-12-14-14-37-32.ulg`, 30 min bench, ToF ranging, fan at the end): don't load the generated `.params`; leave `TC_G_ENABLE = 0`.**
>
> 1. **It can't work on the gyro PX4 uses.** PX4 flies on gyro 0 (BMI088, `CAL_GYRO0_PRIO 50`; gyro 1 BMI270 is off, `PRIO 0`). The BMI088 gyro reports no temperature (NaN). With NaN, PX4 1.16's temperature compensation records the temperature but never applies the `TC_G0` offsets, so they would do nothing. The script also fitted gyro 0 against a different sensor's temperature (34–55 °C; the BMI088 chip ran 29–50 °C).
> 2. **Gyro 0's yaw bias doesn't follow temperature.** Yaw-rate bias, 1-min averages:
>
>    | Phase | Chip temp | Gyro 0 z bias |
>    |---|---|---|
>    | Warm-up | 45 → 50 °C | −0.08 … +0.05 °/s |
>    | Steady | 50 °C | −0.10 … +0.06 °/s |
>    | Fan | 50 → 30 °C | +0.02 … +0.05 °/s |
>
>    It wanders by about ±0.05 °/s even at a constant temperature (mostly logging noise), and cooling by 20 °C doesn't shift it. Over 50→30 °C the fit slope is −0.002 °/s per °C, i.e. ~0.01 °/s for the 5 °C seen in flight. The Dec 8 in-flight drift (~0.1 °/s) is **not** heat on gyro 0.
> 3. Gyro 1 (BMI270, off) does drift with heat: −0.12 °/s at 54 °C vs +0.02 °/s at 34 °C. Another reason to keep it off.
>
> **Undo the test settings:** `IMU_GYRO_CAL_EN = 1`. No gyro recalibration needed (nothing was loaded).
>
> **Next suspect for in-flight heading drift:** something that only happens in flight, e.g. motor vibration. Check it with the task 5 hover log.
>
> Also seen in this log: `MAV_RNG_OFFSET = 0.0`; set it to 0.02 (task 1).

**Goal:** stop the heading drift caused by the gyro warming and cooling. Dec 8: ~0.1°/s drift (−28° in 4 min), with IMU0 going from 41 °C on the ground to 36 °C in flight (prop wash cools it).

**Important:** `TC_G_ENABLE = 1` alone **does nothing**. It turns on the correction, but the correction values (`TC_G0_*`) have to be measured first. Without them it stays at zero.

**Now:** `TC_G_ENABLE = 0`. `SDLOG_PROFILE = 215` already has the **thermal calibration** log bit (bit 2) on.

### Method: from a log (recommended)

The built-in onboard calibration needs the board to start at **5–10 °C** and warm up by **24 °C** (`SYS_CAL_TMIN/TMAX/TDEL`). That's hard to reach here. Working from a log lets you start at room temperature.

1. **Cool the drone:** leave it in an air-conditioned room or a cool box for ~1 h. It needs to start **below the coldest in-flight temperature (~35 °C)**, ideally ≤ 25 °C.
2. **Set:** `SDLOG_MODE = 2` (log from boot), `IMU_GYRO_CAL_EN = 0` (stops the startup bias calibration hiding the drift). Leave `SDLOG_PROFILE = 215`.
3. **Power on and don't touch it at all.** The ToF ring must be ranging (it is the heat source). Leave it for **~20 min**, until the IMU temperature stops rising (~41–48 °C).
4. **Fan phase:** point a fan at it for ~5 min (like prop wash) so the log also covers cooling.
5. **Download the log** over USB (**Analyze Tools → Log Download**).
6. **Process it:**
   ```bash
   ~/.venvs/px4tools/bin/python ~/PX4-Autopilot/Tools/process_sensor_caldata.py <log>.ulg
   ```
   It writes a `.params` file with the `TC_G0_*` (and `TC_A0_*`) values, and plots so you can see whether the fit follows the data.
7. **Load** that `.params` file in QGC (Parameters → Tools → Load from file). It is long; wait until it has finished. Set **`TC_G_ENABLE = 1`** (leave `TC_A_ENABLE` and `TC_B_ENABLE` at 0: only the gyro is being fixed).
8. **Set `IMU_GYRO_CAL_EN` back to 1.** Reboot (thermal values are only read at startup).
9. **Redo the gyro calibration** in QGC (Vehicle Setup → Sensors → Gyroscope), drone still, then reboot. **Don't skip this.** PX4 subtracts both the thermal offset and the old `CAL_GYRO*_?OFF`. The thermal offset now carries the whole bias, so the old offsets (up to 0.004 rad/s ≈ 0.2°/s) would be subtracted twice.

This log also gives the result of the deferred IMU heat test: if heading moves with temperature in this log, the heat explanation is confirmed.

### Check

- Repeat steps 1–5 with `TC_G_ENABLE = 1`. Heading should now stay within **~±2°** over the whole warm-up and fan phase. Before the fix, expect about 0.1°/s of drift.
- Then a normal 4-min flight with EV off: heading drift should be well below the 28° seen on Dec 8.

---

## 5. Gyro filters: logging hover, then tune the notch

**Goal:** remove motor and frame vibration from the gyro, so the controller can use a higher filter cutoff and responds more cleanly.

**Now:** `IMU_GYRO_CUTOFF = 80 Hz`, `IMU_DGYRO_CUTOFF = 30 Hz`, static notches off (`IMU_GYRO_NF0_FRQ = 0`, `NF1 = 0`), dynamic notch off (`IMU_GYRO_DNF_EN = 0`), FFT on (`IMU_GYRO_FFT_EN = 1`, 30–150 Hz). `DSHOT_TEL_CFG = 0`, so there is no ESC RPM telemetry; a dynamic notch would have to follow the FFT.

### Steps

1. **Logging setup:** set `SDLOG_PROFILE` to **471** (adds bit 8, raw FIFO gyro, to the current 215). This logs the gyro at full rate. Logs get big, so turn it off afterwards.
2. **Hover:** 60–90 s in Position mode at 0.5 m, fully charged battery, no manoeuvres. Then 20 s of gentle forward/back and left/right.
3. **Download the log**, open it in **PX4 Flight Review** (logs.px4.io, or run it locally), and look at the **"Spectral density"** plots for the raw and filtered gyro (roll, pitch, yaw).
4. **Read the plot:**
   - A sharp peak at a **fixed frequency** (frame resonance): set a static notch, `IMU_GYRO_NF0_FRQ` = the peak frequency and `IMU_GYRO_NF0_BW` = roughly the width of the peak (start at 20 Hz).
   - A peak that **moves with throttle** (motor noise): turn on the dynamic notch from the FFT, `IMU_GYRO_DNF_EN = 2` (bit 1 = FFT). Set `IMU_GYRO_FFT_MIN`/`MAX` so they bracket where the peak appears.
   - **No clear peak and low noise:** leave the notches off. You may then be able to raise `IMU_GYRO_CUTOFF` (e.g. 80 → 100 Hz).
5. **Fly the same hover again** and compare the filtered gyro spectrum: the peak should be gone or much lower.
6. **Set `SDLOG_PROFILE` back to 215.**

### Check

- In Flight Review: the filtered gyro has no tall peaks. The actuator outputs (motor plots) are smoother than before.
- Motors are no warmer than before after a 1-min hover (feel them). A hot motor means too much noise is reaching the D term.
- Only change one filter at a time, and do a short hover after each change. Bad filters can cause oscillation: hover low and be ready to disarm.

---

## 6. VL53L5CX sharpener: default vs 20–30%, on the bench

**Goal:** check whether zone bleeding (light from one zone spreading into its neighbours) is what flattens wall angles. Run 5 reported a wall at ~8° as ~5°. The sharpener setting controls how much the sensor removes that bleeding.

**Now:** the firmware never sets it, so the sensor's default is in use (the Dec 13 bench plan lists 14%). To test another value, add one line in `main/tof_task.c`, `configure_sensor()`, after the existing `vl53l5cx_set_*` calls:

```c
vl53l5cx_set_sharpener_percent(dev, 30);   // 0 = off, max 99
```

Read it back with `vl53l5cx_get_sharpener_percent()` and log it, to be sure the setting took.

### Steps

1. **Build the 8x8 bench firmware** with `CONFIG_TOF_LEGACY_DEBUG=y` (raw frames on UDP 5007). Close `tof_heatmap.py` and `tof_debug.py`, because they use the same port.
2. **Set up one sensor** facing a flat board (≥ 0.83 × the distance wide). Pivot the board about its centre and mark 0°, ±10°, ±20° and 30° on the floor with a protractor.
3. **Captures**, 30 frames each, with `laptop/tof_bench_capture.py`:

   | Sharpener | Distance | Board angles |
   |---|---|---|
   | default (14%) | 0.7 m, 1.5 m | 0°, 10°, 20°, 30° (+ −10°, −20°) |
   | 20% | 0.7 m, 1.5 m | same |
   | 30% | 0.7 m, 1.5 m | same |

   Flash the new sharpener value between rows (one line, rebuild, flash).
4. **Check at 0° first:** all zone columns should read about the same distance. If they don't, the board isn't square: fix that before continuing.
5. **Analyse:** fit a line to each capture and compare the angle it finds with the true board angle.

### How to read it

| Result | Meaning | Fix |
|---|---|---|
| Measured angle ≈ true angle at default | Sensor is fine | The flight error came from elsewhere |
| Same flattening at every distance and sharpener | Zone angle values are wrong | Fix the zone angles in `tof_geometry.json` |
| Flattening shrinks as sharpener goes up | Zone bleeding | Use the sharpener value that gets closest |
| Board comes out curved | Distance model | Axial depth vs. beam length |

### Check

- With the chosen sharpener, measured angle within **±1°** of the true angle at both distances.
- Noise and valid-zone share (in `summary.csv`) no worse than at the default. A higher sharpener can drop weak zones at long range.
- Keep the chosen value as the firmware default and note it in `tof_geometry.json`.

---

## After all six

Save the final parameters as `qgc-params/urex-drone-<date>.params` and fly one full Vicon rectangle with EV off as an end-to-end check: landing error, heading drift and leg lengths against Vicon.
