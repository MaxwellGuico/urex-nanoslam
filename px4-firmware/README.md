# PX4 firmware for Drone 8

`micoair_h743-v2_v1.16.0-urex-20261215b.px4`: PX4 **v1.16.0** (commit `6ea3539157`), board `micoair_h743-v2_default`, with our five changes (`px4-v1.16.0-urex.patch`). Built 2026-12-15, not flashed yet: adds the EV yaw noise fix needed for the wall-direction heading (flight B). Otherwise identical to the one below.

`micoair_h743-v2_v1.16.0-urex-20261215.px4`: the first four changes (flashed on Drone 8 on 2026-12-15, adds the optical-flow start fix; `cs_opt_flow: True` on the ground confirmed).

`micoair_h743-v2_v1.16.0-urex-20261214.px4`: the first three changes only (flashed 2026-12-14). **Don't fly it**: flow is never fused, offboard fails ~3 s after takeoff.

**Flash:** QGC → Vehicle Setup → Firmware → replug USB → Advanced settings → Custom firmware file → pick the `.px4`. Then check the parameters below; save them to `qgc-params/`.

## Changes

| Change | File | Why |
|---|---|---|
| New parameter `MAV_RNG_OFFSET` (m) | `src/modules/mavlink/mavlink_params.c`, `mavlink_receiver.*` | Flow-module rangefinder reads ~2 cm short. Added to MAVLink `DISTANCE_SENSOR` and to the flow message's distance, only for readings > 0.10 m (the 0.02 m ground reading stays 0.02, matching `EKF2_MIN_RNG`). |
| `crsf_rc` parser fix | `src/drivers/rc/crsf_rc/CrsfParser.cpp` | A corrupted CRSF size byte (0 or 1) froze the parser until reboot (RC lost). Now counted as an invalid size and skipped. |
| EV yaw noise floor squared | `src/modules/ekf2/EKF/aid_sources/external_vision/ev_yaw_control.cpp` | `EKF2_EVA_NOISE` is a standard deviation (rad); `EKF2.cpp` and `ev_pos_control.cpp` square it, but 1.16.0's yaw check used it unsquared: at its 0.05 minimum a ~13° floor on external-vision heading instead of 2.9°, so EKF2 follows the ESP's wall-direction heading ~5x slower. |
| Start optical flow when range is the height reference | `src/modules/ekf2/EKF/aid_sources/optical_flow/optical_flow_control.cpp` | With `EKF2_HGT_REF = 2` (range) 1.16.0 never marks terrain valid, so flow fusion never starts: no horizontal position in the air, offboard failsafe ~3 s after takeoff (2026-12-15). With range as the reference the ground is the datum, so the start check now accepts it. |
| Don't start `rc_input` when `crsf_rc` has the RC port | `ROMFS/px4fmu_common/init.d/rcS` | Stock 1.16 always starts `rc_input` on the RC port. With `crsf_rc` there too, both read `/dev/ttyS5`: ~38 % bad CRCs, two `input_rc` instances, stick jitter. |

## Parameters this build needs

| Parameter | Value |
|---|---|
| `MAV_RNG_OFFSET` | 0.02 |
| `RC_CRSF_PRT_CFG` | 300 (RC port) |
| `RC_PORT_CONFIG` | 0 |
| `SENS_FLOW_MINHGT` | 0.0 (flow must start on the ground; the rangefinder reads 0.02 m there) |

## Checks after flashing

- On the ground: `listener estimator_status_flags` → `cs_opt_flow: True` a few seconds after boot. **Don't fly until it is.**

- `rc_input status` → not running; `listener input_rc` → one instance, `link_quality: 100`.
- `crsf_rc status` twice, 10 s apart → Invalid CRCs unchanged.
- `listener distance_sensor -n 20` → 0.02 on the ground, ~0.50 at 0.5 m from the lens.

## Rebuild

```bash
cd ~/PX4-Autopilot
git checkout v1.16.0
git apply /path/to/nus_flight_app/px4-firmware/px4-v1.16.0-urex.patch
make micoair_h743-v2_default
# -> build/micoair_h743-v2_default/micoair_h743-v2_default.px4
```
