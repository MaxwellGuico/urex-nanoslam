# PX4 firmware for Drone 8

`micoair_h743-v2_v1.16.0-urex-20261214.px4`: PX4 **v1.16.0** (commit `6ea3539157`), board `micoair_h743-v2_default`, with our three changes (`px4-v1.16.0-urex.patch`). Flashed and checked on Drone 8 on 2026-12-14.

**Flash:** QGC → Vehicle Setup → Firmware → replug USB → Advanced settings → Custom firmware file → pick the `.px4`. Then check the parameters below; save them to `qgc-params/`.

## Changes

| Change | File | Why |
|---|---|---|
| New parameter `MAV_RNG_OFFSET` (m) | `src/modules/mavlink/mavlink_params.c`, `mavlink_receiver.*` | Flow-module rangefinder reads ~2 cm short. Added to MAVLink `DISTANCE_SENSOR` and to the flow message's distance, only for readings > 0.10 m (the 0.02 m ground reading stays 0.02, matching `EKF2_MIN_RNG`). |
| `crsf_rc` parser fix | `src/drivers/rc/crsf_rc/CrsfParser.cpp` | A corrupted CRSF size byte (0 or 1) froze the parser until reboot (RC lost). Now counted as an invalid size and skipped. |
| Don't start `rc_input` when `crsf_rc` has the RC port | `ROMFS/px4fmu_common/init.d/rcS` | Stock 1.16 always starts `rc_input` on the RC port. With `crsf_rc` there too, both read `/dev/ttyS5`: ~38 % bad CRCs, two `input_rc` instances, stick jitter. |

## Parameters this build needs

| Parameter | Value |
|---|---|
| `MAV_RNG_OFFSET` | 0.02 |
| `RC_CRSF_PRT_CFG` | 300 (RC port) |
| `RC_PORT_CONFIG` | 0 |

## Checks after flashing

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
