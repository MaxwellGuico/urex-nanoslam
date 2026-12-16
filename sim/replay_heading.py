#!/usr/bin/env python3
"""Replay recorded flights through the team build's wall heading
(components/teammerge/head/tm_head.c) and score it against Vicon.

    python sim/replay_heading.py ../drone8_flight_dataset_20261211 [--static-object X Y]

Needs sim/build and the Python package pyulog.

Open loop: these flights did not use the heading, so this shows what the drone
would have sent, not how PX4 would have flown with it. The mission phases are
not used, only PX4's height, speed and turn rate, as on an RC or carried drone.
Truth is the Vicon track direction per leg (laptop/localisation/wall_heading.py).
"""
from __future__ import annotations

import argparse
import csv
import ctypes as C
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'sim'), str(ROOT / 'laptop' / 'localisation')]
import tm  # noqa: E402
import wall_heading as wh  # noqa: E402

STATES = ('off', 'wait', 'refs', 'ON', 'no wall', 'low', 'CONFLICT')


def replay(lib, exp: Path):
    """[(t, sent heading, PX4 heading)] in rad, and [(t, state)] changes"""
    # PX4's own log: the Wi-Fi telemetry has gaps that the drone does not see
    log = ULog(str(next((exp.parent / 'px4').glob('*.ulg'))),
               ['vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_local_position', 'vehicle_status'])
    att, gyro, pos, st = (log.get_dataset(n).data for n in
                          ('vehicle_attitude', 'vehicle_angular_velocity', 'vehicle_local_position', 'vehicle_status'))
    t = np.arange(pos['timestamp'][0] / 1e6 + 0.1, pos['timestamp'][-1] / 1e6, 0.02)   # 50 Hz, as MAVLink
    w, x, y, z = (att[f'q[{i}]'][np.clip(np.searchsorted(att['timestamp'] / 1e6, t) - 1, 0, None)] for i in range(4))
    yaw = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    at = lambda d, k: np.interp(t, d['timestamp'] / 1e6, d[k])
    armed = st['arming_state'][np.clip(np.searchsorted(st['timestamp'] / 1e6, t) - 1, 0, None)] == 2
    cols = (yaw, at(gyro, 'xyz[2]'), -at(pos, 'z'), np.hypot(at(pos, 'vx'), at(pos, 'vy')), armed)
    ev = [(row[0], 0, row[1:]) for row in zip(t, *cols)]
    for r in csv.DictReader(open(exp / 'tof.csv')):
        if r.get('frame_reference_px4_us'):
            ev.append((int(r['frame_reference_px4_us']) / 1e6, 1, r))
    ev.sort(key=lambda e: e[:2])
    lib.tmx_head_init()
    out, changes, refs, state, last, px4 = [], [], [], None, 0.0, 0.0
    for t, kind, r in ev:
        if kind:
            d = np.array([int(r[f'distance_mm_{z:02}']) for z in range(64)], np.int16)
            s = np.array([int(r[f'status_{z:02}']) for z in range(64)], np.uint8)
            lib.tmx_head_frame(t, d.ctypes.data_as(C.c_void_p), s.ctypes.data_as(C.c_void_p),
                               wh.nominal_yaw_deg(int(r['sensor'])))
        else:
            px4 = float(r[0])
            lib.tmx_head_update(t, round(t * 1000), float(r[1]), px4, float(r[2]), float(r[3]), int(r[4]))
        if t - last >= 0.04:
            last = t
            y = C.c_float()
            if lib.tmx_head_yaw(t, C.byref(y)):
                out.append((t, y.value, px4))
            now = lib.tmx_head_state()
            if now != state:
                state = now
                changes.append((t, STATES[now]))
                if STATES[now] == 'ON' and not refs:
                    ref = (C.c_float * 4)()
                    refs = [round(ref[k], 1) for k in range(lib.tmx_head_refs(ref))]
    return np.array(out), changes, refs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset', type=Path)
    ap.add_argument('--static-object', type=float, nargs=2, default=(-1.05, 5.06), metavar=('X', 'Y'))
    a = ap.parse_args()
    lib = tm.load()
    lib.tmx_head_update.argtypes = [C.c_double, C.c_uint32] + [C.c_float] * 4 + [C.c_int]
    lib.tmx_head_frame.argtypes = [C.c_double, C.c_void_p, C.c_void_p, C.c_float]
    lib.tmx_head_yaw.argtypes = [C.c_double, C.c_void_p]
    for run in sorted((a.dataset / 'runs').iterdir()):
        exp, vicon = run / 'experiment', run / 'vicon' / 'vicon.csv'
        if not (exp / 'tof.csv').exists() or not vicon.exists():
            continue
        out, changes, refs = replay(lib, exp)
        print(f'\n{run.name}: references {refs}, {len(out)} headings')
        t0 = changes[0][0] if changes else 0
        print('  ' + ', '.join(f'{t - t0:.0f}s {s}' for t, s in changes[:14]) + (' ...' if len(changes) > 14 else ''))
        if not len(out):
            continue
        try:
            to_px4, phases, odom_t, odom = wh.load_flight(exp, next((run / 'px4').glob('*.ulg')))
            vt, vxy = wh.load_vicon(vicon, to_px4, a.static_object)
            truth = wh.heading_truth(phases, odom_t, odom, vt, vxy)
            lo, hi = wh.phase_window(phases, 'DWELL', 0)[1], wh.phase_window(phases, 'LAND', 4)[0]
        except (ValueError, IndexError) as e:
            print(f'  not scored: {e}')
            continue
        k = (out[:, 0] > lo) & (out[:, 0] < hi)
        t = out[k, 0]
        for name, h in (('PX4 as flown', out[k, 2]), ('wall heading', out[k, 1])):
            e = np.degrees(wh.wrap(h - truth(t)))
            print(f'  {name:13s} heading error: rms {np.sqrt((e ** 2).mean()):.1f}, worst {np.abs(e).max():.1f} deg')


if __name__ == '__main__':
    main()
