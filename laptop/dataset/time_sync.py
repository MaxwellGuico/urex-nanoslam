#!/usr/bin/env python3
"""Find the clock offset between a PX4 log and a Vicon log from the flight's own motion.

No sync event needed. Vicon rows are stamped with the laptop clock
(vicon_logger.py); PX4 uses its boot clock. The offset is found in two steps:

  1. coarse: the takeoff climb (first rise of 10 cm above the floor) in both;
  2. fine:   cross-correlation over the airborne part of the flight, within
             +-1.5 s of the coarse value, of tilt rate, heading rate and
             vertical speed; the best-correlated signal is used. Vicon tilt and
             heading are taken relative to the drone's rest attitude before
             takeoff, so they do not depend on the Tracker object's axes.

Vicon arrival jitter (Wi-Fi) is removed first: frames come at a fixed rate,
so time = frame / rate + c, with c fitted to the earliest arrivals.
The fine step is run on each half of the flight too; the difference shows
clock drift and how consistent the match is.

    ~/.venvs/vicon/bin/python laptop/dataset/time_sync.py \\
        --ulog ~/Documents/QGroundControl/Logs/Dec10/log_1_UnknownDate.ulg \\
        --vicon results/vicon/20261210-160418/vicon.csv --subject safmc_drone2

Writes sync.json and sync.png next to the Vicon log (or --out):
  laptop_unix_s = px4_boot_s + offset_at_ref_s + drift_ppm*1e-6*(px4_boot_s - t_ref_px4_s)
Clock drift is fitted, not assumed: PX4 on drone 8 runs ~2570 ppm fast (0.26 %),
i.e. 0.26 s per 100 s of flight.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

GRID_HZ = 200.0


def load_vicon(path: Path, subject: str | None):
    rows = list(csv.DictReader(path.open()))
    names = sorted({r['subject'] for r in rows})
    if subject is None:
        # the object that moved the most
        spread = {n: np.ptp([float(r['z_m']) for r in rows if r['subject'] == n and r['occluded'] == '0'] or [0])
                  for n in names}
        subject = max(spread, key=spread.get)
    rows = [r for r in rows if r['subject'] == subject and r['occluded'] == '0']
    if len(rows) < 100:
        raise SystemExit(f'too few tracked rows for {subject!r}; objects: {names}')
    frame = np.array([int(r['frame']) for r in rows], float)
    recv = np.array([int(r['host_receive_ns']) for r in rows], float) / 1e9
    rate = float(rows[len(rows) // 2]['rate_hz'] or 0) or 120.0
    # de-jitter: arrivals = frame/rate + c + network delay (>= 0); c from the earliest arrivals
    resid = recv - frame / rate
    c = np.percentile(resid, 1)
    t = frame / rate + c
    keep = np.abs(resid - c) < 2.0                      # drop frame-counter jumps
    z = np.array([float(r['z_m']) for r in rows])
    yaw, tilt, up_obj = vicon_attitude(np.array([[float(r[k] or 'nan') for k in ('qx', 'qy', 'qz', 'qw')]
                                                 for r in rows]), z)
    jitter = resid[keep] - c
    x = np.array([float(r['x_m']) for r in rows]); y = np.array([float(r['y_m']) for r in rows])
    return dict(subject=subject, t=t[keep], yaw=yaw[keep], tilt=tilt[keep], z=z[keep], x=x[keep], y=y[keep], rate=rate,
                up_axis=[round(float(v), 3) for v in up_obj],
                jitter_ms=(float(np.median(jitter) * 1000), float(np.percentile(jitter, 95) * 1000)))


def quat_to_matrix(q):
    """q: (n, 4) as x, y, z, w -> (n, 3, 3) world-from-object rotations."""
    x, y, z, w = q.T
    return np.stack([np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
                     np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
                     np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], 1)


def vicon_attitude(q, z):
    """Heading (rad, counter-clockwise, unwrapped) and tilt (rad) that do not depend on how the
    Tracker object's axes were defined. The drone's true up/forward directions in the object
    frame come from its rest attitude on the floor before takeoff (assumed level there)."""
    R = quat_to_matrix(q)
    ground = np.flatnonzero(z < np.nanpercentile(z[:200], 50) + 0.03)[:200]
    R0 = R[ground]
    up_obj = np.nanmean(R0.transpose(0, 2, 1) @ np.array([0, 0, 1.0]), 0)
    up_obj /= np.linalg.norm(up_obj)
    fwd_obj = np.nanmean(R0.transpose(0, 2, 1) @ np.array([1.0, 0, 0]), 0)
    fwd_obj -= up_obj * (fwd_obj @ up_obj)
    fwd_obj /= np.linalg.norm(fwd_obj)
    u, f = R @ up_obj, R @ fwd_obj
    tilt = np.arccos(np.clip(u[:, 2], -1, 1))
    return np.unwrap(np.arctan2(f[:, 1], f[:, 0])), tilt, up_obj


def load_px4(path: Path):
    from pyulog import ULog
    u = ULog(str(path), ['vehicle_attitude', 'vehicle_local_position', 'vehicle_land_detected'])
    get = {d.name: d.data for d in u.data_list}
    att = get['vehicle_attitude']
    t = att['timestamp'] / 1e6
    q0, q1, q2, q3 = (att[f'q[{i}]'] for i in range(4))
    yaw = np.unwrap(np.arctan2(2 * (q0 * q3 + q1 * q2), 1 - 2 * (q2 ** 2 + q3 ** 2)))   # NED, clockwise
    tilt = np.arccos(np.clip(1 - 2 * (q1 ** 2 + q2 ** 2), -1, 1))
    lp = get['vehicle_local_position']
    ok = (t > 0) & (t < 1e6)
    lt = lp['timestamp'] / 1e6
    lok = (lt > 0) & (lt < 1e6)
    ld = get['vehicle_land_detected']
    ltt, landed = ld['timestamp'] / 1e6, ld['landed'].astype(bool)
    flying = [(float(ltt[i + 1]), float(ltt[j + 1]) if j is not None else float(ltt[-1]))
              for i, j in _edges(landed)]
    return dict(t=t[ok], yaw=yaw[ok], tilt=tilt[ok], zt=lt[lok], z=-lp['z'][lok], flights=flying,      # z up
                speed=np.hypot(lp['vx'], lp['vy'])[lok], vz=-lp['vz'][lok])


def _edges(landed):
    """(index before takeoff, index before landing or None) for each airborne interval."""
    ch = np.flatnonzero(np.diff(landed.astype(int)))
    ups = [i for i in ch if not landed[i + 1]]
    out = []
    for i in ups:
        downs = [j for j in ch if j > i and landed[j + 1]]
        out.append((i, downs[0] if downs else None))
    return out


def takeoff_time(t, z, rise=0.10):
    ground = np.percentile(z[: max(20, len(z) // 20)], 50)
    up = np.flatnonzero(z > ground + rise)
    return float(t[up[0]]) if len(up) else math.nan


def rate_on_grid(t, angle, t0, t1):
    g = np.arange(t0, t1, 1 / GRID_HZ)
    a = np.interp(g, t, angle)
    r = np.gradient(a, 1 / GRID_HZ)
    k = int(0.1 * GRID_HZ)                              # 0.1 s smoothing
    return g, np.convolve(r, np.ones(k) / k, mode='same')


def best_lag(px4, vic, offset0, t0, t1, search=1.5, signal='yaw'):
    """Offset (laptop - px4) maximising correlation over px4 time [t0, t1].
    signal 'yaw': heading rates (Vicon counter-clockwise, PX4 clockwise); 'tilt': tilt rates;
    'z': vertical speeds (PX4's is range-sensor based: least precise)."""
    k = int(0.1 * GRID_HZ)
    smooth = lambda v: np.convolve(v, np.ones(k) / k, mode='same')
    g = np.arange(t0, t1, 1 / GRID_HZ)
    if signal in ('speed', 'vz'):          # PX4 EKF2 velocities vs Vicon velocities from positions
        rp = np.interp(g, px4['zt'], px4[signal])
        vt = vic['t']
        vx, vy, vzv = (smooth(np.gradient(np.interp(np.arange(vt[0], vt[-1], 1 / GRID_HZ), vt, vic[c]), 1 / GRID_HZ))
                       for c in ('x', 'y', 'z'))
        vg = np.arange(vt[0], vt[-1], 1 / GRID_HZ)
        vsig = np.hypot(vx, vy) if signal == 'speed' else vzv
        sign = 1.0
        fetch = lambda lag: np.interp(g + offset0 + lag, vg, vsig)
    else:
        pt, pa, vk, sign = {'yaw': (px4['t'], px4['yaw'], 'yaw', -1.0),
                            'tilt': (px4['t'], px4['tilt'], 'tilt', 1.0),
                            'z': (px4['zt'], px4['z'], 'z', 1.0)}[signal]
        g, rp = rate_on_grid(pt, pa, t0, t1)
        fetch = lambda lag: smooth(np.gradient(np.interp(g + offset0 + lag, vic['t'], vic[vk]), 1 / GRID_HZ))
    lags = np.arange(-search, search, 1 / GRID_HZ)
    corr = []
    for lag in lags:
        rv = fetch(lag)
        a, b = rp - rp.mean(), sign * rv - (sign * rv).mean()
        corr.append(float(a @ b / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12)))
    corr = np.array(corr)
    i = int(np.argmax(corr))
    if 0 < i < len(corr) - 1:                            # parabolic peak refinement
        y0, y1, y2 = corr[i - 1:i + 2]
        frac = 0.5 * (y0 - y2) / (y0 - 2 * y1 + y2) if (y0 - 2 * y1 + y2) != 0 else 0.0
    else:
        frac = 0.0
    return offset0 + lags[i] + frac / GRID_HZ, float(corr[i]), lags, corr


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ulog', type=Path, required=True)
    ap.add_argument('--vicon', type=Path, required=True)
    ap.add_argument('--subject', help='Vicon object (default: the one that moved most)')
    ap.add_argument('--out', type=Path, help='output folder (default: next to the Vicon log)')
    args = ap.parse_args(argv)
    out = args.out or args.vicon.parent
    vic, px4 = load_vicon(args.vicon, args.subject), load_px4(args.ulog)

    tv, tp = takeoff_time(vic['t'], vic['z']), takeoff_time(px4['zt'], px4['z'])
    offset0 = tv - tp
    # overlap in px4 time, keeping 2 s margins
    t0 = max(px4['t'][0], vic['t'][0] - offset0) + 2
    t1 = min(px4['t'][-1], vic['t'][-1] - offset0) - 2
    # Only while flying (PX4 land detector), plus 3 s each side: on the ground both are flat,
    # and after landing the drone may be carried by hand with PX4's height estimate unreliable
    if px4['flights']:
        f0, f1 = max(px4['flights'], key=lambda f: f[1] - f[0])
        t0, t1 = max(t0, f0 - 3), min(t1, f1 + 3)
    found = {}
    for sig in ('speed', 'vz', 'tilt', 'yaw', 'z'):
        found[sig] = best_lag(px4, vic, offset0, t0, t1, signal=sig)
    signal = max(found, key=lambda k: found[k][1])
    offset, peak, lags, corr = found[signal]
    # Drift: PX4's clock on this board runs ~0.26 % fast (Dec 8 clock-sync logs: +2570..2590 ppm),
    # so fit offset = a + b * (px4_s - t_ref) to per-window matches instead of one constant.
    wins = []
    for c in np.arange(t0 + 6, t1 - 6, 4.0):
        for sig in ('vz', 'speed'):
            o, cor, _, _ = best_lag(px4, vic, offset, c - 6, c + 6, search=0.8, signal=sig)
            if cor > 0.8:
                wins.append((c, o, cor, sig))
    t_ref = round((t0 + t1) / 2, 1)
    if len(wins) >= 3:
        W = np.array([(c, o) for c, o, _, _ in wins])
        for _ in range(3):                                       # drop outliers, refit
            k, b0 = np.polyfit(W[:, 0] - t_ref, W[:, 1], 1)
            r = W[:, 1] - (k * (W[:, 0] - t_ref) + b0)
            keep = np.abs(r) < max(3 * np.std(r), 0.02)
            if keep.all():
                break
            W = W[keep]
        drift = dict(offset_at_ref_s=round(float(b0), 4), drift_ppm=round(float(k) * 1e6, 0),
                     residual_ms=round(float(np.std(r[keep])) * 1000, 1), windows_used=int(keep.sum()),
                     windows_total=len(wins))
    else:
        drift = dict(offset_at_ref_s=round(offset, 4), drift_ppm=0.0, residual_ms=None,
                     windows_used=len(wins), windows_total=len(wins), note='too few sharp windows; constant offset')

    res = dict(subject=vic['subject'], vicon_rate_hz=vic['rate'],
               vicon_arrival_jitter_ms=dict(median=round(vic['jitter_ms'][0], 1), p95=round(vic['jitter_ms'][1], 1)),
               takeoff_px4_s=round(tp, 3), takeoff_laptop_unix_s=round(tv, 3), offset_coarse_s=round(offset0, 4),
               vicon_drone_up_in_object_frame=vic['up_axis'],
               by_signal={k: dict(offset_s=round(v[0], 4), correlation=round(v[1], 3)) for k, v in found.items()},
               signal=signal, offset_s=round(offset, 4), correlation=round(peak, 3),
               window_px4_s=[round(t0, 1), round(t1, 1)],
               model=dict(t_ref_px4_s=t_ref, **drift),
               meaning='laptop_unix_s = px4_boot_s + offset_at_ref_s + drift_ppm * 1e-6 * (px4_boot_s - t_ref_px4_s); '
                       'offset_s is the single best constant, for reference (Vicon host_receive clock, de-jittered)')
    (out / 'sync.json').write_text(json.dumps(res, indent=2) + '\n')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(12, 9))
    ax[0].plot(lags * 1000 + (offset0 - offset) * 1000, corr, color='#0b4f8a')
    ax[0].axvline(0, color='#c1121f', lw=1)
    ax[0].set_xlabel('lag relative to the chosen offset (ms)'); ax[0].set_ylabel('correlation')
    ax[0].set_title(f"{dict(yaw='Heading-rate', tilt='Tilt-rate', z='Height-rate', speed='Horizontal-speed', vz='Vertical-speed')[signal]} match: offset {offset:.3f} s, correlation {peak:.2f} "
                    f"(coarse from takeoff {offset0:.3f} s)")
    g, rp = rate_on_grid(px4['t'], px4['yaw'], t0, t1)
    to_px4 = lambda tl: t_ref + (tl - t_ref - drift['offset_at_ref_s']) / (1 + drift['drift_ppm'] * 1e-6)
    if len(wins):
        W = np.array([(c, o) for c, o, _, _ in wins])
        ax[1].plot(W[:, 0], (W[:, 1] - drift['offset_at_ref_s']) * 1000, 'o', color='#0b4f8a', label='per-window match')
        ax[1].plot(W[:, 0], drift['drift_ppm'] * 1e-3 * (W[:, 0] - t_ref), color='#c1121f',
                   label=f"fit: {drift['drift_ppm']:+.0f} ppm, residual {drift['residual_ms']} ms")
    ax[1].set_ylabel('offset change (ms)'); ax[1].legend(loc='upper right'); ax[1].set_xlabel('PX4 time (s)')
    ax[2].plot(px4['zt'], px4['z'] - np.percentile(px4['z'][:50], 50), label='PX4 height (EKF2)', color='#d9822b')
    ax[2].plot(to_px4(vic['t']), vic['z'] - np.percentile(vic['z'][:200], 50), label='Vicon height', color='#0b4f8a', lw=.8)
    ax[2].set_ylabel('m above takeoff'); ax[2].legend(loc='upper right'); ax[2].set_xlabel('PX4 time (s)')
    fig.tight_layout(); fig.savefig(out / 'sync.png', dpi=100)
    print(json.dumps(res, indent=2))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
