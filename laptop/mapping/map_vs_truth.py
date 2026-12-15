#!/usr/bin/env python3
"""ToF map of a flight at the poses the drone flew with vs at ground-truth poses,
both against the tape-measured walls (maps/viconroom_measured.json).

Scans: every ToF frame, columns as components/nanoslam/scan.c, sensor headings with
the drone 8 ring calibration (firmware TOF_RING_CAL), axial distance model; free
space rule D. Poses:
  as flown : EKF2 local position + heading (PX4 log, or ESP telemetry), resets removed
  truth    : Vicon position + Vicon track heading (laptop/localisation/wall_heading.py:
             per leg, Vicon track direction vs odometry's), Vicon rotated so hover ->
             corner 1 matches odometry.
Each map is placed in the room frame (takeoff = start box, nose = forward) and the
tape walls are best-fitted onto it (rotation + shift; the start box is only placed by
hand); "wall error" = distance of wall points to the fitted tape walls.

    python3 laptop/mapping/map_vs_truth.py --flight NAME EXP VICON [ULG] [--flight ...] --out PNG
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'localisation'))
import make_occupancy_grid  # noqa: E402
import wall_heading as WH  # noqa: E402

ROOT = HERE.parents[1]
COL = [math.pi / 8 - math.pi / 64 - c * math.pi / 32 for c in range(8)]
SCAN_S = 0.4


def beams(row):
    """[(col, range_m, is_hit)] as scan.c (hit: >= 2 centre rows agree; clear: nothing in 2.5 m)."""
    out = []
    for col in range(8):
        hits, beyond = [], 0
        for r in range(2, 6):
            z = r * 8 + col
            st, mm = int(row[f'status_{z:02}']), int(row[f'distance_mm_{z:02}'])
            if st in (5, 9) and 300 <= mm <= 2500:
                hits.append(mm)
            elif st == 255 or (st in (5, 9) and mm > 2500):
                beyond += 1
        if not hits:
            if beyond >= 2:
                out.append((col, 2.5, False))
            continue
        hits.sort()
        if len(hits) < 2 or hits[-1] - hits[0] > 100:
            continue
        n = len(hits)
        out.append((col, (hits[n // 2] if n % 2 else (hits[n // 2] + hits[n // 2 - 1]) / 2) / 1000, True))
    return out


def body_beam(sensor, col, rng):
    d = math.radians(WH.nominal_yaw_deg(sensor) + WH.SENSOR_CAL_DEG[sensor])
    fx, fy = rng + WH.LENS_M, rng * math.tan(COL[col])
    return ((WH.LENS_M * math.cos(d), WH.LENS_M * math.sin(d)),
            (fx * math.cos(d) - fy * math.sin(d), fx * math.sin(d) + fy * math.cos(d)))


def truth_poses(phases, odom_t, odom, vt, vxy):
    """Truth (NED x, y, heading) on the odometry frame, as wall_heading.heading_truth."""
    pose_at = lambda tq: np.c_[np.interp(tq, odom_t, odom[:, 0]), np.interp(tq, odom_t, odom[:, 1])]
    to_enu = lambda p: np.c_[p[:, 1], p[:, 0]]
    dw = [WH.phase_window(phases, 'DWELL', c) for c in range(5)]
    oxy = lambda tq: to_enu(pose_at(tq))
    vic = lambda tq: np.c_[np.interp(tq, vt, vxy[:, 0]), np.interp(tq, vt, vxy[:, 1])]
    mean_in = lambda fn, a, b: fn(np.linspace(a + 0.5, b, 50)).mean(0)
    h0o, h0v = mean_in(oxy, *dw[0]), mean_in(vic, *dw[0])
    c1o, c1v = mean_in(oxy, *dw[1]), mean_in(vic, *dw[1])
    ang = math.atan2(*(c1o - h0o)[::-1]) - math.atan2(*(c1v - h0v)[::-1])
    R = np.array([[math.cos(ang), -math.sin(ang)], [math.sin(ang), math.cos(ang)]])
    heading = WH.heading_truth(phases, odom_t, odom, vt, vxy)

    def f(tq):
        e = (vic(tq) - h0v) @ R.T + h0o
        return np.c_[e[:, 1], e[:, 0], heading(tq)]
    return f


def build_map(tof_rows, frame_t, poses, ok, res=0.05):
    hits, ho, hid, clr, co, cid = [], [], [], [], [], []
    for i in np.flatnonzero(ok):
        row, p = tof_rows[i], poses[i]
        c, s = math.cos(p[2]), math.sin(p[2])
        place = lambda b: (p[0] + c * b[0] - s * b[1], p[1] + s * b[0] + c * b[1])
        sid = int(row['sensor'])
        scan = int(frame_t[i] / SCAN_S)
        for col, rng, hit in beams(row):
            o, e = body_beam(sid, col, rng)
            o, e = place(o), place(e)
            # (north, east) -> (x = north, y = -east): a right-handed frame for rasterize
            (hits if hit else clr).append((e[0], -e[1])); (ho if hit else co).append((o[0], -o[1]))
            (hid if hit else cid).append(scan)
    ids = {s: k for k, s in enumerate(sorted(set(hid) | set(cid)))}
    lo, obs, origin = make_occupancy_grid.rasterize(
        np.array(hits), np.array(ho), np.array([ids[s] for s in hid]), np.zeros((len(ids), 3)), res,
        clear_points=np.array(clr), clear_origins=np.array(co), clear_scan_ids=np.array([ids[s] for s in cid]))
    return lo, obs, origin, np.array(hits) * [1, -1]       # hits back to (north, east)


class TapeWalls:
    def __init__(self, room_json, res=0.02):
        from scipy.ndimage import distance_transform_edt
        room = json.load(open(room_json))
        self.walls = [(np.array(s['p0'], float), np.array(s['p1'], float)) for s in room['segments']]
        self.start = np.array([room['start_box_1p5m']['x'], room['start_box_1p5m']['y']])
        allw = np.vstack([np.vstack(w) for w in self.walls])
        self.ctr = allw.mean(0)
        self.f0 = allw.min(0) - 3
        self.res = res
        self.shape = np.ceil((allw.max(0) + 3 - self.f0) / res).astype(int)
        img = np.ones(self.shape[::-1], bool)
        for p0, p1 in self.walls:
            for u in np.linspace(0, 1, int(np.hypot(*(p1 - p0)) / res * 2) + 2):
                c = ((p0 + u * (p1 - p0) - self.f0) / res).astype(int)
                img[c[1], c[0]] = False
        self.field = distance_transform_edt(img) * res

    def dist(self, pts):
        c = np.clip(((pts - self.f0) / self.res).astype(int), 0, self.shape - 1)
        return self.field[c[:, 1], c[:, 0]]

    def fit(self, pts):
        """Best rotation (about the room centre) + shift of the points onto the walls."""
        rng = np.random.default_rng(0)
        sub = pts[rng.choice(len(pts), min(4000, len(pts)), replace=False)]
        best = (np.inf, 0.0, 0.0, 0.0)
        for span, step, tspan, tstep in ((8, 0.5, 0.6, 0.1), (0.6, 0.1, 0.12, 0.02)):
            r0, x0, y0 = best[1:]
            for r in np.arange(r0 - span, r0 + span + 1e-9, step):
                cr, sr = math.cos(math.radians(r)), math.sin(math.radians(r))
                q = (sub - self.ctr) @ np.array([[cr, sr], [-sr, cr]]) + self.ctr
                for tx in np.arange(x0 - tspan, x0 + tspan + 1e-9, tstep):
                    for ty in np.arange(y0 - tspan, y0 + tspan + 1e-9, tstep):
                        cost = np.minimum(self.dist(q + [tx, ty]), 0.3).mean()
                        if cost < best[0]:
                            best = (cost, r, tx, ty)
        _, r, tx, ty = best
        cr, sr = math.cos(math.radians(r)), math.sin(math.radians(r))
        apply = lambda p: (p - self.ctr) @ np.array([[cr, sr], [-sr, cr]]) + self.ctr + [tx, ty]
        undo_walls = []
        ci, si = math.cos(math.radians(-r)), math.sin(math.radians(-r))
        for p0, p1 in self.walls:
            q = (np.vstack([p0, p1]) - [tx, ty] - self.ctr) @ np.array([[ci, si], [-si, ci]]) + self.ctr
            undo_walls.append(q)
        return apply, r, (tx, ty), undo_walls


def flight_maps(name, exp, vicon_csv, ulg, tape, static_xy=(-1.73, 5.03)):
    to_px4, phases, odom_t, odom = WH.load_flight(Path(exp), Path(ulg) if ulg else None)
    vt, vxy = WH.load_vicon(Path(vicon_csv), to_px4, static_xy)
    truth = truth_poses(phases, odom_t, odom, vt, vxy)
    t_to, _ = WH.phase_window(phases, 'TAKEOFF', 0)
    t_land, _ = WH.phase_window(phases, 'LAND', 4)
    rows = [r for r in csv.DictReader(open(Path(exp) / 'tof.csv')) if r.get('frame_reference_px4_us')]
    ft = np.array([int(r['frame_reference_px4_us']) / 1e6 for r in rows])
    flown = np.c_[np.interp(ft, odom_t, odom[:, 0]), np.interp(ft, odom_t, odom[:, 1]), np.interp(ft, odom_t, odom[:, 2])]
    tru = truth(ft)
    # the map frame: takeoff = start box, PX4 heading at takeoff = forward
    n0, e0, h0 = (float(np.interp(t_to, odom_t, odom[:, k])) for k in range(3))
    def to_room(p):
        dn, de = p[:, 0] - n0, p[:, 1] - e0
        c, s = math.cos(h0), math.sin(h0)
        return np.c_[tape.start[0] + c * dn + s * de, tape.start[1] - s * dn + c * de, p[:, 2] - h0]
    ok = (ft > t_to + 3) & (ft < t_land)
    out = {}
    for label, P in (('as flown (EKF2)', to_room(flown)), ('ground truth (Vicon)', to_room(tru))):
        lo, obs, origin, hits = build_map(rows, ft, P, ok)
        fit, rot, shift, walls_on_map = tape.fit(hits)
        d = tape.dist(fit(hits))
        near = d < 0.5
        out[label] = dict(lo=lo, obs=obs, origin=origin, path=P[ok], walls=walls_on_map, rot=rot, shift=shift,
                          on_wall=float(near.mean()), med=float(np.median(d[near])), p90=float(np.percentile(d[near], 90)))
        print(f'{name:28s} {label:22s} fit {rot:+5.1f} deg ({shift[0]:+.2f}, {shift[1]:+.2f}) m; wall points '
              f'{near.mean()*100:3.0f}%; distance to tape wall median {np.median(d[near])*100:4.1f} cm, '
              f'90% {np.percentile(d[near], 90)*100:4.1f} cm')
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--flight', nargs='+', action='append', required=True, metavar='NAME EXP VICON [ULG]')
    ap.add_argument('--room', type=Path, default=ROOT / 'maps' / 'viconroom_measured.json')
    ap.add_argument('--out', type=Path, required=True)
    a = ap.parse_args(argv)
    tape = TapeWalls(a.room)
    panels = []
    for f in a.flight:
        name, exp, vic, *ulg = f
        maps = flight_maps(name, exp, vic, ulg[0] if ulg else None, tape)
        for label, m in maps.items():
            panels.append((f'{name}\n{label}', m))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(panels), figsize=(6 * len(panels), 7.2), sharex=True, sharey=True)
    for ax, (title, m) in zip(np.atleast_1d(axes), panels):
        p = 1 / (1 + np.exp(-m['lo']))
        img = np.full(m['lo'].shape, 205, np.uint8)
        img[m['obs'] & (p < .196)] = 254
        img[m['obs'] & (p > .65)] = 0
        h, w = img.shape
        o = m['origin']
        ax.imshow(img, origin='lower', cmap='gray', vmin=0, vmax=255,
                  extent=[o[0], o[0] + w * 0.05, -o[1], -(o[1] + h * 0.05)])
        for q in m['walls']:
            ax.plot(q[:, 0], q[:, 1], color='#e06666', lw=1.3, alpha=.85)
        ax.plot(m['path'][:, 0], m['path'][:, 1], color='#4a7fc1', lw=1)
        ax.set_title(f"{title}\nwall points {m['on_wall']*100:.0f}%, distance to tape wall median "
                     f"{m['med']*100:.1f} cm, 90% {m['p90']*100:.1f} cm", fontsize=10)
        ax.set_xlabel('forward from start box (m)')
        ax.set_aspect('equal')
        ax.set_facecolor((205 / 255,) * 3)
    ax0 = np.atleast_1d(axes)[0]
    ax0.set_ylabel('right (m)')
    lo_y, hi_y = sorted(ax0.get_ylim())
    ax0.set_ylim(hi_y, lo_y)
    fig.suptitle('ToF map vs tape-measured walls (red, best-fitted onto each map); blue = path; rule D free space',
                 fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, .95))
    fig.savefig(a.out, dpi=95)
    print('wrote', a.out)


if __name__ == '__main__':
    main()
