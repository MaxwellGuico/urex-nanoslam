"""Replay real flights through the C merge, treating flights from one session
as separate drones that took off from the same measured start.

    python sim/replay_flights.py ../drone8_flight_dataset_20261211

For each pair it reports how well the teammate's walls land on this drone's
walls (share of teammate ToF points within 10 cm of this drone's points, of
those within 60 cm) for: start poses only, the online filter, and the
smoothed merge. Runs 39 and 40 have Vicon, so for them it also reports the
drone-to-drone position error against Vicon.

Caveats: the same drone flown one flight after another, on similar paths, and
the teammate's whole map exists from the start of the replay.
"""
from __future__ import annotations

import argparse
import csv
import glob
import math
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tm  # noqa: E402

GROUPS = (('18', '19', '20'), ('21', '23', '24'), ('39', '40'))
VARIANTS = (('start poses only', dict(match=False)), ('online filter', dict(smooth=False)),
            ('merged (smoothed)', dict()))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def comp(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])])


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])


def load(root, n):
    """Onboard upload (slam_map/packets.bin): geometry, raw/optimised poses, scans"""
    f = glob.glob(f'{root}/runs/{n}_*/slam_map/packets.bin')[0]
    b = Path(f).read_bytes()
    o, nodes, meta = 0, {}, {}
    while o + 2 <= len(b):
        (ln,) = struct.unpack_from('<H', b, o)
        d = b[o + 2:o + 2 + ln]
        o += 2 + ln
        if d[0] == 0x20:
            v = struct.unpack_from('<HHBBH8ff', d, 12)
            meta = dict(interval=v[4] / 1000, yaw=np.array(v[5:13], np.float32), off=v[13])
        elif d[0] == 0x21:
            k, _ = struct.unpack_from('<HH', d, 12)
            raw = np.array(struct.unpack_from('<3f', d, 16))
            opt = np.array(struct.unpack_from('<3f', d, 28))
            fr, ds, p = [], [], 40
            for _ in range(5):
                v = struct.unpack_from('<3f64h', d, p)
                p += 140
                fr.append(v[:3])
                ds.append(v[3:])
            nodes[k] = (raw, opt, np.array(fr, np.float32), np.array(ds, np.int16))
    ids = sorted(nodes)
    r = dict(run=n, meta=meta, raw=np.array([nodes[i][0] for i in ids]), opt=np.array([nodes[i][1] for i in ids]),
             fr=[nodes[i][2] for i in ids], ds=[nodes[i][3] for i in ids])
    # Start-box frame: origin and nose direction at the first node (the measured start)
    T = inv(r['raw'][0])
    for w in ('raw', 'opt'):
        r[w + '_box'] = np.array([comp(T, p) for p in r[w]])
    c, s = math.cos(T[2]), math.sin(T[2])
    r['fr_box'] = []
    for fr in r['fr']:
        q = fr.copy()
        q[:, 0], q[:, 1] = c * fr[:, 0] - s * fr[:, 1], s * fr[:, 0] + c * fr[:, 1]
        r['fr_box'].append(q)
    return r


def merge(L, runs, me, which, **opt):
    """Run the merge on drone `me` (index in runs); keyframes interleaved by index"""
    m = tm.Merge(L, me, **opt)
    for k in range(max(len(r[which + '_box']) for r in runs)):
        for d, r in enumerate(runs):
            if k < len(r[which + '_box']):
                m.add(d, r[which + '_box'][k], r['ds'][k], r['fr_box'][k], k * r['meta']['interval'])
                m.refine()
    return m


def agree(own, other):
    d = np.empty(len(other))
    for i in range(0, len(other), 500):
        d[i:i + 500] = np.sqrt(((other[i:i + 500, None] - own[None]) ** 2).sum(-1)).min(1)
    v = d < 0.6
    return 100 * np.mean(d[v] < 0.10), 100 * np.median(d[v])


# ---- Vicon (runs 39, 40) -------------------------------------------------------

def _tele(root, n):
    t, q = [], []
    for r in csv.DictReader(open(glob.glob(f'{root}/runs/{n}_*')[0] + '/experiment/telemetry.csv')):
        t.append(int(r['host_receive_ns']) / 1e9)
        q.append((float(r['ned_x']), float(r['ned_y'])))
    return np.array(t), np.array(q)


def _vicon(root, n):
    t, p = [], []
    for r in csv.DictReader(open(glob.glob(f'{root}/runs/{n}_*')[0] + '/vicon/vicon.csv')):
        if r['subject'] == 'safmc_drone1' and r['occluded'] == '0':
            t.append(int(r['host_receive_ns']) / 1e9)
            p.append((float(r['x_m']), float(r['y_m']), float(r['z_m'])))
    return np.array(t), np.array(p)


def _rigid(P, V):
    """Residuals of a rigid fit of NED-style P (mirrored) onto Vicon V"""
    Q = np.column_stack([P[:, 0], -P[:, 1]])
    a, b = Q.mean(0), V.mean(0)
    U, _, Vt = np.linalg.svd((Q - a).T @ (V - b))
    D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
    return (Q - a) @ (Vt.T @ D @ U.T).T + b - V


def vicon_at_nodes(root, r):
    """Vicon xy at each node: node k at arming - 0.4 s + k x interval x 1.01; Vicon
    samples kept at flight height and near a robust fit of the drone's own odometry
    (the logs have marker-label swaps)"""
    n = r['run']
    T = list(csv.DictReader(open(glob.glob(f'{root}/runs/{n}_*')[0] + '/experiment/telemetry.csv')))
    ta = next(int(x['host_receive_ns']) / 1e9 for x in T if x['px4_armed'] == '1')
    tt = ta - 0.4 + np.arange(len(r['raw'])) * r['meta']['interval'] * 1.01
    t, q = _tele(root, n)
    vt, vp = _vicon(root, n)
    k = (vp[:, 2] > 0.25) & (vp[:, 2] < 0.95)
    vt, vp = vt[k], vp[k]
    qq = np.column_stack([np.interp(vt, t, q[:, 0]), np.interp(vt, t, q[:, 1])])
    w = np.ones(len(vt), bool)
    for lim in (3, 2, 1.5, 1.2, 1.2, 1.2):
        e = _rigid(qq[w], vp[w, :2])
        full = np.full(len(vt), np.inf)
        Q = np.column_stack([qq[:, 0], -qq[:, 1]])
        a, b = Q[w].mean(0), vp[w, :2].mean(0)
        U, _, Vt = np.linalg.svd((Q[w] - a).T @ (vp[w, :2] - b))
        D = np.diag([1, np.sign(np.linalg.det(Vt.T @ U.T))])
        full = np.hypot(*((Q - a) @ (Vt.T @ D @ U.T).T + b - vp[:, :2]).T)
        w = full < lim
    vt, vp = vt[w], vp[w]
    s = np.array([np.median(vp[max(0, i - 30):i + 31, :2], 0) for i in range(len(vp))])
    g = np.hypot(*(vp[:, :2] - s).T) < 0.15
    vt, vp = vt[g], vp[g]
    ok = np.array([np.min(np.abs(vt - x)) < 0.15 for x in tt])
    return np.column_stack([np.interp(tt, vt, vp[:, 0]), np.interp(tt, vt, vp[:, 1])]), ok


def drone_to_drone(PA, va, oa, PB, vb, ob):
    """Median error of B's placed nodes relative to A's nearby nodes, after one
    rigid fit of both to Vicon"""
    both = _rigid(np.vstack([PA[oa], PB[ob]]), np.vstack([va[oa], vb[ob]]))
    na, ia, ib = oa.sum(), np.where(oa)[0], np.where(ob)[0]
    rel = []
    for m, k in enumerate(ib):
        dd = np.hypot(*(va[ia] - vb[k]).T)
        j = int(np.argmin(dd))
        if dd[j] < 1.5:
            rel.append(both[na + m] - both[j])
    return float(np.median(np.hypot(*np.array(rel).T))), len(rel)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('dataset', type=Path, help='drone8_flight_dataset_20261211')
    ap.add_argument('--poses', choices=('raw', 'opt'), default='raw',
                    help='PX4 (raw, what the drones exchange) or onboard SLAM (opt) poses')
    args = ap.parse_args()
    L = tm.load()
    totals = {v: [] for v, _ in VARIANTS}
    for g in GROUPS:
        runs = [load(args.dataset, n) for n in g]
        L.tmx_geometry(runs[0]['meta']['yaw'], runs[0]['meta']['off'], 8)
        for me, a in enumerate(g):
            for nm, opt in VARIANTS:
                m = merge(L, runs, me, args.poses, **opt)
                own = np.vstack([m.points(me, k) for k in range(len(runs[me]['raw']))])
                line = []
                for d, b in enumerate(g):
                    if d == me:
                        continue
                    other = np.vstack([m.points(d, k) for k in range(len(runs[d]['raw']))])
                    s, med = agree(own, other)
                    totals[nm].append(s)
                    line.append(f'{a}<-{b} {s:3.0f}% ({med:3.1f} cm)')
                st = m.stats()
                extra = (f"  matches used {st['used']:.0f}/{st['tried']:.0f}, "
                         f"chip ~{tm.chip_ms(st['checks'], st['tried']) / max(len(runs[me]['raw']), 1):.0f} ms/pose"
                         if opt.get('match', True) else '')
                print(f'{nm:18s} ' + '  '.join(line) + extra)
        print()
    print('mean share of teammate walls within 10 cm of own walls:',
          ', '.join(f'{k} {np.mean(v):.0f}%' for k, v in totals.items()))

    print('\nRuns 39 and 40 against Vicon: drone-to-drone error (median, m)')
    runs = [load(args.dataset, n) for n in ('39', '40')]
    L.tmx_geometry(runs[0]['meta']['yaw'], runs[0]['meta']['off'], 8)
    V = [vicon_at_nodes(args.dataset, r) for r in runs]
    for me in (0, 1):
        o = 1 - me
        for nm, opt in VARIANTS:
            m = merge(L, runs, me, args.poses, **opt)
            PA = np.array([m.placed(me, k) for k in range(len(runs[me]['raw']))], float)
            PB = np.array([m.placed(o, k) for k in range(len(runs[o]['raw']))], float)
            e, n = drone_to_drone(PA, V[me][0], V[me][1], PB, V[o][0], V[o][1])
            print(f"  {runs[me]['run']}<-{runs[o]['run']} {nm:18s} {e:.2f} m  (n={n})")


if __name__ == '__main__':
    main()
