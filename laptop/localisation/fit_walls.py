#!/usr/bin/env python3
"""Straighten a mapping run's cloud into wall segments and export maps from them.

SLAM maps from optical flow have bent, slightly skewed walls and a few
centimetres of scatter. Rooms are rectilinear: this fits straight segments
(RANSAC), snaps them to one pair of perpendicular directions (the room's
rotation in the map, fitted), re-fits each wall's offset with that direction
fixed, and resamples the walls as clean 3 cm point lines. Points that belong
to no wall (furniture, clutter) are kept as they are unless --walls-only.

The map frame stays the run's PX4 NED frame, so CONFIG_LOC_START_* is unchanged.

    python3 laptop/localisation/fit_walls.py \\
        results/mapping/8x8_15hz_run11_20261113_174842/slam_result.npz --prefix maps/run11walls

Writes <prefix>_{ndt,icp,field,field5}.bin, <prefix>_maps.json,
<prefix>_walls.json (segments) and <prefix>_walls.png (before/after).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import localise_offline as lo  # noqa: E402
import map_blob as mb  # noqa: E402


def ransac_segments(pts, *, tol=.04, min_inliers=25, max_gap=.35, min_len=.4, iters=3000, seed=1):
    """Greedy RANSAC: repeatedly take the line with most inliers, split it at gaps."""
    rng = np.random.default_rng(seed)
    left = np.arange(len(pts))
    segs = []
    while len(left) >= min_inliers:
        P = pts[left]
        best, best_in = None, None
        for _ in range(iters):
            i, j = rng.choice(len(P), 2, replace=False)
            d = P[j] - P[i]
            L = np.hypot(*d)
            if L < .2:
                continue
            n = np.array([-d[1], d[0]]) / L
            dist = np.abs((P - P[i]) @ n)
            inl = np.flatnonzero(dist < tol)
            if best_in is None or len(inl) > len(best_in):
                best, best_in = (P[i], d / L), inl
        if best_in is None or len(best_in) < min_inliers:
            break
        # refit direction by PCA on inliers
        Q = P[best_in]
        c = Q.mean(0)
        u = np.linalg.svd(Q - c)[2][0]
        t = (Q - c) @ u
        order = np.argsort(t)
        # split at gaps along the line
        cuts = np.flatnonzero(np.diff(t[order]) > max_gap) + 1
        used = []
        for part in np.split(order, cuts):
            if len(part) >= min_inliers // 2 and t[part].ptp() >= min_len:
                segs.append(Q[part])
            used.append(part)
        # remove all inliers (also short pieces) so RANSAC moves on
        left = np.delete(left, best_in)
    return segs


def room_angle(segs):
    """Room rotation: length-weighted mean of segment directions mod 90 deg."""
    acc = 0j
    for S in segs:
        c = S.mean(0)
        u = np.linalg.svd(S - c)[2][0]
        L = np.ptp((S - c) @ u)
        a = math.atan2(u[1], u[0])
        acc += L * np.exp(4j * a)          # 4x: directions mod 90 deg
    return np.angle(acc) / 4


def snap(segs, theta, max_dev_deg=12):
    """Each segment along theta or theta+90: refit offset with fixed direction."""
    out, rest = [], []
    dirs = [np.array([math.cos(theta), math.sin(theta)]),
            np.array([math.cos(theta + math.pi / 2), math.sin(theta + math.pi / 2)])]
    for S in segs:
        c = S.mean(0)
        u = np.linalg.svd(S - c)[2][0]
        devs = [abs(math.asin(np.clip(abs(u[0] * d[1] - u[1] * d[0]), 0, 1))) for d in dirs]
        k = int(np.argmin(devs))
        if math.degrees(devs[k]) > max_dev_deg:
            rest.append(S)
            continue
        d = dirs[k]
        n = np.array([-d[1], d[0]])
        off = float(np.median(S @ n))
        t = S @ d
        out.append({'dir': k, 'offset': off, 't0': float(t.min()), 't1': float(t.max()), '_pts': S,
                    'p0': (off * n + t.min() * d).tolist(), 'p1': (off * n + t.max() * d).tolist(),
                    'points': int(len(S)),
                    'residual_m': float(np.std(S @ n)),
                    'tilt_deg': float(math.degrees(devs[k]))})
    return out, rest


def merge(walls, theta, *, max_offset=.2, max_gap=.5):
    """One wall per surface: parallel pieces within max_offset of each other whose
    extents overlap or nearly touch (SLAM passes that did not line up) are merged
    and refitted over all their points."""
    dirs = [np.array([math.cos(theta), math.sin(theta)]),
            np.array([math.cos(theta + math.pi / 2), math.sin(theta + math.pi / 2)])]
    out = []
    for k in (0, 1):
        group = sorted((w for w in walls if w['dir'] == k), key=lambda w: -w['points'])
        merged = []
        for w in group:
            for m in merged:
                close = abs(w['offset'] - m['offset']) <= max_offset
                overlap = w['t0'] <= m['t1'] + max_gap and m['t0'] <= w['t1'] + max_gap
                if close and overlap:
                    m['_pts'] = np.vstack([m['_pts'], w['_pts']])
                    m['parts'] += w.get('parts', 1)
                    break
            else:
                merged.append(dict(w, parts=w.get('parts', 1)))
        d = dirs[k]
        n = np.array([-d[1], d[0]])
        for m in merged:
            S = m['_pts']
            off = float(np.median(S @ n))
            t = S @ d
            m.update(offset=off, t0=float(t.min()), t1=float(t.max()), points=int(len(S)),
                     p0=(off * n + t.min() * d).tolist(), p1=(off * n + t.max() * d).tolist(),
                     residual_m=float(np.std(S @ n)), spread_m=float(np.ptp(np.percentile(S @ n, [10, 90]))))
            out.append(m)
    return out


def sample(walls, step=.03):
    pts = []
    for w in walls:
        p0, p1 = np.array(w['p0']), np.array(w['p1'])
        L = np.hypot(*(p1 - p0))
        k = max(2, int(L / step) + 1)
        pts.append(p0 + np.linspace(0, 1, k)[:, None] * (p1 - p0))
    return np.vstack(pts) if pts else np.zeros((0, 2))


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('npz', type=Path)
    ap.add_argument('--prefix', type=Path, default=Path('maps/run11walls'))
    ap.add_argument('--walls-only', action='store_true', help='drop points that fit no wall')
    ap.add_argument('--tol', type=float, default=.04, help='RANSAC inlier distance, m')
    args = ap.parse_args(argv)

    flight = lo.load_flight(args.npz)
    raw = mb.enu_to_ned_points(lo.map_points(flight, voxel=.03))   # (north, east)
    segs = ransac_segments(raw, tol=args.tol)
    theta = room_angle(segs)
    pieces, rest = snap(segs, theta)
    walls = merge(pieces, theta)
    while True:                     # merged walls grow: repeat until nothing more merges
        again = merge([dict(w, parts=1) for w in walls], theta)
        if len(again) == len(walls):
            break
        walls = again
    used = np.vstack(segs) if segs else np.zeros((0, 2))
    in_seg = {tuple(p) for p in np.round(used, 5)}
    leftovers = np.array([p for p in raw if tuple(np.round(p, 5)) not in in_seg] + [p for S in rest for p in S])
    wall_pts = sample(walls)
    pts = wall_pts if args.walls_only or len(leftovers) == 0 else np.vstack([wall_pts, leftovers])

    blobs = {'ndt': mb.build_ndt(pts, cell=.5, min_points=4), 'icp': mb.build_icp(pts),
             'field': mb.build_field(pts, res=.1, sigma=.1), 'field5': mb.build_field(pts, res=.05, sigma=.1)}
    args.prefix.parent.mkdir(parents=True, exist_ok=True)
    info = {'source': str(args.npz), 'points': int(len(pts)), 'frame': 'PX4 NED (x north, y east)',
            'room_angle_deg': math.degrees(theta), 'walls': len(walls), 'leftover_points': int(len(leftovers)),
            'walls_only': args.walls_only}
    for name, blob in blobs.items():
        out = args.prefix.parent / f'{args.prefix.name}_{name}.bin'
        out.write_bytes(blob)
        info[name] = {'file': out.name, 'bytes': len(blob)}
    (args.prefix.parent / f'{args.prefix.name}_maps.json').write_text(json.dumps(info, indent=2) + '\n')
    (args.prefix.parent / f'{args.prefix.name}_walls.json').write_text(json.dumps(
        {'room_angle_deg': math.degrees(theta),
         'walls': [{k: v for k, v in w.items() if k != '_pts'} for w in walls]}, indent=2) + '\n')

    print(f"room angle {math.degrees(theta):+.2f} deg (wall directions in map NED), {len(walls)} walls, "
          f"{len(leftovers)} leftover points ({len(pieces)} pieces before merging)")
    for w in sorted(walls, key=lambda w: -w['points']):
        print(f"  {'along' if w['dir'] == 0 else 'across'} offset {w['offset']:+.3f}  "
              f"len {w['t1'] - w['t0']:.2f} m  {w['points']} pts  {w['parts']} pieces  "
              f"thickness (10-90%) {100 * w['spread_m']:.0f} cm  ({w['p0'][0]:+.2f},{w['p0'][1]:+.2f})->({w['p1'][0]:+.2f},{w['p1'][1]:+.2f})")

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, 2, figsize=(11, 7), sharex=True, sharey=True)
    axes[0].scatter(raw[:, 1], raw[:, 0], s=2, color='#7aa6d8')
    axes[0].set_title('SLAM map (run 11)')
    axes[1].scatter(raw[:, 1], raw[:, 0], s=2, color='#d8d8d8', label='SLAM points')
    if len(leftovers):
        axes[1].scatter(leftovers[:, 1], leftovers[:, 0], s=3, color='#e3995f', label='kept as is')
    for w in walls:
        axes[1].plot([w['p0'][1], w['p1'][1]], [w['p0'][0], w['p1'][0]], color='#b5562a', lw=2)
    axes[1].set_title(f'fitted walls (room at {math.degrees(theta):+.1f} deg)')
    axes[1].legend(fontsize=8, loc='lower right')
    for ax in axes:
        ax.plot(-0.249, -0.058, 'ks', ms=5)
        ax.set_aspect('equal')
        ax.grid(alpha=.3)
        ax.set_xlabel('east (m)')
    axes[0].set_ylabel('north (m)')
    fig.tight_layout()
    fig.savefig(args.prefix.parent / f'{args.prefix.name}_walls.png', dpi=100)
    return 0


if __name__ == '__main__':
    sys.exit(main())
