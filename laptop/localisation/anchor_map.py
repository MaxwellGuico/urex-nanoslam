#!/usr/bin/env python3
"""Anchor a SLAM map to tape measurements, keeping its detail.

A flow-based SLAM map has the room's shape and furniture but carries flow's
scale error (2.3 % long front-to-back for run 11) and a shift/rotation from
heading drift. This fits one correction, in the start box's frame (x forward,
y right):

    p' = diag(sx, sy) . R(theta) . p + t

so that the SLAM wall points land on the measured lines of a room file
(maps/room_measured.json). Each measured line is matched to the fitted SLAM
wall that is parallel to it and nearest (fit_walls.py); every point of that
wall then pulls perpendicular to the measured line. All SLAM points, furniture
included, are moved with the same correction, and exported for all methods.

    python3 laptop/localisation/anchor_map.py \\
        results/mapping/8x8_15hz_run11_20261113_174842/slam_result.npz maps/room_measured.json \\
        --prefix maps/run11anch [--with-measured]

--with-measured adds the measured lines to the anchored points.
Writes <prefix>_{ndt,icp,field,field5}.bin, <prefix>_maps.json and
<prefix>_anchor.png (before/after against the tape).
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fit_walls as fw  # noqa: E402
import localise_offline as lo  # noqa: E402
import map_blob as mb  # noqa: E402


def to_box(pts, start):
    """Map frame (north, east) -> start-box frame (forward, right)."""
    x, y, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    d = pts - np.array([x, y])
    return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]])


def to_map(pts, start):
    x, y, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    return np.column_stack([x + c * pts[:, 0] - s * pts[:, 1], y + s * pts[:, 0] + c * pts[:, 1]])


def apply(params, P):
    th, sx, sy, tx, ty = params
    c, s = math.cos(th), math.sin(th)
    R = np.column_stack([c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1]])
    return np.column_stack([sx * R[:, 0] + tx, sy * R[:, 1] + ty])


def measured_lines(room):
    """(axis, value, lo, hi, name): axis 0 = constant forward, 1 = constant right."""
    out = []
    for seg in room['segments']:
        (x0, y0), (x1, y1) = seg['p0'], seg['p1']
        if abs(x0 - x1) < 1e-6:
            out.append((0, x0, min(y0, y1), max(y0, y1), seg['name']))
        elif abs(y0 - y1) < 1e-6:
            out.append((1, y0, min(x0, x1), max(x0, x1), seg['name']))
    return out


def match(walls_box, lines, max_dist=.4):
    """Pair each measured line with the parallel fitted SLAM wall nearest to it."""
    pairs = []
    for axis, val, lo_, hi_, name in lines:
        best = None
        for w in walls_box:
            P = w['box']
            spread = np.ptp(P, axis=0)
            if spread[axis] > spread[1 - axis]:      # wall runs the other way
                continue
            along = P[:, 1 - axis]
            overlap = min(hi_, along.max()) - max(lo_, along.min())
            if overlap < .2:
                continue
            d = abs(np.median(P[:, axis]) - val)
            if d <= max_dist and (best is None or d < best[0]):
                best = (d, w)
        if best:
            pairs.append((axis, val, name, best[1]['box']))
            print(f'  {name:22s} <- SLAM wall {len(best[1]["box"]):4d} pts, off by {100 * best[0]:+.1f} cm before')
        else:
            print(f'  {name:22s}    no SLAM wall within {max_dist} m: not used')
    return pairs


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('npz', type=Path)
    ap.add_argument('room', type=Path)
    ap.add_argument('--prefix', type=Path, default=Path('maps/run11anch'))
    ap.add_argument('--with-measured', action='store_true', help='add the measured lines to the anchored points')
    args = ap.parse_args(argv)

    room = json.loads(args.room.read_text())
    sb = room['start_box_in_map']
    start = (sb['x'], sb['y'], math.radians(sb['yaw_deg']))
    raw = mb.enu_to_ned_points(lo.map_points(lo.load_flight(args.npz), voxel=.03))
    segs = fw.ransac_segments(raw)
    theta = fw.room_angle(segs)
    pieces, _ = fw.snap(segs, theta)
    walls = fw.merge(pieces, theta)
    while True:
        again = fw.merge([dict(w, parts=1) for w in walls], theta)
        if len(again) == len(walls):
            break
        walls = again
    for w in walls:
        w['box'] = to_box(w['_pts'], start)
    lines = measured_lines(room)
    print('matching measured lines to SLAM walls:')
    pairs = match(walls, lines)
    if len(pairs) < 4:
        sys.exit('fewer than 4 measured lines matched: not enough to fit 5 parameters')

    def residuals(p):
        out = []
        for axis, val, _, P in pairs:
            q = apply(p, P)
            out.append((q[:, axis] - val) / math.sqrt(len(P)))   # each wall weighs the same
        return np.concatenate(out)

    fit = least_squares(residuals, [0, 1, 1, 0, 0], loss='soft_l1', f_scale=.05)
    th, sx, sy, tx, ty = fit.x
    print(f'correction: rotate {math.degrees(th):+.2f} deg, scale forward {100 * (sx - 1):+.2f} %, '
          f'right {100 * (sy - 1):+.2f} %, shift forward {100 * tx:+.1f} cm, right {100 * ty:+.1f} cm')
    print('after: median distance of each SLAM wall to its measured line')
    for axis, val, name, P in pairs:
        q = apply(fit.x, P)
        print(f'  {name:22s} {100 * (np.median(q[:, axis]) - val):+5.1f} cm  (wall thickness 10-90 % '
              f'{100 * np.ptp(np.percentile(q[:, axis], [10, 90])):.0f} cm)')

    anchored_box = apply(fit.x, to_box(raw, start))
    pts_box = anchored_box
    if args.with_measured:
        extra = []
        for seg in room['segments']:
            a, b = np.array(seg['p0']), np.array(seg['p1'])
            k = max(2, int(np.hypot(*(b - a)) / .03) + 1)
            extra.append(a + np.linspace(0, 1, k)[:, None] * (b - a))
        pts_box = np.vstack([anchored_box] + extra)
    pts = to_map(pts_box, start)

    blobs = {'ndt': mb.build_ndt(pts, cell=.5, min_points=4), 'icp': mb.build_icp(pts),
             'field': mb.build_field(pts, res=.1, sigma=.1), 'field5': mb.build_field(pts, res=.05, sigma=.1)}
    info = {'source': str(args.npz), 'room': str(args.room), 'points': int(len(pts)),
            'frame': 'PX4 NED of run 11 (x north, y east)', 'with_measured': args.with_measured,
            'correction': {'rotate_deg': math.degrees(th), 'scale_forward': sx, 'scale_right': sy,
                           'shift_forward_m': tx, 'shift_right_m': ty, 'frame': 'start box (forward, right)'}}
    for name, blob in blobs.items():
        out = args.prefix.parent / f'{args.prefix.name}_{name}.bin'
        out.write_bytes(blob)
        info[name] = {'file': out.name, 'bytes': len(blob)}
    (args.prefix.parent / f'{args.prefix.name}_maps.json').write_text(json.dumps(info, indent=2) + '\n')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    before = to_box(raw, start)
    fig, axes = plt.subplots(1, 2, figsize=(11, 8.5), sharex=True, sharey=True)
    for ax, P, title in ((axes[0], before, 'SLAM map (run 11) vs tape'),
                         (axes[1], anchored_box, 'anchored to the tape')):
        ax.scatter(P[:, 1], P[:, 0], s=2, color='#7aa6d8', label='SLAM points')
        for seg in room['segments']:
            ax.plot([seg['p0'][1], seg['p1'][1]], [seg['p0'][0], seg['p1'][0]], color='#b5562a', lw=1.5)
        ax.plot([], [], color='#b5562a', lw=1.5, label='tape-measured')
        ax.add_patch(plt.Rectangle((-.12, -.12), .24, .24, fill=False, ec='k', lw=1))
        ax.set_title(title, loc='left')
        ax.set_aspect('equal')
        ax.grid(alpha=.3)
        ax.set_xlabel('right of start box (m)')
    axes[0].set_ylabel('forward of start box (m)')
    axes[1].legend(fontsize=8, loc='center')
    fig.tight_layout()
    fig.savefig(args.prefix.parent / f'{args.prefix.name}_anchor.png', dpi=100)
    return 0


if __name__ == '__main__':
    sys.exit(main())
