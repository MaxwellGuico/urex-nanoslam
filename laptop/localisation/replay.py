#!/usr/bin/env python3
"""Replay a localisation flight log through every onboard method, offline.

Runs the firmware's own C code (components/localisation, host build
`loc_replay`) on a run's records.csv + scans.npz: same scan -> points, same
in-air init, same gate, same matchers. Use it to compare methods on one
flight, or to check a change before flying it.

    python3 laptop/localisation/replay.py results/localisation/ndt/<run> \\
        --landing 0 0.165          # where it really landed: metres forward, right of the start box

Landing error = distance between each estimate's final pose and the measured
landing spot (start box + --landing, in the start box's frame). EKF2 is the
optical-flow baseline.

Writes <run>/replay/{<method>.csv, summary.csv, replay.png}.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
COMPONENT = ROOT / 'components' / 'localisation'
DEFAULT_BUILD = ROOT / 'build-host' / 'localisation'
MAPS = {'ndt': '{p}_ndt.bin', 'icp': '{p}_icp.bin', 'mcl': '{p}_field5.bin', 'amcl': '{p}_field5.bin'}
REC_INIT_STACK = 0x20


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), -(-s * a[0] + c * a[1]), wrap(-a[2]))


def build_tool(build: Path) -> Path:
    subprocess.run(['cmake', '-S', str(COMPONENT), '-B', str(build), '-DCMAKE_BUILD_TYPE=Release'],
                   check=True, stdout=subprocess.DEVNULL)
    subprocess.run(['cmake', '--build', str(build), '--target', 'loc_replay'], check=True,
                   stdout=subprocess.DEVNULL)
    return build / 'loc_replay'


def write_scans(run: Path, out: Path, start, odom: str = 'onboard') -> int:
    rows = list(csv.DictReader(open(run / 'records.csv')))
    npz = np.load(run / 'scans.npz')
    summary = json.loads((run / 'summary.json').read_text())
    dists, motion = npz['dists_mm'], npz['frame_motion']
    if len(rows) != len(dists):
        sys.exit(f'{run}: {len(rows)} records but {len(dists)} scans')
    has_flags = any(int(r['flags']) & REC_INIT_STACK for r in rows)
    with open(out, 'wb') as f:
        f.write(b'LRPL' + struct.pack('<II', len(rows), int(summary.get('columns', 8))))
        f.write(np.asarray(npz['sensor_yaw_rad'], '<f4').tobytes())
        f.write(struct.pack('<f3fI', float(npz['sensor_offset_m']), *start, int(has_flags)))
        for i, r in enumerate(rows):
            g = lambda *k: [float(r[x]) for x in k]
            f.write(struct.pack('<Q', int(r['t_us'])))
            okeys = ('odom_x', 'odom_y', 'odom_yaw') if odom == 'onboard' else ('ekf_x', 'ekf_y', 'ekf_yaw')
            f.write(struct.pack('<9f', *g(*okeys, 'ekf_x', 'ekf_y', 'ekf_yaw',
                                          'first_x', 'first_y', 'first_yaw')))
            f.write(struct.pack('<4B', int(r['phase']), int(r['corner']), int(r['flags']) & 0xFF, 0))
            f.write(np.asarray(motion[i], '<f4').tobytes())
            f.write(np.asarray(dists[i], '<i2').tobytes())
    return len(rows)


def load(path: Path):
    rows = list(csv.DictReader(open(path)))
    for r in rows:
        for k, v in r.items():
            if k != 'status':
                r[k] = float(v)
    return rows


def ekf_in_map(rows, start):
    """EKF2 path placed in the map at the start box (EKF2 alone, as if no map)."""
    T = compose(start, inverse((rows[0]['ekf_x'], rows[0]['ekf_y'], rows[0]['ekf_yaw'])))
    return [compose(T, (r['ekf_x'], r['ekf_y'], r['ekf_yaw'])) for r in rows]


def summarise(method, rows, init_line, start, truth):
    after = [r for r in rows if r['status'] != 'waiting_init' and not r['init']]
    acc = [r for r in after if r['accept']]
    corr = sorted(math.hypot(r['x'] - r['guess_x'], r['y'] - r['guess_y']) for r in acc)
    # Final estimate: the gate's guess on the last scan (odometry carried from the last accepted match)
    last = rows[-1]
    final = (last['guess_x'], last['guess_y']) if after else (math.nan, math.nan)
    out = {'method': method, 'init': init_line,
           'accept_pct': round(100 * len(acc) / len(after), 1) if after else 0.0,
           'sent_pct': round(100 * sum(r['sent'] for r in after) / len(after), 1) if after else 0.0,
           'correction_median_m': round(corr[len(corr) // 2], 3) if corr else math.nan,
           'correction_p90_m': round(corr[int(.9 * len(corr))], 3) if corr else math.nan,
           'final_x': round(final[0], 3), 'final_y': round(final[1], 3)}
    if truth:
        out['landing_error_m'] = round(math.hypot(final[0] - truth[0], final[1] - truth[1]), 3)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path)
    ap.add_argument('--methods', default='ndt,icp,mcl,amcl')
    ap.add_argument('--landing', nargs=2, type=float, metavar=('FWD', 'RIGHT'),
                    help='measured landing spot, metres forward / right of the start box')
    ap.add_argument('--odom', choices=['onboard', 'ekf'], default='onboard',
                    help='odometry for the guess: onboard (logged loc_odom) or EKF2 position as logged')
    ap.add_argument('--map', default='run11', help='map prefix in maps/ (run11, run11walls, ...)')
    ap.add_argument('--build', type=Path, default=DEFAULT_BUILD)
    args = ap.parse_args(argv)

    summary = json.loads((args.run / 'summary.json').read_text())
    start = (summary['start_x'], summary['start_y'], summary['start_yaw'])
    truth = compose(start, (args.landing[0], args.landing[1], 0.0)) if args.landing else None
    tool = build_tool(args.build)
    out_dir = args.run / f"replay-{args.map}-{args.odom}"
    out_dir.mkdir(exist_ok=True)
    scans = out_dir / 'scans.bin'
    write_scans(args.run, scans, start, args.odom)

    results, paths, ekf_path = [], {}, None
    for m in args.methods.split(','):
        p = subprocess.run([str(tool), m, str(ROOT / 'maps' / MAPS[m].format(p=args.map)), str(scans)],
                           capture_output=True, text=True, check=True)
        (out_dir / f'{m}.csv').write_text(p.stdout)
        rows = load(out_dir / f'{m}.csv')
        init_line = '; '.join(l for l in p.stderr.splitlines() if l.strip())
        results.append(summarise(m, rows, init_line, start, truth))
        paths[m] = rows
        if ekf_path is None:
            ekf_path = ekf_in_map(rows, start)

    ekf_final = ekf_path[-1]
    base = {'method': 'ekf2 (flow only)', 'init': '', 'accept_pct': '', 'sent_pct': '',
            'correction_median_m': '', 'correction_p90_m': '',
            'final_x': round(ekf_final[0], 3), 'final_y': round(ekf_final[1], 3)}
    if truth:
        base['landing_error_m'] = round(math.hypot(ekf_final[0] - truth[0], ekf_final[1] - truth[1]), 3)
    table = [base] + results
    with open(out_dir / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(table[-1].keys()))
        w.writeheader()
        w.writerows(table)

    for r in table:
        print(f"{r['method']:18s} accept {str(r['accept_pct']):>5s}%  sent {str(r['sent_pct']):>5s}%  "
              f"corr med {str(r['correction_median_m']):>6s} p90 {str(r['correction_p90_m']):>6s}  "
              f"final ({r['final_x']:+.2f}, {r['final_y']:+.2f})"
              + (f"  landing error {r['landing_error_m']:.2f} m" if truth else ''))
        if r['init']:
            print('   ', r['init'])

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(paths), figsize=(4.2 * len(paths), 4.6), sharex=True, sharey=True)
    axes = np.atleast_1d(axes)
    for ax, (m, rows) in zip(axes, paths.items()):
        ax.plot([p[1] for p in ekf_path], [p[0] for p in ekf_path], color='#7aa6d8', lw=1, label='EKF2 (flow)')
        est = [(r['guess_y'], r['guess_x']) for r in rows if r['status'] != 'waiting_init' and not r['init']]
        if est:
            ax.plot(*zip(*est), color='#e3995f', lw=1, label=f'{m} (guess)')
        a = [(r['y'], r['x']) for r in rows if r['accept'] and not r['init']]
        if a:
            ax.scatter(*zip(*a), s=4, color='#b5562a', label='accepted', zorder=3)
        ax.plot(start[1], start[0], 'ks', ms=6, label='start box')
        if truth:
            ax.plot(truth[1], truth[0], 'g*', ms=11, label='landed (measured)')
        res = next(r for r in results if r['method'] == m)
        ax.set_title(f"{m}: accept {res['accept_pct']}%" +
                     (f", landing err {res['landing_error_m']:.2f} m" if truth else ''), fontsize=10)
        ax.set_xlabel('east (m)')
        ax.set_aspect('equal')
        ax.grid(alpha=.3)
    axes[0].set_ylabel('north (m)')
    axes[0].legend(fontsize=7, loc='lower left')
    fig.tight_layout()
    fig.savefig(out_dir / 'replay.png', dpi=110)
    print(f'wrote {out_dir}/summary.csv, replay.png')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
