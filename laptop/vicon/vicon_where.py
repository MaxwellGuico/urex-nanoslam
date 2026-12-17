#!/usr/bin/env python3
"""Live position of one Vicon object, read from the vicon.csv that vicon_logger.py is writing.

Run vicon_logger.py in one terminal, then this in a second one:

    python3 laptop/vicon/vicon_where.py                      # safmc_drone2, newest results/vicon/ folder
    python3 laptop/vicon/vicon_where.py --start -2.63 3.75   # also show forward/right of the start box
    python3 laptop/vicon/vicon_where.py --subject safmc_drone1

Prints x, y, z (metres, Vicon frame) and Vicon yaw (deg, counter-clockwise) about twice a second, averaged over the last 0.5 s.
With --start X Y it also prints forward / right of that point, with forward = Vicon +x
and right = Vicon -y (drone 6 at the start box, nose along the bottom wall).
--target FWD RIGHT adds the distance still to go to a cross.
Stop with Ctrl-C.
"""
from __future__ import annotations

import argparse
import csv
import io
import math
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def newest_csv() -> Path:
    files = sorted((ROOT / 'results' / 'vicon').glob('*/vicon.csv'), key=lambda p: p.stat().st_mtime)
    if not files:
        sys.exit('No results/vicon/*/vicon.csv yet: start laptop/vicon/vicon_logger.py first')
    return files[-1]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--subject', default='safmc_drone2', help='Vicon object name (drone 6: safmc_drone2)')
    ap.add_argument('--csv', type=Path, help='vicon.csv to follow (default: newest under results/vicon/)')
    ap.add_argument('--start', nargs=2, type=float, metavar=('X', 'Y'), help='start box in Vicon metres')
    ap.add_argument('--target', nargs=2, type=float, metavar=('FWD', 'RIGHT'), help='cross, from the start box')
    args = ap.parse_args(argv)
    if args.target and not args.start:
        ap.error('--target needs --start')
    path = args.csv or newest_csv()
    print(f'Following {path} for {args.subject} (Ctrl-C to stop)')
    with open(path, newline='') as f:
        header = next(csv.reader([f.readline()]))
        f.seek(0, io.SEEK_END)
        recent: list[tuple[float, float, float, float, float]] = []
        last_print = 0.0
        partial = ''
        try:
            while True:
                chunk = f.read()
                if not chunk:
                    time.sleep(0.05)
                else:
                    lines = (partial + chunk).split('\n')
                    partial = lines.pop()
                    for row in csv.DictReader(lines, fieldnames=header):
                        if row.get('subject') != args.subject or row.get('occluded') in ('1', 'True', 'true'):
                            continue
                        try:
                            recent.append((time.monotonic(), float(row['x_m']), float(row['y_m']), float(row['z_m']),
                                           float(row.get('yaw_deg') or 'nan')))
                        except (TypeError, ValueError):
                            continue
                now = time.monotonic()
                recent = [r for r in recent if now - r[0] <= 0.5]
                if now - last_print >= 0.5:
                    last_print = now
                    if not recent:
                        print(f'  {args.subject}: no data (occluded, wrong name, or logger stopped)')
                        continue
                    x = sum(r[1] for r in recent) / len(recent)
                    y = sum(r[2] for r in recent) / len(recent)
                    z = sum(r[3] for r in recent) / len(recent)
                    yaw = sum(r[4] for r in recent) / len(recent)
                    line = f'  x {x:+.3f}  y {y:+.3f}  z {z:+.3f} m  yaw {yaw:+6.1f} deg'
                    if args.start:
                        fwd, right = x - args.start[0], -(y - args.start[1])
                        line += f'   | forward {fwd:+.3f}  right {right:+.3f} m'
                        if args.target:
                            df, dr = args.target[0] - fwd, args.target[1] - right
                            line += f'   | to cross: forward {df:+.3f}  right {dr:+.3f}  ({math.hypot(df, dr):.3f} m)'
                    print(line, flush=True)
        except KeyboardInterrupt:
            return 0


if __name__ == '__main__':
    sys.exit(main())
