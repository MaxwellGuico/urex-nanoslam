#!/usr/bin/env python3
"""Build localisation maps from a tape-measured room.

The room is described as line segments in the start box's frame (x forward
along the drone's nose, y right, metres; see maps/room_measured.json). They are
placed in the map frame (run 11's PX4 NED, where CONFIG_LOC_START_* lives)
through the start box's map pose, sampled every 3 cm and exported for all four
methods like export_map.py.

    python3 laptop/localisation/measured_map.py maps/room_measured.json --prefix maps/room
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_blob as mb  # noqa: E402


def to_map(p, start):
    x, y, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * p[0] - s * p[1], y + s * p[0] + c * p[1])


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('room', type=Path)
    ap.add_argument('--prefix', type=Path, default=Path('maps/room'))
    ap.add_argument('--step', type=float, default=.03)
    args = ap.parse_args(argv)
    room = json.loads(args.room.read_text())
    sb = room['start_box_in_map']
    start = (sb['x'], sb['y'], math.radians(sb['yaw_deg']))
    pts = []
    for seg in room['segments']:
        a, b = np.array(to_map(seg['p0'], start)), np.array(to_map(seg['p1'], start))
        k = max(2, int(np.hypot(*(b - a)) / args.step) + 1)
        pts.append(a + np.linspace(0, 1, k)[:, None] * (b - a))
    pts = np.vstack(pts)
    blobs = {'ndt': mb.build_ndt(pts, cell=.5, min_points=4), 'icp': mb.build_icp(pts),
             'field': mb.build_field(pts, res=.1, sigma=.1), 'field5': mb.build_field(pts, res=.05, sigma=.1)}
    info = {'source': str(args.room), 'points': int(len(pts)), 'frame': 'PX4 NED of run 11 (x north, y east)'}
    for name, blob in blobs.items():
        out = args.prefix.parent / f'{args.prefix.name}_{name}.bin'
        out.write_bytes(blob)
        info[name] = {'file': out.name, 'bytes': len(blob)}
    (args.prefix.parent / f'{args.prefix.name}_maps.json').write_text(json.dumps(info, indent=2) + '\n')
    print(json.dumps(info, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
