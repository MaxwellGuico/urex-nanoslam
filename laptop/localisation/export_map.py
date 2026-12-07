#!/usr/bin/env python3
"""Export onboard localisation maps from a mapping run.

The map is the run's scans projected at their optimised SLAM poses (the same
cloud localise_offline.py uses), voxel-filtered to 3 cm, converted to PX4 NED,
and written as blobs (format in map_blob.py) for components/localisation:

  <prefix>_ndt.bin      NDT, 0.5 m cells, cells with < 4 points dropped
  <prefix>_icp.bin      points + line normals, 0.25 m buckets
  <prefix>_field.bin    likelihood field, 10 cm, sigma 0.1 m
  <prefix>_field5.bin   likelihood field, 5 cm

Usage:
  python3 laptop/localisation/export_map.py \\
      results/mapping/8x8_15hz_run11_20261113_174842/slam_result.npz --prefix maps/run11
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import localise_offline as lo  # noqa: E402
import map_blob as mb  # noqa: E402


def export(npz: Path, prefix: Path, voxel=.03, ndt_cell=.5) -> dict:
    flight = lo.load_flight(npz)
    pts = mb.enu_to_ned_points(lo.map_points(flight, voxel=voxel))
    blobs = {
        'ndt': mb.build_ndt(pts, cell=ndt_cell, min_points=4),
        'icp': mb.build_icp(pts),
        'field': mb.build_field(pts, res=.1, sigma=.1),
        'field5': mb.build_field(pts, res=.05, sigma=.1),
    }
    prefix.parent.mkdir(parents=True, exist_ok=True)
    info = {'source': str(npz), 'points': int(len(pts)), 'frame': 'PX4 NED (x north, y east)'}
    for name, blob in blobs.items():
        out = prefix.parent / f'{prefix.name}_{name}.bin'
        out.write_bytes(blob)
        m = mb.read(blob)
        info[name] = {'file': out.name, 'bytes': len(blob), 'grid': [m.w, m.h], 'res': m.res,
                      'items': int(len(m.cells) if m.cells is not None else
                                   len(m.points) if m.points is not None else 0)}
    (prefix.parent / f'{prefix.name}_maps.json').write_text(json.dumps(info, indent=2) + '\n')
    return info


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('npz', type=Path, help='slam_result.npz of the mapping run')
    ap.add_argument('--prefix', type=Path, default=Path('maps/run11'))
    args = ap.parse_args(argv)
    print(json.dumps(export(args.npz, args.prefix), indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
