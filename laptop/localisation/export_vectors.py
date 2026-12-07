#!/usr/bin/env python3
"""Golden test vectors for the onboard matchers (components/localisation/tests).

Localises a query run against a map run with localise_offline.py (NDT), then
for each localised scan perturbs the pose and records what the Python NDT and
ICP registrations return from that guess. Everything is converted to PX4 NED
(body x forward, y right) so the C code is checked on exactly its own inputs.

File layout (little-endian):
  u32 count
  count x { f32 guess[3]; f32 ndt[3]; i32 ndt_ok; f32 icp[3]; i32 icp_ok; u32 n; f32 pts[n][2] }
ndt_ok / icp_ok: 1 if Python converged with >= 50 % matched points.

Usage:
  python3 laptop/localisation/export_vectors.py MAP.npz QUERY.npz \\
      --out components/localisation/tests/data/run11_vectors.bin
"""
from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import localise_offline as lo  # noqa: E402
import map_blob as mb  # noqa: E402

PERTURB = (.08, -.06, math.radians(3))


def build(map_npz: Path, query_npz: Path, count: int = 20):
    map_f, query = lo.load_flight(map_npz), lo.load_flight(query_npz)
    res = lo.localise(map_f, query, 'ndt')
    pts = mb.enu_to_ned_points(lo.map_points(map_f))
    ndt, lines = lo.NDTMap(pts, cell=.5), lo.LineMap(pts)
    picks = [k for k, st in enumerate(res.status) if st.get('accepted')]
    picks = picks[:: max(1, len(picks) // count)][:count]
    out = []
    for k in picks:
        body = mb.flu_to_frd(query.scans[k])
        truth = mb.enu_to_ned_pose(res.poses[k])
        guess = np.r_[truth[:2] + PERTURB[:2], lo.wrap(truth[2] + PERTURB[2])]
        p_ndt, i_ndt = lo.ndt_register(ndt, body, guess)
        p_icp, i_icp = lo.icp_register(lines, body, guess)
        ok = lambda info: int(info['converged'] and info['matched'] >= .5 * len(body))
        out.append((guess, p_ndt, ok(i_ndt), p_icp, ok(i_icp), body))
    return out


def write(vectors, path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'wb') as f:
        f.write(struct.pack('<I', len(vectors)))
        for guess, p_ndt, ok_ndt, p_icp, ok_icp, body in vectors:
            f.write(struct.pack('<3f', *guess) + struct.pack('<3fi', *p_ndt, ok_ndt) +
                    struct.pack('<3fi', *p_icp, ok_icp) + struct.pack('<I', len(body)))
            f.write(np.asarray(body, '<f4').tobytes())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map_npz', type=Path)
    ap.add_argument('query_npz', type=Path)
    ap.add_argument('--out', type=Path, default=Path('components/localisation/tests/data/run11_vectors.bin'))
    ap.add_argument('--count', type=int, default=20)
    args = ap.parse_args(argv)
    v = build(args.map_npz, args.query_npz, args.count)
    write(v, args.out)
    print(f'{len(v)} vectors -> {args.out}; NDT ok {sum(x[2] for x in v)}, ICP ok {sum(x[4] for x in v)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
