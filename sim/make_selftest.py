"""Write main/team_selftest.bin: flights 39 and 40 as two drones' keyframes, and
where this laptop's build of the merge places the second drone's. The drone
merges the same keyframes at start-up (CONFIG_TEAMMERGE_SELFTEST) and compares.

    python sim/make_selftest.py ../drone8_flight_dataset_20261211

Run it again after changing the merge, the ICP or the scan projection (build
sim/build first), or the drone's self-test will report a difference.
"""
import struct
import sys
from pathlib import Path

import numpy as np

import replay_flights as rf
import tm

OUT = Path(__file__).resolve().parents[1] / 'main' / 'team_selftest.bin'


def main():
    L = tm.load()
    runs = [rf.load(sys.argv[1], n) for n in ('39', '40')]
    meta = runs[0]['meta']
    L.tmx_geometry(meta['yaw'], meta['off'], 8)
    m = tm.Merge(L, 0)
    events = b''
    count = 0
    for k in range(max(len(r['raw']) for r in runs)):
        for d, r in enumerate(runs):
            if k >= len(r['raw']):
                continue
            pose = np.asarray(r['raw_box'][k], '<f4')
            frames, dists = np.asarray(r['fr_box'][k], '<f4'), np.asarray(r['ds'][k], '<i2')
            t = k * r['meta']['interval']
            m.add(d, pose, dists, frames, t)
            m.refine()
            events += struct.pack('<HHf', d, 0, t) + pose.tobytes()
            events += b''.join(frames[f].tobytes() + dists[f].tobytes() for f in range(5))
            count += 1
    expected = np.array([m.placed(1, k) for k in range(len(runs[1]['raw']))], '<f4')
    head = struct.pack('<IHHf', 0x54534D54, count, len(expected), meta['off']) + np.asarray(meta['yaw'], '<f4').tobytes()
    OUT.write_bytes(head + events + expected.tobytes())
    s = m.stats()
    print(f"{OUT.name}: {count} keyframes, {OUT.stat().st_size / 1024:.0f} KB, "
          f"matches {s['used']:.0f}/{s['tried']:.0f}")


if __name__ == '__main__':
    main()
